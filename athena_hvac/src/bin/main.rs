#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use athena_hvac::{
    blower::Blower,
    compressor::Compressor,
    flaps::{FlapCals, Flaps, ServoCal},
    heater_valve::HeaterValve,
    sensors::Sensors,
    state::HVACState,
};
use defmt_rtt as _;
use esp_hal::{clock::CpuClock, main};
use esp_hal::delay::Delay;
use esp_hal::i2c::master::{Config as I2cConfig, I2c};
use esp_hal::ledc::{
    LSGlobalClkSource, Ledc, LowSpeed,
    channel::{self, ChannelIFace},
    timer::{self, TimerIFace},
};
use esp_hal::time::Rate;
use esp_backtrace as _;

esp_bootloader_esp_idf::esp_app_desc!();

#[allow(clippy::large_stack_frames)]
#[main]
fn main() -> ! {
    let delay = Delay::new();
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    // Pin map
    //  GPIO0  cabin temp (TMP36)         GPIO18 aux coolant pump relay
    //  GPIO1  evap temp (TMP36)          GPIO19 blower PWM
    //  GPIO2  temp dial (pot)            GPIO20 blower power relay
    //  GPIO3  blower dial (pot)          GPIO21 compressor relay
    //  GPIO4  coolant temp (NTC)         GPIO22 pressure switch
    //  GPIO5  I2C SCL                    GPIO23 heater mono valve
    //  GPIO9  I2C SDA
    //  Free: GPIO6, GPIO7 (both ADC-capable), GPIO8, GPIO15
    //
    // GPIO9 is the boot-mode strap and must be high at reset; the I2C pull-up
    // handles that. GPIO8 and GPIO15 are also straps: never put a relay or
    // low-side driver on GPIO8, 9 or 15.
    // Avoid GPIO12/13 (USB, used by probe-rs) and GPIO16/17 (UART0, the boot
    // ROM prints on it at reset).

    let mut state = HVACState::new();

    // Blower PWM: 25kHz (above audible), 8-bit resolution.
    let mut ledc = Ledc::new(peripherals.LEDC);
    ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);
    let mut blower_timer = ledc.timer::<LowSpeed>(timer::Number::Timer0);
    blower_timer
        .configure(timer::config::Config {
            duty: timer::config::Duty::Duty8Bit,
            clock_source: timer::LSClockSource::APBClk,
            frequency: Rate::from_khz(25),
        })
        .unwrap();
    let mut blower_pwm = ledc.channel(channel::Number::Channel0, peripherals.GPIO19);
    blower_pwm
        .configure(channel::config::Config {
            timer: &blower_timer,
            duty_pct: 0,
            drive_mode: esp_hal::gpio::DriveMode::PushPull,
        })
        .unwrap();
    let mut blower = Blower::new(
        blower_pwm,
        peripherals.GPIO20, // blower power relay
    );

    let mut compressor = Compressor::new(
        peripherals.GPIO22, // pressure switch
        peripherals.GPIO21, // compressor relay
    );

    let mut heater_valve = HeaterValve::new(
        peripherals.GPIO23, // heater-core mono valve
        peripherals.GPIO18, // aux coolant pump relay
    );

    // Flap servos on a PCA9685 board. 100kHz keeps the bus tolerant of
    // longer wires and car electrical noise; it's plenty for 5 servos.
    let i2c = I2c::new(
        peripherals.I2C0,
        I2cConfig::default().with_frequency(Rate::from_khz(100)),
    )
    .unwrap()
    .with_sda(peripherals.GPIO9)
    .with_scl(peripherals.GPIO5);

    // TODO: calibrate each flap's closed/open pulse widths on the car.
    let mut flaps = Flaps::new(
        i2c,
        FlapCals {
            center: ServoCal::new(0),
            defrost: ServoCal::new(1),
            foot: ServoCal::new(2),
            recirc: ServoCal::new(3),
            main_airflow: ServoCal::new(4),
        },
    );
    let mut flap_delay = Delay::new();

    let mut sensors = Sensors::new(
        peripherals.ADC1,
        peripherals.GPIO0,  // cabin temp (TMP36)
        peripherals.GPIO1,  // evap temp (TMP36)
        peripherals.GPIO2,  // temp dial (pot)
        peripherals.GPIO3,  // blower dial (pot)
        peripherals.GPIO4,  // coolant temp (NTC)
    );
    // let mut inputs = Inputs::new();
    // let mut display = Display::new();

    // 100ms control tick: fast enough to pulse the heater valve smoothly.
    const TICK_MS: u32 = 100;
    let mut tick: u32 = 0;

    loop {
        // inputs.update(&mut state);
        sensors.update(&mut state);
        compressor.read(&mut state);
        state.update();
        blower.apply(&state);
        compressor.apply(&state);
        heater_valve.apply(&state);
        flaps.apply(&state.vents, &mut flap_delay);
        // display.render(&state);
        if tick % 10 == 0 {
            defmt::info!(
                "cabin: {}C  set: {}C  coolant: {}C  lockout: {}  valve: {}%  pump: {}",
                state.cabin_temp,
                state.set_point,
                state.coolant_temp,
                state.cold_lockout,
                state.heater_valve_pct,
                state.aux_pump_on
            );
        }
        tick = tick.wrapping_add(1);
        delay.delay_millis(TICK_MS);
    }
}
