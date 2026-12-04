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
    dials::Dials,
    flaps::{FlapCals, Flaps, ServoCal},
    heater_valve::HeaterValve,
    sensors::Sensors,
    state::HVACState,
    TICK_MS,
};
use core::cell::RefCell;
use defmt_rtt as _;
use embedded_hal_bus::i2c::RefCellDevice;
use esp_hal::{clock::CpuClock, main};
use esp_hal::delay::Delay;
use esp_hal::i2c::master::{Config as I2cConfig, I2c};
use esp_hal::ledc::{
    LSGlobalClkSource, Ledc, LowSpeed,
    channel::{self, ChannelIFace},
    timer::{self, TimerIFace},
};
use esp_hal::time::{Duration, Rate};
use esp_hal::timer::timg::{MwdtStage, TimerGroup};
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
    //  GPIO4  coolant temp (NTC)         GPIO20 blower power relay
    //  GPIO5  I2C SCL                    GPIO21 compressor relay
    //  GPIO9  I2C SDA                    GPIO22 pressure switch
    //                                    GPIO23 heater mono valve
    //  Free: GPIO2, GPIO3, GPIO6, GPIO7 (all ADC-capable), GPIO8, GPIO15
    //
    //  I2C devices: PCA9685 servo driver 0x40 (flap servos on outputs 0-4),
    //  ADS1115 ADC 0x48 (A0 temp dial, A1 blower dial).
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

    // Shared I2C bus. 100kHz keeps it tolerant of longer wires and car
    // electrical noise, and is plenty for what's on it.
    let i2c = I2c::new(
        peripherals.I2C0,
        I2cConfig::default().with_frequency(Rate::from_khz(100)),
    )
    .unwrap()
    .with_sda(peripherals.GPIO9)
    .with_scl(peripherals.GPIO5);
    let i2c_bus = RefCell::new(i2c);

    let mut dials = Dials::new(RefCellDevice::new(&i2c_bus));

    // TODO: calibrate each flap's closed/open pulse widths on the car.
    let mut flaps = Flaps::new(
        RefCellDevice::new(&i2c_bus),
        FlapCals {
            center: ServoCal::new(0),
            defrost: ServoCal::new(1),
            foot: ServoCal::new(2),
            recirc: ServoCal::new(3),
            main_airflow: ServoCal::new(4),
        },
    );
    let mut i2c_delay = Delay::new();

    let mut sensors = Sensors::new(
        peripherals.ADC1,
        peripherals.GPIO0,  // cabin temp (TMP36)
        peripherals.GPIO1,  // evap temp (TMP36)
        peripherals.GPIO4,  // coolant temp (NTC)
    );
    // let mut inputs = Inputs::new();
    // let mut display = Display::new();

    let mut tick: u32 = 0;

    // Watchdog: if the loop stops running for 2s (a hang, a stuck I2C bus),
    // the chip resets. Reset puts every output back to its unpowered state:
    // relays off, compressor off, heater valve open.
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let mut wdt = timg0.wdt;
    wdt.set_timeout(MwdtStage::Stage0, Duration::from_millis(2000));
    wdt.enable();

    loop {
        // inputs.update(&mut state);
        sensors.update(&mut state);
        dials.update(&mut state, &mut i2c_delay);
        compressor.read(&mut state);
        state.update();
        blower.apply(&state);
        compressor.apply(&state);
        heater_valve.apply(&state);
        flaps.apply(&state.vents, &mut i2c_delay);
        // display.render(&state);
        if tick % 10 == 0 {
            defmt::info!(
                "cabin: {}C  set: {}C  coolant: {}C  lockout: {}  valve: {}%  pump: {}  comp: {}  frozen: {}",
                state.cabin_temp,
                state.set_point,
                state.coolant_temp,
                state.cold_lockout,
                state.heater_valve_pct,
                state.aux_pump_on,
                state.compressor_on,
                state.evap_frozen
            );
        }
        tick = tick.wrapping_add(1);
        wdt.feed();
        delay.delay_millis(TICK_MS);
    }
}
