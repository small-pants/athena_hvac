#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use athena_hvac::{
    TICK_MS,
    blower::Blower,
    can_bus::CanBus,
    compressor::Compressor,
    flaps::{FlapCals, Flaps, ServoCal},
    heater_valve::HeaterValve,
    logic::{
        can_msgs::{HVAC_HEARTBEAT_ID, HVAC_NODE_ID, HVAC_STATUS_ID, Heartbeat},
        link::CommandLink,
        state::HVACState,
        tunables::STATUS_EVERY_TICKS,
    },
    reset_info,
    sensors::Sensors,
};
use defmt::Debug2Format;
use defmt_rtt as _;
use esp_backtrace as _;
use esp_hal::delay::Delay;
use esp_hal::i2c::master::{Config as I2cConfig, I2c};
use esp_hal::ledc::{
    LSGlobalClkSource, Ledc, LowSpeed,
    channel::{self, ChannelIFace},
    timer::{self, TimerIFace},
};
use esp_hal::time::{Duration, Instant, Rate};
use esp_hal::timer::timg::{MwdtStage, TimerGroup};
use esp_hal::twai::{BaudRate, TwaiConfiguration, TwaiMode};
use esp_hal::{clock::CpuClock, main};

esp_bootloader_esp_idf::esp_app_desc!();

const fn parse_u8(s: &str) -> u8 {
    match u8::from_str_radix(s, 10) {
        Ok(v) => v,
        Err(_) => 0,
    }
}
const FW_MAJOR: u8 = parse_u8(env!("CARGO_PKG_VERSION_MAJOR"));
const FW_MINOR: u8 = parse_u8(env!("CARGO_PKG_VERSION_MINOR"));

#[allow(clippy::large_stack_frames)]
#[main]
fn main() -> ! {
    let delay = Delay::new();
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    let reset_reason = reset_info::take_reset_reason();
    defmt::info!(
        "athena_hvac {}.{} booting, last reset: {}",
        FW_MAJOR,
        FW_MINOR,
        Debug2Format(&reset_reason)
    );

    // Pin map
    //  GPIO0  cabin temp (TMP36)         GPIO18 aux coolant pump relay
    //  GPIO1  evap temp (TMP36)          GPIO19 blower PWM
    //  GPIO4  coolant temp (NTC)         GPIO20 blower power relay
    //  GPIO5  I2C SCL                    GPIO21 compressor relay
    //  GPIO6  TWAI TX (to transceiver)   GPIO22 pressure switch
    //  GPIO7  TWAI RX (from transceiver) GPIO23 heater mono valve
    //  GPIO9  I2C SDA
    //  Free: GPIO2, GPIO3 (both ADC-capable), GPIO8, GPIO15
    //
    //  I2C devices: PCA9685 servo driver 0x40 (flap servos on outputs 0-4).
    //  CAN: 3.3V transceiver (SN65HVD230 or TJA1051T/3), 500 kbit/s. No 120R
    //  termination on this module: it's a mid-bus drop.
    //
    // GPIO9 is the boot-mode strap and must be high at reset; the I2C pull-up
    // handles that. GPIO8 and GPIO15 are also straps: never put a relay or
    // low-side driver on GPIO8, 9 or 15.
    // Avoid GPIO12/13 (USB, used by probe-rs) and GPIO16/17 (UART0, the boot
    // ROM prints on it at reset).

    let mut state = HVACState::new();
    let mut link = CommandLink::new();

    // Blower PWM: 25kHz (above audible), 8-bit resolution. If any of this
    // fails the blower stays off (relay open) and everything else runs.
    let mut ledc = Ledc::new(peripherals.LEDC);
    ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);
    let mut blower_timer = ledc.timer::<LowSpeed>(timer::Number::Timer0);
    let blower_pwm = match blower_timer.configure(timer::config::Config {
        duty: timer::config::Duty::Duty8Bit,
        clock_source: timer::LSClockSource::APBClk,
        frequency: Rate::from_khz(25),
    }) {
        Ok(()) => {
            let mut pwm = ledc.channel(channel::Number::Channel0, peripherals.GPIO19);
            match pwm.configure(channel::config::Config {
                timer: &blower_timer,
                duty_pct: 0,
                drive_mode: esp_hal::gpio::DriveMode::PushPull,
            }) {
                Ok(()) => Some(pwm),
                Err(e) => {
                    defmt::error!("blower PWM channel setup failed: {}; blower disabled", e);
                    None
                }
            }
        }
        Err(e) => {
            defmt::error!("blower PWM timer setup failed: {}; blower disabled", e);
            None
        }
    };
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

    // Flap servos on a PCA9685 board. 100kHz keeps the I2C bus tolerant of
    // longer wires and car electrical noise.
    // TODO: calibrate each flap's closed/open pulse widths on the car.
    let mut flaps = match I2c::new(
        peripherals.I2C0,
        I2cConfig::default().with_frequency(Rate::from_khz(100)),
    ) {
        Ok(i2c) => Some(Flaps::new(
            i2c.with_sda(peripherals.GPIO9).with_scl(peripherals.GPIO5),
            FlapCals {
                center: ServoCal::new(0),
                defrost: ServoCal::new(1),
                foot: ServoCal::new(2),
                recirc: ServoCal::new(3),
                main_airflow: ServoCal::new(4),
            },
        )),
        Err(e) => {
            defmt::error!("I2C setup failed: {}; flaps disabled", e);
            None
        }
    };
    let mut i2c_delay = Delay::new();

    let mut sensors = Sensors::new(
        peripherals.ADC1,
        peripherals.GPIO0, // cabin temp (TMP36)
        peripherals.GPIO1, // evap temp (TMP36)
        peripherals.GPIO4, // coolant temp (NTC)
    );

    let mut can = CanBus::new(TwaiConfiguration::new(
        peripherals.TWAI0,
        peripherals.GPIO7, // RX
        peripherals.GPIO6, // TX
        BaudRate::B500K,
        TwaiMode::Normal,
    ));
    let mut can_delay = Delay::new();

    // Watchdog: if the loop stops running for 1s (a hang, a stuck bus, a
    // panic), the chip resets. Reset puts every output back to its unpowered
    // state: relays off, compressor off, heater valve open. Fed only at the
    // end of the main loop.
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let mut wdt = timg0.wdt;
    wdt.set_timeout(MwdtStage::Stage0, Duration::from_millis(1000));
    wdt.enable();

    let tick_period = Duration::from_millis(TICK_MS as u64);
    let mut next_tick = Instant::now() + tick_period;
    let mut tick: u32 = 0;
    let mut was_stale = false;

    loop {
        // Inputs.
        sensors.update(&mut state);
        compressor.read(&mut state);
        can.service();
        let cmd = can.receive_cmd();
        link.tick(cmd.as_ref(), &mut state.settings);

        // Control.
        state.update();

        // Outputs.
        blower.apply(&state);
        compressor.apply(&state);
        heater_valve.apply(&state);
        if let Some(flaps) = flaps.as_mut() {
            flaps.apply(&state.vents, &mut i2c_delay);
        }
        state.servo_driver_fault = flaps.as_ref().is_none_or(|f| f.faulted());

        // Bus.
        let stale = link.is_stale();
        if stale != was_stale {
            if stale {
                defmt::warn!("HVAC_CMD stale: holding last settings");
            } else {
                defmt::info!("HVAC_CMD back");
            }
            was_stale = stale;
        }
        let status = state.status(stale);
        if tick % STATUS_EVERY_TICKS == 0 {
            can.send(HVAC_STATUS_ID, &status.encode(), &mut can_delay);
        }
        let heartbeat = Heartbeat {
            node_id: HVAC_NODE_ID,
            uptime_s: Instant::now().duration_since_epoch().as_secs().min(u32::MAX as u64) as u32,
            power_state: state.power_state(),
            reset_reason,
            fw_major: FW_MAJOR,
            fw_minor: FW_MINOR,
            fault_count: status.faults.count(),
        };
        can.send(HVAC_HEARTBEAT_ID, &heartbeat.encode(), &mut can_delay);

        if tick % 10 == 0 {
            defmt::info!(
                "mode: {}  cabin: {}  set: {}  coolant: {}  valve: {}%  blower: {}  comp: {}  faults: {:#08b}",
                Debug2Format(&state.mode),
                state.cabin_temp,
                state.settings.set_point,
                state.coolant_temp,
                state.heater_valve_pct,
                state.blower_duty,
                state.compressor_on,
                status.faults.bits()
            );
        }
        tick = tick.wrapping_add(1);

        // Fixed 100 ms period, so HEARTBEAT really goes out every 100 ms and
        // HVAC_STATUS every 200 ms. If a tick overruns, start the next one
        // straight away and re-sync.
        wdt.feed();
        let now = Instant::now();
        if now < next_tick {
            delay.delay(next_tick - now);
        } else {
            next_tick = now;
        }
        next_tick += tick_period;
    }
}
