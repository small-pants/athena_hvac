//! Air-flap servos (hobby PWM servos replacing the factory vacuum pods),
//! driven through a PCA9685 16-channel PWM board on I2C.

use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;

use athena_hvac_logic::state::VentConfig;

/// Default PCA9685 address (all address jumpers open).
pub const PCA9685_ADDR: u8 = 0x40;

// PCA9685 registers
const MODE1: u8 = 0x00;
const MODE2: u8 = 0x01;
const LED0_ON_L: u8 = 0x06;
const PRE_SCALE: u8 = 0xFE;

// MODE1 bits
const MODE1_AI: u8 = 1 << 5; // register auto-increment
const MODE1_SLEEP: u8 = 1 << 4;
// MODE2 bits
const MODE2_OUTDRV: u8 = 1 << 2; // push-pull outputs

/// 25MHz internal oscillator / (4096 * 50Hz) - 1, rounded.
const PRESCALE_50HZ: u8 = 121;
/// Actual frame period that prescale gives: 4096 * 122 / 25MHz.
const PERIOD_US: u32 = 19_988;

/// Pulse widths for one flap, in microseconds. Set these per flap while
/// fitting the servos. `closed_us` may be larger than `open_us` if a servo is
/// mounted the other way round.
#[derive(Clone, Copy)]
pub struct ServoCal {
    /// PCA9685 output number (0-15).
    pub channel: u8,
    pub closed_us: u16,
    pub open_us: u16,
}

impl ServoCal {
    /// Standard hobby-servo range. Most servos accept 1000-2000us safely;
    /// widen it only after checking the flap doesn't hit its end stop.
    pub const fn new(channel: u8) -> Self {
        Self { channel, closed_us: 1000, open_us: 2000 }
    }

    /// PCA9685 counts (out of 4096) for `pct` percent from closed to open.
    fn counts(&self, pct: u8) -> u16 {
        let pct = pct.min(100) as i32;
        let closed = self.closed_us as i32;
        let open = self.open_us as i32;
        let us = (closed + (open - closed) * pct / 100) as u32;
        (us * 4096 / PERIOD_US).min(4095) as u16
    }
}

/// Which PCA9685 output each flap is on, and its calibration.
pub struct FlapCals {
    pub center: ServoCal,
    pub defrost: ServoCal,
    pub foot: ServoCal,
    pub recirc: ServoCal,
    pub main_airflow: ServoCal,
}

pub struct Flaps<I> {
    i2c: I,
    cals: FlapCals,
    /// False until the PCA9685 has been set up. If the board is missing or
    /// stops answering, we keep retrying instead of stopping the whole
    /// controller.
    ready: bool,
    /// Already logged the current failure (avoids spamming every tick).
    warned: bool,
}

impl<I: I2c> Flaps<I> {
    pub fn new(i2c: I, cals: FlapCals) -> Self {
        Self { i2c, cals, ready: false, warned: false }
    }

    /// True while the PCA9685 isn't responding (flaps not moving).
    pub fn faulted(&self) -> bool {
        !self.ready
    }

    /// Call once per control-loop tick.
    pub fn apply(&mut self, vents: &VentConfig, delay: &mut impl DelayNs) {
        if !self.ready {
            match self.init(delay) {
                Ok(()) => {
                    self.ready = true;
                    self.warned = false;
                    defmt::info!("PCA9685 ready");
                }
                Err(_) => {
                    if !self.warned {
                        defmt::warn!("PCA9685 not responding; flaps not moving");
                        self.warned = true;
                    }
                    return;
                }
            }
        }

        let moves = [
            (self.cals.center, vents.center),
            (self.cals.defrost, vents.defrost),
            (self.cals.foot, vents.foot),
            (self.cals.recirc, vents.recirc),
            (self.cals.main_airflow, vents.main_airflow),
        ];
        for (cal, pct) in moves {
            if self.set_channel(cal.channel, cal.counts(pct)).is_err() {
                defmt::warn!("PCA9685 write failed; will re-initialize");
                self.ready = false;
                return;
            }
        }
    }

    fn init(&mut self, delay: &mut impl DelayNs) -> Result<(), I::Error> {
        // The prescaler can only be changed while asleep.
        self.i2c.write(PCA9685_ADDR, &[MODE1, MODE1_SLEEP | MODE1_AI])?;
        self.i2c.write(PCA9685_ADDR, &[PRE_SCALE, PRESCALE_50HZ])?;
        self.i2c.write(PCA9685_ADDR, &[MODE2, MODE2_OUTDRV])?;
        self.i2c.write(PCA9685_ADDR, &[MODE1, MODE1_AI])?;
        // Oscillator needs 500us to start after waking.
        delay.delay_us(500);
        Ok(())
    }

    fn set_channel(&mut self, channel: u8, off_counts: u16) -> Result<(), I::Error> {
        // Pulse starts at count 0 and ends at `off_counts`.
        let reg = LED0_ON_L + 4 * channel;
        let [off_l, off_h] = off_counts.to_le_bytes();
        self.i2c.write(PCA9685_ADDR, &[reg, 0, 0, off_l, off_h])
    }
}
