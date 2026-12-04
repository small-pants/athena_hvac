//! Temperature and blower dials, read through an ADS1115 ADC on I2C.
//!
//! Wiring: each pot's ends to 3.3V and GND, wiper to the ADS1115 input
//! (A0 = temperature dial, A1 = blower dial). Power the ADS1115 from 3.3V.

use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;

use crate::filter::{Deadband, Ema};
use crate::state::HVACState;

/// ADDR pin tied to GND.
pub const ADS1115_ADDR: u8 = 0x48;

const REG_CONVERSION: u8 = 0x00;
const REG_CONFIG: u8 = 0x01;

// Config register fields
const OS_START: u16 = 1 << 15; // start a single conversion
const PGA_4_096V: u16 = 0b001 << 9; // full scale +-4.096V, covers 0-3.3V
const MODE_SINGLE: u16 = 1 << 8;
const DR_475SPS: u16 = 0b110 << 5; // ~2.1ms per conversion
const COMP_DISABLE: u16 = 0b11;
/// Conversion time at 475SPS, plus margin.
const CONVERSION_US: u32 = 2_500;

/// Full-scale span of the dials, in mV.
const DIAL_MAX_MV: i32 = 3300;

#[derive(Clone, Copy)]
enum Input {
    A0 = 0b100, // A0 vs GND
    A1 = 0b101, // A1 vs GND
}

pub struct Dials<I> {
    i2c: I,
    temp_ema: Ema<2>,
    blower_ema: Ema<2>,
    /// Set point steps of 1°C; switches only past 0.6°C of dial movement.
    temp_deadband: Deadband,
    /// Blower steps of 1/255; ignores wobble of up to 3 steps.
    blower_deadband: Deadband,
    warned: bool,
}

impl<I: I2c> Dials<I> {
    pub fn new(i2c: I) -> Self {
        Self {
            i2c,
            // Dials need to feel responsive, so a lighter average than the
            // temperature sensors (1/4 per tick, settles in under a second).
            temp_ema: Ema::new(),
            blower_ema: Ema::new(),
            temp_deadband: Deadband::new(60),
            blower_deadband: Deadband::new(300),
            warned: false,
        }
    }

    /// Read both dials into `state`. On an I2C error the previous values are
    /// kept, so a glitch doesn't jump the set point or blower.
    pub fn update(&mut self, state: &mut HVACState, delay: &mut impl DelayNs) {
        let (Ok(temp_mv), Ok(blower_mv)) =
            (self.read_mv(Input::A0, delay), self.read_mv(Input::A1, delay))
        else {
            if !self.warned {
                defmt::warn!("ADS1115 not responding; dials not updating");
                self.warned = true;
            }
            return;
        };
        self.warned = false;

        let temp_mv = self.temp_ema.update(temp_mv) as i32;
        let blower_mv = self.blower_ema.update(blower_mv) as i32;

        // Set point range 16-30°C, in hundredths of a degree for the deadband.
        const MIN_C: i32 = 16;
        const MAX_C: i32 = 30;
        let temp_hundredths = MIN_C * 100 + temp_mv * (MAX_C - MIN_C) * 100 / DIAL_MAX_MV;
        state.set_point = self.temp_deadband.update(temp_hundredths).clamp(MIN_C, MAX_C);

        let blower_hundredths = blower_mv * 255 * 100 / DIAL_MAX_MV;
        state.blower_dial = self.blower_deadband.update(blower_hundredths).clamp(0, 255) as u8;
    }

    /// One single-shot conversion, in mV. Negative readings (noise around
    /// 0V) clamp to 0.
    fn read_mv(&mut self, input: Input, delay: &mut impl DelayNs) -> Result<u16, I::Error> {
        let config = OS_START
            | ((input as u16) << 12)
            | PGA_4_096V
            | MODE_SINGLE
            | DR_475SPS
            | COMP_DISABLE;
        let [hi, lo] = config.to_be_bytes();
        self.i2c.write(ADS1115_ADDR, &[REG_CONFIG, hi, lo])?;
        delay.delay_us(CONVERSION_US);

        let mut buf = [0u8; 2];
        self.i2c.write_read(ADS1115_ADDR, &[REG_CONVERSION], &mut buf)?;
        let raw = i16::from_be_bytes(buf);
        // At +-4.096V full scale, 1 count = 0.125mV.
        Ok((raw.max(0) / 8) as u16)
    }
}
