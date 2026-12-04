//! Noise filtering for analog readings.
//!
//! Readings pass through two stages:
//! 1. `median`: several quick samples per tick, keeping the middle one. This
//!    throws away spikes (glow plugs, alternator, relays switching) that an
//!    average would smear in.
//! 2. `Ema`: a running average across ticks, smoothing the slower wander.
//!
//! Dials then go through `Deadband` so the value only changes when the dial
//! is actually moved.

/// Middle value of the samples. Sorts in place.
pub fn median(samples: &mut [u16]) -> u16 {
    samples.sort_unstable();
    samples[samples.len() / 2]
}

/// Exponential moving average: each new reading counts for 1/2^SHIFT.
/// SHIFT = 3 (1/8) at a 100ms tick settles to a step change in about 2s.
pub struct Ema<const SHIFT: u32> {
    /// Filtered value scaled by 2^SHIFT, to keep fractions in integer maths.
    acc: Option<i32>,
}

impl<const SHIFT: u32> Ema<SHIFT> {
    pub const fn new() -> Self {
        Self { acc: None }
    }

    pub fn update(&mut self, x: u16) -> u16 {
        let x = (x as i32) << SHIFT;
        let acc = match self.acc {
            // First reading: start there instead of ramping up from 0.
            None => x,
            Some(acc) => acc + ((x - acc) >> SHIFT),
        };
        self.acc = Some(acc);
        (acc >> SHIFT) as u16
    }
}

impl<const SHIFT: u32> Default for Ema<SHIFT> {
    fn default() -> Self {
        Self::new()
    }
}

/// Holds an integer output steady until the input moves clearly past it.
///
/// The input is in hundredths of an output step. The output only changes once
/// the input is more than `margin` hundredths from the current output, so a
/// dial sitting between 21 and 22 doesn't flicker between them.
pub struct Deadband {
    out: Option<i32>,
    margin: i32,
}

impl Deadband {
    /// `margin` in hundredths of a step; 60 means 0.6 of a step.
    pub const fn new(margin: i32) -> Self {
        Self { out: None, margin }
    }

    pub fn update(&mut self, x_hundredths: i32) -> i32 {
        let rounded = (x_hundredths + 50).div_euclid(100);
        let out = match self.out {
            Some(out) if (x_hundredths - out * 100).abs() <= self.margin => out,
            _ => rounded,
        };
        self.out = Some(out);
        out
    }
}
