//! Noise filtering for analog readings.
//!
//! Readings pass through two stages:
//! 1. `median`: several quick samples per tick, keeping the middle one. This
//!    throws away spikes (glow plugs, alternator, relays switching) that an
//!    average would smear in.
//! 2. `Ema`: a running average across ticks, smoothing the slower wander.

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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn median_rejects_a_spike() {
        assert_eq!(median(&mut [1000, 1002, 3300, 998, 1001]), 1001);
    }

    #[test]
    fn ema_starts_at_first_reading_then_smooths() {
        let mut ema = Ema::<3>::new();
        assert_eq!(ema.update(1000), 1000);
        // A step to 1800 moves 1/8 of the way per update.
        assert_eq!(ema.update(1800), 1100);
        for _ in 0..60 {
            ema.update(1800);
        }
        assert!((1790..=1800).contains(&ema.update(1800)));
    }
}
