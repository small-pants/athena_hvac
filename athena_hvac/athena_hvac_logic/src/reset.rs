//! Working out why the module last reset, for HEARTBEAT.
//!
//! The firmware reads the chip's reset cause and maps it to `HwReset`, and
//! reads a flag the panic handler leaves in RTC memory (which survives
//! everything but a power cycle). `classify` combines the two.

use crate::can_msgs::ResetReason;

/// The chip's own reset cause, reduced to what matters here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HwReset {
    PowerOn,
    /// Any watchdog: the main loop's MWDT, or the RTC/super watchdogs.
    Watchdog,
    Brownout,
    /// Software reset, debugger, USB, or a cause the chip doesn't report.
    Other,
}

/// Written to RTC memory by the panic handler before it halts. Any other
/// value means no panic. A distinctive word, not just 1, so random memory
/// contents are very unlikely to look like a panic.
pub const PANIC_MAGIC: u32 = 0x5041_4E43; // "PANC"

pub fn panic_flag_set(raw: u32) -> bool {
    raw == PANIC_MAGIC
}

/// Combine the hardware cause with the panic flag.
///
/// A panic halts the CPU and the watchdog then resets it, so the hardware
/// reports a watchdog reset; the flag tells the two apart. Power-on and
/// brownout win over the flag, since RTC memory isn't trustworthy across
/// them.
pub fn classify(hw: HwReset, panic_flag: bool) -> ResetReason {
    match hw {
        HwReset::PowerOn => ResetReason::PowerOn,
        HwReset::Brownout => ResetReason::Brownout,
        _ if panic_flag => ResetReason::Panic,
        HwReset::Watchdog => ResetReason::Watchdog,
        HwReset::Other => ResetReason::Other,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plain_causes() {
        assert_eq!(classify(HwReset::PowerOn, false), ResetReason::PowerOn);
        assert_eq!(classify(HwReset::Watchdog, false), ResetReason::Watchdog);
        assert_eq!(classify(HwReset::Brownout, false), ResetReason::Brownout);
        assert_eq!(classify(HwReset::Other, false), ResetReason::Other);
    }

    #[test]
    fn panic_flag_turns_watchdog_into_panic() {
        assert_eq!(classify(HwReset::Watchdog, true), ResetReason::Panic);
        assert_eq!(classify(HwReset::Other, true), ResetReason::Panic);
    }

    #[test]
    fn power_on_and_brownout_ignore_panic_flag() {
        assert_eq!(classify(HwReset::PowerOn, true), ResetReason::PowerOn);
        assert_eq!(classify(HwReset::Brownout, true), ResetReason::Brownout);
    }

    #[test]
    fn only_the_magic_word_counts_as_a_panic() {
        assert!(panic_flag_set(PANIC_MAGIC));
        assert!(!panic_flag_set(0));
        assert!(!panic_flag_set(1));
        assert!(!panic_flag_set(0xFFFF_FFFF));
    }
}
