//! HVAC_CMD freshness: staleness, the hold period and the fallback.

use crate::can_msgs::HvacCmd;
use crate::settings::Settings;
use crate::tunables::{CMD_HOLD_TICKS, CMD_STALE_TICKS};

/// Tracks how long it's been since the last valid HVAC_CMD.
///
/// - Stale after `CMD_STALE_TICKS` (1 s) with no valid frame.
/// - While stale, the last applied settings are held for `CMD_HOLD_TICKS`
///   (10 min), then the safe default is applied once.
/// - A valid frame is followed immediately, stale or not.
pub struct CommandLink {
    /// Ticks since the last valid frame (or since boot), saturating.
    ticks_since_valid: u32,
    /// The safe default is already in place, from boot or a previous
    /// fallback, so there's nothing to re-apply.
    at_safe_default: bool,
}

impl CommandLink {
    /// At boot the settings are already the boot default, which is the safe
    /// default, and the staleness clock starts from boot.
    pub const fn new() -> Self {
        Self { ticks_since_valid: 0, at_safe_default: true }
    }

    /// Call once per control tick with the newest valid HVAC_CMD received
    /// during that tick, if any.
    pub fn tick(&mut self, cmd: Option<&HvacCmd>, settings: &mut Settings) {
        match cmd {
            Some(cmd) => {
                settings.apply_command(cmd);
                self.ticks_since_valid = 0;
                self.at_safe_default = false;
            }
            None => {
                self.ticks_since_valid = self.ticks_since_valid.saturating_add(1);
                if self.ticks_since_valid >= CMD_STALE_TICKS + CMD_HOLD_TICKS
                    && !self.at_safe_default
                {
                    settings.apply_safe_default();
                    self.at_safe_default = true;
                }
            }
        }
    }

    pub fn is_stale(&self) -> bool {
        self.ticks_since_valid >= CMD_STALE_TICKS
    }
}

impl Default for CommandLink {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::can_msgs::FanSetting;

    fn cmd() -> HvacCmd {
        HvacCmd {
            set_temp: 2400,
            off: false,
            auto: true,
            ac: true,
            recirc: true,
            defrost: false,
            upper: false,
            lower: false,
            fan: FanSetting::High,
        }
    }

    fn quiet(link: &mut CommandLink, s: &mut Settings, ticks: u32) {
        for _ in 0..ticks {
            link.tick(None, s);
        }
    }

    #[test]
    fn stale_after_exactly_one_second() {
        let mut link = CommandLink::new();
        let mut s = Settings::boot_default();
        link.tick(Some(&cmd()), &mut s);
        assert!(!link.is_stale());
        quiet(&mut link, &mut s, 9); // 900 ms
        assert!(!link.is_stale());
        quiet(&mut link, &mut s, 1); // 1000 ms
        assert!(link.is_stale());
    }

    #[test]
    fn stale_from_boot_without_frames() {
        let mut link = CommandLink::new();
        let mut s = Settings::boot_default();
        quiet(&mut link, &mut s, 9);
        assert!(!link.is_stale());
        quiet(&mut link, &mut s, 1);
        assert!(link.is_stale());
        assert_eq!(s, Settings::boot_default());
    }

    #[test]
    fn holds_for_ten_minutes_then_safe_default() {
        let mut link = CommandLink::new();
        let mut s = Settings::boot_default();
        link.tick(Some(&cmd()), &mut s);
        let commanded = s;

        // 1 s to go stale, then 10 min of hold, minus one tick.
        quiet(&mut link, &mut s, 10 + 6000 - 1);
        assert_eq!(s, commanded, "settings held during the 10 minute hold");

        quiet(&mut link, &mut s, 1);
        assert_eq!(s, Settings { set_point: 2400, ..Settings::boot_default() });
    }

    #[test]
    fn staleness_never_sets_off() {
        let mut link = CommandLink::new();
        let mut s = Settings::boot_default();
        link.tick(Some(&cmd()), &mut s);
        quiet(&mut link, &mut s, 20_000);
        assert!(!s.off);
    }

    #[test]
    fn staleness_never_clears_an_applied_off() {
        let mut link = CommandLink::new();
        let mut s = Settings::boot_default();
        link.tick(Some(&HvacCmd { off: true, ..cmd() }), &mut s);
        quiet(&mut link, &mut s, 20_000);
        assert!(s.off);
    }

    #[test]
    fn recovers_immediately_when_frames_return() {
        let mut link = CommandLink::new();
        let mut s = Settings::boot_default();
        link.tick(Some(&cmd()), &mut s);
        quiet(&mut link, &mut s, 7000); // well past the fallback
        assert!(link.is_stale());

        let next = HvacCmd { set_temp: 1900, fan: FanSetting::Med, ..cmd() };
        link.tick(Some(&next), &mut s);
        assert!(!link.is_stale());
        assert_eq!(s.set_point, 1900);
        assert_eq!(s.fan, FanSetting::Med);
        assert!(s.auto && s.ac);
    }

    #[test]
    fn follows_first_frame_after_boot() {
        let mut link = CommandLink::new();
        let mut s = Settings::boot_default();
        quiet(&mut link, &mut s, 3);
        link.tick(Some(&cmd()), &mut s);
        assert_eq!(s.fan, FanSetting::High);
        assert_eq!(s.set_point, 2400);
    }

    #[test]
    fn second_outage_falls_back_again() {
        let mut link = CommandLink::new();
        let mut s = Settings::boot_default();
        link.tick(Some(&cmd()), &mut s);
        quiet(&mut link, &mut s, 6010);
        link.tick(Some(&cmd()), &mut s);
        assert_eq!(s.fan, FanSetting::High);
        quiet(&mut link, &mut s, 6010);
        assert_eq!(s.fan, FanSetting::Low);
    }
}
