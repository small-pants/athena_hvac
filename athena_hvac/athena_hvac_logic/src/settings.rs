//! The climate settings this module is applying, and how an HVAC_CMD updates
//! them.
//!
//! `Settings` is the latched copy of the driver's request: from the last valid
//! HVAC_CMD, or from a default when there hasn't been one. `HVACState::update`
//! turns it into outputs, with the interlocks having the final say.

use crate::can_msgs::{FanSetting, HvacCmd};
use crate::tunables::{BOOT_SET_POINT, SET_POINT_MAX, SET_POINT_MIN};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Settings {
    pub off: bool,
    pub auto: bool,
    pub ac: bool,
    pub recirc: bool,
    pub defrost: bool,
    pub upper: bool,
    pub lower: bool,
    pub fan: FanSetting,
    /// Hundredths of °C, always within SET_POINT_MIN..=SET_POINT_MAX.
    pub set_point: i32,
}

impl Settings {
    /// Applied at boot until the first valid HVAC_CMD.
    pub const fn boot_default() -> Self {
        Self {
            off: false,
            auto: false,
            ac: false,
            recirc: false,
            defrost: false,
            upper: true,
            lower: true,
            fan: FanSetting::Low,
            set_point: BOOT_SET_POINT,
        }
    }

    /// Applied after HVAC_CMD has been stale for the hold period.
    ///
    /// Same as the boot default except it keeps the set point, and keeps OFF
    /// exactly as it was: a quiet bus never turns the system off, and never
    /// turns it back on either.
    pub fn apply_safe_default(&mut self) {
        *self = Self {
            off: self.off,
            set_point: self.set_point,
            ..Self::boot_default()
        };
    }

    /// Latch a valid HVAC_CMD.
    ///
    /// OFF overrides every other field: while it's set the rest of the frame
    /// is ignored, so the set point and buttons from before OFF are still
    /// there when the system comes back on.
    pub fn apply_command(&mut self, cmd: &HvacCmd) {
        if cmd.off {
            self.off = true;
            return;
        }
        *self = Self {
            off: false,
            auto: cmd.auto,
            ac: cmd.ac,
            recirc: cmd.recirc,
            defrost: cmd.defrost,
            upper: cmd.upper,
            lower: cmd.lower,
            fan: cmd.fan,
            set_point: (cmd.set_temp as i32).clamp(SET_POINT_MIN, SET_POINT_MAX),
        };
    }
}

impl Default for Settings {
    fn default() -> Self {
        Self::boot_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    pub(crate) fn cmd() -> HvacCmd {
        HvacCmd {
            set_temp: 2200,
            off: false,
            auto: true,
            ac: true,
            recirc: true,
            defrost: false,
            upper: false,
            lower: true,
            fan: FanSetting::Med,
        }
    }

    #[test]
    fn boot_default_matches_spec() {
        let s = Settings::boot_default();
        assert!(!s.off && !s.auto && !s.ac && !s.recirc && !s.defrost);
        assert!(s.upper && s.lower);
        assert_eq!(s.fan, FanSetting::Low);
        assert_eq!(s.set_point, 2100);
    }

    #[test]
    fn command_is_latched() {
        let mut s = Settings::boot_default();
        s.apply_command(&cmd());
        assert_eq!(
            s,
            Settings {
                off: false,
                auto: true,
                ac: true,
                recirc: true,
                defrost: false,
                upper: false,
                lower: true,
                fan: FanSetting::Med,
                set_point: 2200,
            }
        );
    }

    #[test]
    fn set_point_is_clamped() {
        let mut s = Settings::boot_default();
        s.apply_command(&HvacCmd { set_temp: 1000, ..cmd() });
        assert_eq!(s.set_point, 1550);
        s.apply_command(&HvacCmd { set_temp: 3500, ..cmd() });
        assert_eq!(s.set_point, 2950);
    }

    #[test]
    fn off_ignores_other_fields_and_keeps_set_point() {
        let mut s = Settings::boot_default();
        s.apply_command(&cmd());
        let before = s;
        s.apply_command(&HvacCmd {
            off: true,
            set_temp: 1600,
            defrost: true,
            fan: FanSetting::High,
            ..cmd()
        });
        assert_eq!(s, Settings { off: true, ..before });
    }

    #[test]
    fn set_point_survives_off_and_back_on() {
        let mut s = Settings::boot_default();
        s.apply_command(&HvacCmd { set_temp: 2400, ..cmd() });
        s.apply_command(&HvacCmd { off: true, set_temp: 1600, ..cmd() });
        assert_eq!(s.set_point, 2400);
        // OVHD clears OFF and sends its current set point again.
        s.apply_command(&HvacCmd { set_temp: 2400, ..cmd() });
        assert!(!s.off);
        assert_eq!(s.set_point, 2400);
    }

    #[test]
    fn safe_default_keeps_off_and_set_point() {
        let mut s = Settings::boot_default();
        s.apply_command(&HvacCmd { set_temp: 2600, defrost: true, ..cmd() });
        s.apply_safe_default();
        assert_eq!(s, Settings { set_point: 2600, ..Settings::boot_default() });

        let mut s = Settings::boot_default();
        s.apply_command(&HvacCmd { off: true, ..cmd() });
        s.apply_safe_default();
        assert!(s.off, "safe default must not clear an applied OFF");
    }
}
