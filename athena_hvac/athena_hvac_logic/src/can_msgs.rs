//! Athena CAN message definitions used by the HVAC module.
//!
//! STAND-IN: the `athena-can` crate from `athena_controllers` was not
//! reachable when this was written. These IDs, layouts and the HVAC node id
//! are this module's own choices. Replace this module with `athena-can` once
//! it's available, and update the layouts below if they differ.
//!
//! Classic CAN 2.0B, 11-bit IDs, 500 kbit/s. Multi-byte fields are
//! little-endian. Temperatures are hundredths of °C as i16.

// ---- IDs ---------------------------------------------------------------------

/// Driver's requested climate settings, from OVHD every 100 ms and on change.
pub const HVAC_CMD_ID: u16 = 0x400;
/// What this module actually applied, every 200 ms.
pub const HVAC_STATUS_ID: u16 = 0x401;
/// Heartbeats are sent on `HEARTBEAT_BASE_ID + node id`.
pub const HEARTBEAT_BASE_ID: u16 = 0x700;

/// STAND-IN: HVAC node id, chosen here because `athena-can` wasn't available.
pub const HVAC_NODE_ID: u8 = 0x07;
pub const HVAC_HEARTBEAT_ID: u16 = HEARTBEAT_BASE_ID + HVAC_NODE_ID as u16;

// ---- Shared field types ------------------------------------------------------

/// FAN selector position as commanded by OVHD.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FanSetting {
    Auto = 0,
    Low = 1,
    Med = 2,
    High = 3,
}

impl FanSetting {
    fn from_code(code: u8) -> Option<Self> {
        match code {
            0 => Some(Self::Auto),
            1 => Some(Self::Low),
            2 => Some(Self::Med),
            3 => Some(Self::High),
            _ => None,
        }
    }
}

/// Fan level actually applied, as reported in HVAC_STATUS. Unlike
/// `FanSetting` it can be `Off`: the system is OFF, or the cold-engine
/// lockout is holding the blower.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FanLevel {
    Off = 0,
    Auto = 1,
    Low = 2,
    Med = 3,
    High = 4,
}

/// Why the module last reset, as reported in HEARTBEAT.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResetReason {
    PowerOn = 0,
    Watchdog = 1,
    Panic = 2,
    Brownout = 3,
    Other = 4,
}

/// Module power state, as reported in HEARTBEAT.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PowerState {
    /// Running the cabin (HVAC not OFF).
    Running = 1,
    /// HVAC OFF applied: outputs idle, still on the bus.
    Standby = 2,
}

// ---- HVAC_CMD (0x400), received --------------------------------------------
//
// DLC 4 (frames padded to 8 are accepted):
//   byte 0-1  set temperature, i16, 0.01 °C
//   byte 2    bit 0 OFF, 1 AUTO, 2 A/C, 3 RECIRC, 4 DEFROST, 5 UPPER, 6 LOWER
//   byte 3    FAN: 0 AUTO, 1 LOW, 2 MED, 3 HIGH

pub const HVAC_CMD_DLC: usize = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HvacCmd {
    /// Requested set point, hundredths of °C.
    pub set_temp: i16,
    pub off: bool,
    pub auto: bool,
    pub ac: bool,
    pub recirc: bool,
    pub defrost: bool,
    pub upper: bool,
    pub lower: bool,
    pub fan: FanSetting,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecodeError {
    WrongId,
    TooShort,
    BadFan(u8),
}

// Button bits, shared by HVAC_CMD byte 2 and HVAC_STATUS byte 4.
const BIT_OFF: u8 = 1 << 0;
const BIT_AUTO: u8 = 1 << 1;
const BIT_AC: u8 = 1 << 2;
const BIT_RECIRC: u8 = 1 << 3;
const BIT_DEFROST: u8 = 1 << 4;
const BIT_UPPER: u8 = 1 << 5;
const BIT_LOWER: u8 = 1 << 6;
const BIT_COMPRESSOR: u8 = 1 << 7;

impl HvacCmd {
    /// Decode a received frame. Only a frame that decodes counts as a valid
    /// command (and so resets the staleness timer).
    pub fn decode(id: u16, data: &[u8]) -> Result<Self, DecodeError> {
        if id != HVAC_CMD_ID {
            return Err(DecodeError::WrongId);
        }
        let [t0, t1, flags, fan, ..] = *data else {
            return Err(DecodeError::TooShort);
        };
        let fan = FanSetting::from_code(fan).ok_or(DecodeError::BadFan(fan))?;
        Ok(Self {
            set_temp: i16::from_le_bytes([t0, t1]),
            off: flags & BIT_OFF != 0,
            auto: flags & BIT_AUTO != 0,
            ac: flags & BIT_AC != 0,
            recirc: flags & BIT_RECIRC != 0,
            defrost: flags & BIT_DEFROST != 0,
            upper: flags & BIT_UPPER != 0,
            lower: flags & BIT_LOWER != 0,
            fan,
        })
    }

    /// Encode, as OVHD would send it. Used by tests and bench tools.
    pub fn encode(&self) -> [u8; HVAC_CMD_DLC] {
        let [t0, t1] = self.set_temp.to_le_bytes();
        let flags = flag(self.off, BIT_OFF)
            | flag(self.auto, BIT_AUTO)
            | flag(self.ac, BIT_AC)
            | flag(self.recirc, BIT_RECIRC)
            | flag(self.defrost, BIT_DEFROST)
            | flag(self.upper, BIT_UPPER)
            | flag(self.lower, BIT_LOWER);
        [t0, t1, flags, self.fan as u8]
    }
}

// ---- HVAC_STATUS (0x401), sent ---------------------------------------------
//
// DLC 8:
//   byte 0-1  cabin temperature, i16, 0.01 °C
//   byte 2-3  set point applied, i16, 0.01 °C
//   byte 4    applied: bit 0 OFF, 1 AUTO, 2 A/C enabled, 3 RECIRC,
//             4 DEFROST, 5 UPPER, 6 LOWER, 7 compressor running
//   byte 5    bits 0-2 fan level (FanLevel), bit 3 aux fan request
//   byte 6    faults (Faults bits)
//   byte 7    reserved, 0

pub const HVAC_STATUS_DLC: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HvacStatus {
    pub cabin_temp: i16,
    pub set_point: i16,
    pub off: bool,
    pub auto: bool,
    pub ac_enabled: bool,
    pub recirc: bool,
    pub defrost: bool,
    pub upper: bool,
    pub lower: bool,
    pub compressor_running: bool,
    pub fan: FanLevel,
    /// Asks the PWR node to run the condenser fan.
    pub aux_fan_request: bool,
    pub faults: Faults,
}

const BIT_AUX_FAN: u8 = 1 << 3;

impl HvacStatus {
    pub fn encode(&self) -> [u8; HVAC_STATUS_DLC] {
        let [c0, c1] = self.cabin_temp.to_le_bytes();
        let [s0, s1] = self.set_point.to_le_bytes();
        let applied = flag(self.off, BIT_OFF)
            | flag(self.auto, BIT_AUTO)
            | flag(self.ac_enabled, BIT_AC)
            | flag(self.recirc, BIT_RECIRC)
            | flag(self.defrost, BIT_DEFROST)
            | flag(self.upper, BIT_UPPER)
            | flag(self.lower, BIT_LOWER)
            | flag(self.compressor_running, BIT_COMPRESSOR);
        let fan = (self.fan as u8) | flag(self.aux_fan_request, BIT_AUX_FAN);
        [c0, c1, s0, s1, applied, fan, self.faults.bits(), 0]
    }
}

/// Fault flags, HVAC_STATUS byte 6.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Faults {
    /// Coolant temperature sensor open or shorted.
    pub coolant_sensor: bool,
    /// PCA9685 servo driver not responding; flaps not moving.
    pub servo_driver: bool,
    /// Compressor wanted but the low-pressure switch is open.
    pub refrigerant_low: bool,
    pub evap_frozen: bool,
    /// Cold-engine lockout is holding the blower off.
    pub cold_lockout: bool,
    /// No valid HVAC_CMD for over 1 s.
    pub cmd_stale: bool,
}

impl Faults {
    pub fn bits(&self) -> u8 {
        flag(self.coolant_sensor, 1 << 0)
            | flag(self.servo_driver, 1 << 1)
            | flag(self.refrigerant_low, 1 << 2)
            | flag(self.evap_frozen, 1 << 3)
            | flag(self.cold_lockout, 1 << 4)
            | flag(self.cmd_stale, 1 << 5)
    }

    /// Number of active faults, for HEARTBEAT.
    pub fn count(&self) -> u8 {
        self.bits().count_ones() as u8
    }
}

// ---- HEARTBEAT (0x700 + node id), sent ------------------------------------
//
// DLC 8:
//   byte 0    node id
//   byte 1-3  uptime, seconds, u24 (saturates at about 194 days)
//   byte 4    power state (PowerState)
//   byte 5    last reset reason (ResetReason)
//   byte 6    firmware version, major in the high nibble, minor in the low
//   byte 7    active fault count

pub const HEARTBEAT_DLC: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Heartbeat {
    pub node_id: u8,
    pub uptime_s: u32,
    pub power_state: PowerState,
    pub reset_reason: ResetReason,
    pub fw_major: u8,
    pub fw_minor: u8,
    pub fault_count: u8,
}

impl Heartbeat {
    pub fn encode(&self) -> [u8; HEARTBEAT_DLC] {
        let [u0, u1, u2, _] = self.uptime_s.min(0x00FF_FFFF).to_le_bytes();
        let version = (self.fw_major.min(15) << 4) | self.fw_minor.min(15);
        [
            self.node_id,
            u0,
            u1,
            u2,
            self.power_state as u8,
            self.reset_reason as u8,
            version,
            self.fault_count,
        ]
    }
}

/// Saturating conversion for putting an i32 temperature on the bus.
pub fn to_i16(x: i32) -> i16 {
    x.clamp(i16::MIN as i32, i16::MAX as i32) as i16
}

fn flag(on: bool, bit: u8) -> u8 {
    if on { bit } else { 0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cmd() -> HvacCmd {
        HvacCmd {
            set_temp: 2150,
            off: false,
            auto: false,
            ac: false,
            recirc: false,
            defrost: false,
            upper: false,
            lower: false,
            fan: FanSetting::Auto,
        }
    }

    #[test]
    fn cmd_decode_fields() {
        // 21.50 °C = 2150 = 0x0866; AUTO + A/C + LOWER; FAN MED.
        let data = [0x66, 0x08, 0b0100_0110, 2];
        let c = HvacCmd::decode(HVAC_CMD_ID, &data).unwrap();
        assert_eq!(c.set_temp, 2150);
        assert!(!c.off && c.auto && c.ac && !c.recirc && !c.defrost && !c.upper && c.lower);
        assert_eq!(c.fan, FanSetting::Med);
    }

    #[test]
    fn cmd_decode_each_flag_bit() {
        let names = ["off", "auto", "ac", "recirc", "defrost", "upper", "lower"];
        for (bit, name) in names.iter().enumerate() {
            let c = HvacCmd::decode(HVAC_CMD_ID, &[0, 0, 1 << bit, 0]).unwrap();
            let got = [c.off, c.auto, c.ac, c.recirc, c.defrost, c.upper, c.lower];
            for (i, on) in got.iter().enumerate() {
                assert_eq!(*on, i == bit, "bit {bit} ({name}) set field {i}");
            }
        }
    }

    #[test]
    fn cmd_decode_negative_temperature() {
        let [t0, t1] = (-150i16).to_le_bytes();
        let c = HvacCmd::decode(HVAC_CMD_ID, &[t0, t1, 0, 1]).unwrap();
        assert_eq!(c.set_temp, -150);
    }

    #[test]
    fn cmd_decode_all_fan_positions() {
        for (code, fan) in [(0, FanSetting::Auto), (1, FanSetting::Low), (2, FanSetting::Med), (3, FanSetting::High)] {
            assert_eq!(HvacCmd::decode(HVAC_CMD_ID, &[0, 0, 0, code]).unwrap().fan, fan);
        }
    }

    #[test]
    fn cmd_decode_rejects_invalid_frames() {
        assert_eq!(HvacCmd::decode(0x401, &[0, 0, 0, 0]), Err(DecodeError::WrongId));
        assert_eq!(HvacCmd::decode(HVAC_CMD_ID, &[0, 0, 0]), Err(DecodeError::TooShort));
        assert_eq!(HvacCmd::decode(HVAC_CMD_ID, &[0, 0, 0, 4]), Err(DecodeError::BadFan(4)));
    }

    #[test]
    fn cmd_decode_accepts_padding_to_8() {
        let c = HvacCmd::decode(HVAC_CMD_ID, &[0x66, 0x08, 0, 1, 0, 0, 0, 0]).unwrap();
        assert_eq!(c.set_temp, 2150);
        assert_eq!(c.fan, FanSetting::Low);
    }

    #[test]
    fn cmd_encode_round_trips() {
        let c = HvacCmd { off: true, recirc: true, upper: true, fan: FanSetting::High, ..cmd() };
        assert_eq!(HvacCmd::decode(HVAC_CMD_ID, &c.encode()), Ok(c));
    }

    fn status() -> HvacStatus {
        HvacStatus {
            cabin_temp: 0,
            set_point: 0,
            off: false,
            auto: false,
            ac_enabled: false,
            recirc: false,
            defrost: false,
            upper: false,
            lower: false,
            compressor_running: false,
            fan: FanLevel::Off,
            aux_fan_request: false,
            faults: Faults::default(),
        }
    }

    #[test]
    fn status_encodes_temperatures_fixed_point() {
        // 23.45 °C = 2345 = 0x0929; -5.00 °C = -500 = 0xFE0C.
        let s = HvacStatus { cabin_temp: 2345, set_point: -500, ..status() };
        let b = s.encode();
        assert_eq!(&b[0..4], &[0x29, 0x09, 0x0C, 0xFE]);
        assert_eq!(b.len(), 8);
        assert_eq!(b[7], 0);
    }

    #[test]
    fn status_encodes_each_applied_bit() {
        let set = |f: fn(&mut HvacStatus)| {
            let mut s = status();
            f(&mut s);
            s.encode()[4]
        };
        assert_eq!(set(|s| s.off = true), 1 << 0);
        assert_eq!(set(|s| s.auto = true), 1 << 1);
        assert_eq!(set(|s| s.ac_enabled = true), 1 << 2);
        assert_eq!(set(|s| s.recirc = true), 1 << 3);
        assert_eq!(set(|s| s.defrost = true), 1 << 4);
        assert_eq!(set(|s| s.upper = true), 1 << 5);
        assert_eq!(set(|s| s.lower = true), 1 << 6);
        assert_eq!(set(|s| s.compressor_running = true), 1 << 7);
    }

    #[test]
    fn status_encodes_fan_and_aux_fan() {
        for (level, code) in [
            (FanLevel::Off, 0),
            (FanLevel::Auto, 1),
            (FanLevel::Low, 2),
            (FanLevel::Med, 3),
            (FanLevel::High, 4),
        ] {
            assert_eq!(HvacStatus { fan: level, ..status() }.encode()[5], code);
        }
        let s = HvacStatus { fan: FanLevel::High, aux_fan_request: true, ..status() };
        assert_eq!(s.encode()[5], 4 | 1 << 3);
    }

    #[test]
    fn status_encodes_each_fault_bit() {
        let set = |f: fn(&mut Faults)| {
            let mut faults = Faults::default();
            f(&mut faults);
            HvacStatus { faults, ..status() }.encode()[6]
        };
        assert_eq!(set(|f| f.coolant_sensor = true), 1 << 0);
        assert_eq!(set(|f| f.servo_driver = true), 1 << 1);
        assert_eq!(set(|f| f.refrigerant_low = true), 1 << 2);
        assert_eq!(set(|f| f.evap_frozen = true), 1 << 3);
        assert_eq!(set(|f| f.cold_lockout = true), 1 << 4);
        assert_eq!(set(|f| f.cmd_stale = true), 1 << 5);
    }

    #[test]
    fn to_i16_saturates() {
        assert_eq!(to_i16(40_000), i16::MAX);
        assert_eq!(to_i16(-40_000), i16::MIN);
        assert_eq!(to_i16(2100), 2100);
    }

    #[test]
    fn heartbeat_encodes_fields() {
        let hb = Heartbeat {
            node_id: HVAC_NODE_ID,
            uptime_s: 0x01_2345,
            power_state: PowerState::Running,
            reset_reason: ResetReason::Panic,
            fw_major: 1,
            fw_minor: 2,
            fault_count: 3,
        };
        assert_eq!(hb.encode(), [0x07, 0x45, 0x23, 0x01, 1, 2, 0x12, 3]);
    }

    #[test]
    fn heartbeat_saturates_uptime_and_version() {
        let hb = Heartbeat {
            node_id: HVAC_NODE_ID,
            uptime_s: u32::MAX,
            power_state: PowerState::Standby,
            reset_reason: ResetReason::Other,
            fw_major: 20,
            fw_minor: 99,
            fault_count: 0,
        };
        let b = hb.encode();
        assert_eq!(&b[1..4], &[0xFF, 0xFF, 0xFF]);
        assert_eq!(b[4], 2);
        assert_eq!(b[5], 4);
        assert_eq!(b[6], 0xFF);
    }

    #[test]
    fn heartbeat_id_is_base_plus_node() {
        assert_eq!(HVAC_HEARTBEAT_ID, 0x707);
    }

    #[test]
    fn fault_count_counts_bits() {
        let f = Faults { coolant_sensor: true, cmd_stale: true, evap_frozen: true, ..Faults::default() };
        assert_eq!(f.count(), 3);
    }
}
