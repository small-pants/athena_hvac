//! Values expected to change during commissioning on the car.
//!
//! Temperatures are in hundredths of °C, like everything on the bus.

use crate::TICK_MS;

// ---- Fan -------------------------------------------------------------------

/// Blower duty (0-255) for each fixed FAN selector position.
pub const FAN_LOW_DUTY: u8 = 85;
pub const FAN_MED_DUTY: u8 = 170;
pub const FAN_HIGH_DUTY: u8 = 255;

// ---- Set point -------------------------------------------------------------

/// Set point applied at boot, before any HVAC_CMD arrives.
pub const BOOT_SET_POINT: i32 = 2100;

/// Commanded set points are clamped to this range.
pub const SET_POINT_MIN: i32 = 1550;
pub const SET_POINT_MAX: i32 = 2950;

/// At or below this set point the module runs MaxCool. Sits halfway between
/// 60 °F (15.56 °C) and 61 °F (16.11 °C), so it doesn't depend on how OVHD
/// rounds its °F-to-°C conversion.
pub const MAX_COOL_AT_OR_BELOW: i32 = 1583;

/// At or above this set point the module runs MaxHeat. Halfway between
/// 84 °F (28.89 °C) and 85 °F (29.44 °C).
pub const MAX_HEAT_AT_OR_ABOVE: i32 = 2917;

// ---- AUTO air direction ----------------------------------------------------

/// With AUTO on, air goes fully upper when the cabin is this much warmer than
/// the set point, fully lower when it's this much colder, and blends linearly
/// in between.
pub const AUTO_BLEND_BAND: i32 = 150;

// ---- Command link ------------------------------------------------------------

/// HVAC_CMD is stale after this long with no valid frame.
pub const CMD_STALE_TICKS: u32 = 1_000 / TICK_MS;

/// Once stale, the last applied settings are held this long before the safe
/// default is applied.
pub const CMD_HOLD_TICKS: u32 = 10 * 60 * 1_000 / TICK_MS;

/// HVAC_STATUS is sent every this many ticks (200 ms).
pub const STATUS_EVERY_TICKS: u32 = 200 / TICK_MS;
