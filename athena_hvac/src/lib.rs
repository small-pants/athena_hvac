#![no_std]

/// Control loop period. Timers in the control logic count in these ticks.
pub const TICK_MS: u32 = 100;

pub mod blower;
pub mod compressor;
pub mod dials;
pub mod display;
pub mod filter;
pub mod flaps;
pub mod heater_valve;
pub mod inputs;
pub mod sensors;
pub mod state;
