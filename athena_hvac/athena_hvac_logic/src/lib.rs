//! Hardware-free logic for the Athena HVAC module.
//!
//! Everything here builds for the host as well as the ESP32-C6, so it can be
//! unit tested on a PC:
//!
//! ```text
//! cargo test -p athena_hvac_logic --target x86_64-unknown-linux-gnu
//! ```
//!
//! The firmware crate owns the drivers and calls into this crate once per
//! control tick.

#![cfg_attr(not(test), no_std)]

/// Control loop period. Timers in the control logic count in these ticks.
pub const TICK_MS: u32 = 100;

pub mod can_msgs;
pub mod convert;
pub mod filter;
pub mod link;
pub mod reset;
pub mod settings;
pub mod state;
pub mod tunables;
