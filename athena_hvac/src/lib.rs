#![no_std]

//! Firmware for the Athena HVAC module: drivers and the CAN link. The control
//! logic lives in `athena_hvac_logic`, which builds and tests on the host.

pub use athena_hvac_logic as logic;
pub use athena_hvac_logic::TICK_MS;

pub mod blower;
pub mod can_bus;
pub mod compressor;
pub mod flaps;
pub mod heater_valve;
pub mod reset_info;
pub mod sensors;
