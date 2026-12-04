use esp_hal::gpio::{Input, InputConfig, InputPin, Level, Output, OutputConfig, OutputPin, Pull};

use athena_hvac_logic::state::HVACState;

/// A/C compressor clutch relay and its pressure-switch interlock.
pub struct Compressor<'d> {
    pressure_switch: Input<'d>,
    relay: Output<'d>,
}

impl<'d> Compressor<'d> {
    pub fn new(pressure_switch: impl InputPin + 'd, relay: impl OutputPin + 'd) -> Self {
        Self {
            // Assumes the switch closes to GND when pressure is OK.
            pressure_switch: Input::new(
                pressure_switch,
                InputConfig::default().with_pull(Pull::Up),
            ),
            relay: Output::new(relay, Level::Low, OutputConfig::default()),
        }
    }

    pub fn read(&mut self, state: &mut HVACState) {
        state.pressure_switch = self.pressure_switch.is_low();
    }

    pub fn apply(&mut self, state: &HVACState) {
        if state.compressor_on {
            self.relay.set_high();
        } else {
            self.relay.set_low();
        }
    }
}
