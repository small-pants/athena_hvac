use esp_hal::gpio::{Level, Output, OutputConfig, OutputPin};

use athena_hvac_logic::state::HVACState;

/// Heater-core coolant "mono valve" (W123 Mercedes, 1985 300TD).
///
/// Normally open, like Mercedes monovalves generally: de-energized = coolant
/// flows = full heat, which is the fail-safe (defrost still works if the
/// controller dies). Energizing the solenoid closes it.
///
/// A solenoid valve is either open or shut, so partial flow comes from time
/// proportioning: in each period it's held open for `heater_valve_pct` percent
/// of the time.
///
/// Also owns the aftermarket auxiliary coolant pump relay, which runs while
/// heat is wanted. The pump is just on/off, so its response time doesn't
/// matter here; `PERIOD_TICKS` is about the valve.
pub struct HeaterValve<'d> {
    pin: Output<'d>,
    pump: Output<'d>,
    tick: u32,
}

/// Valve cycle length in control-loop ticks (`TICK_MS` in athena_hvac_logic).
/// Too short wears the valve; too long makes the vent temperature swing.
pub const PERIOD_TICKS: u32 = 20;

/// Pin level that energizes the solenoid (closes the valve).
const CLOSED: Level = Level::High;

impl<'d> HeaterValve<'d> {
    pub fn new(pin: impl OutputPin + 'd, pump: impl OutputPin + 'd) -> Self {
        Self {
            // Start de-energized (open), same as when the board is unpowered.
            pin: Output::new(pin, !CLOSED, OutputConfig::default()),
            pump: Output::new(pump, Level::Low, OutputConfig::default()),
            tick: 0,
        }
    }

    /// Call once per control-loop tick.
    pub fn apply(&mut self, state: &HVACState) {
        let open_ticks = state.heater_valve_pct.min(100) as u32 * PERIOD_TICKS / 100;
        let open = self.tick < open_ticks;
        self.pin.set_level(if open { !CLOSED } else { CLOSED });
        self.tick = (self.tick + 1) % PERIOD_TICKS;

        if state.aux_pump_on {
            self.pump.set_high();
        } else {
            self.pump.set_low();
        }
    }
}
