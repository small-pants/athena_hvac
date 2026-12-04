use crate::TICK_MS;

pub enum HVACMode {
    Off,
    FanOnly,
    Auto,
    MaxCool,
    MaxHeat,
    Defrost,
}

/// All temperatures are in °C.
///
/// Temperature control is "reheat" style: the A/C evaporator chills all the
/// air, then the mono valve meters hot coolant through the heater core to warm
/// it back up to the set point. There is no blend door.
pub struct HVACState {
    pub mode: HVACMode,
    pub set_point: i32,
    pub cabin_temp: i32,
    pub output_temp: i32,
    pub blower_duty: u8,
    /// Blower dial position, 0-255. Used directly in Fan Only mode.
    pub blower_dial: u8,
    /// How far the heater valve is open, 0 (no coolant) to 100 (full heat).
    pub heater_valve_pct: u8,
    pub compressor_on: bool,
    pub pressure_switch: bool,
    /// Evaporator too cold; compressor held off until it warms back up.
    pub evap_frozen: bool,
    /// Control ticks since `compressor_on` last changed (saturating).
    compressor_ticks: u32,
    /// Engine coolant temperature. None = sensor fault (open/short).
    pub coolant_temp: Option<i32>,
    /// True while the engine is too cold for the heater to help.
    pub cold_lockout: bool,
    pub aux_pump_on: bool,
    pub vents: VentConfig,
}

impl HVACState {
    pub fn new() -> HVACState{
        return Self {
            mode: HVACMode::Auto,
            set_point: 20,
            cabin_temp: 20,
            output_temp: 20,
            blower_duty: 0,
            blower_dial: 0,
            heater_valve_pct: 0,
            compressor_on: false,
            pressure_switch: false,
            evap_frozen: false,
            compressor_ticks: 0,
            coolant_temp: None,
            cold_lockout: false,
            aux_pump_on: false,
            vents: VentConfig::default(),
        }
    }

    /// Call once per control tick (`TICK_MS`).
    pub fn update(&mut self) {
        // Each mode says whether it *wants* the compressor; whether it may
        // actually run is decided below by `update_compressor`.
        let wants_compressor = match self.mode {
            HVACMode::Off => {
                self.blower_duty = 0;
                // Fully open = valve de-energized, so it draws no current.
                self.heater_valve_pct = 100;
                self.vents = VentConfig::off();
                false
            }

            HVACMode::FanOnly => {
                self.blower_duty = self.blower_dial;
                self.heater_valve_pct = 0;
                self.vents = VentConfig::from_mode(&self.mode);
                false
            }

            HVACMode::Auto => {
                self.blower_duty = self.calculate_auto_blower();
                self.heater_valve_pct = self.calculate_auto_valve();
                self.vents = VentConfig::from_mode(&self.mode);
                true
            }

            HVACMode::MaxCool => {
                self.blower_duty = 255;
                self.heater_valve_pct = 0;
                self.vents = VentConfig::from_mode(&self.mode);
                true
            }

            HVACMode::MaxHeat => {
                self.blower_duty = 255;
                self.heater_valve_pct = 100;
                self.vents = VentConfig::from_mode(&self.mode);
                false
            }

            HVACMode::Defrost => {
                self.blower_duty = 255;
                // Full heat plus compressor: the A/C dries the air, the heater
                // warms the glass.
                self.heater_valve_pct = 100;
                self.vents = VentConfig::from_mode(&self.mode);
                true
            }
        };

        // Cold-engine lockout: when heat is wanted but the coolant is still
        // cold, keep the blower off so it doesn't blow cold air at people.
        self.cold_lockout = self.calculate_cold_lockout();
        if self.cold_lockout && self.wants_heat() {
            self.blower_duty = 0;
        }

        // Must come after everything that can change blower_duty.
        self.update_compressor(wants_compressor);

        // The aux pump pushes coolant through the heater core whenever the
        // valve is allowed to pass any.
        self.aux_pump_on =
            !matches!(self.mode, HVACMode::Off) && self.heater_valve_pct > 0;
    }

    /// Decide whether the compressor runs this tick.
    ///
    /// Safety trips (no refrigerant pressure, evaporator icing, blower off)
    /// stop it immediately. Everything else respects a minimum run time and a
    /// minimum rest time so the clutch can't cycle rapidly.
    fn update_compressor(&mut self, wanted: bool) {
        // TODO: tune on the car. Factory clutch cycling is typically tens of
        // seconds per cycle, so these only stop pathological chatter.
        const MIN_ON_TICKS: u32 = 10_000 / TICK_MS;
        const MIN_OFF_TICKS: u32 = 10_000 / TICK_MS;

        self.update_evap_freeze();

        // Never run without airflow: with the blower off the evaporator ices
        // over.
        let safe = self.pressure_switch && !self.evap_frozen && self.blower_duty > 0;

        let was_on = self.compressor_on;
        let now_on = if was_on {
            // Turning off: immediately if unsafe, otherwise only after the
            // minimum run time.
            safe && (wanted || self.compressor_ticks < MIN_ON_TICKS)
        } else {
            // Turning on: only after the minimum rest time. This also covers
            // a fluttering pressure switch, since each drop-out restarts the
            // rest period.
            wanted && safe && self.compressor_ticks >= MIN_OFF_TICKS
        };

        // The rest period counts from when it became safe again, not from
        // when the compressor stopped.
        if now_on != was_on || !safe {
            self.compressor_ticks = 0;
        } else {
            self.compressor_ticks = self.compressor_ticks.saturating_add(1);
        }
        self.compressor_on = now_on;
    }

    fn update_evap_freeze(&mut self) {
        // Off below 2°C, back on only once it's warmed to 5°C. The gap stops
        // the compressor toggling on sensor noise around one threshold.
        const FREEZE_BELOW: i32 = 2;
        const THAWED_AT: i32 = 5;

        self.evap_frozen = if self.evap_frozen {
            self.output_temp < THAWED_AT
        } else {
            self.output_temp < FREEZE_BELOW
        };
    }

    /// Modes where the blower is only useful once the heater is warm.
    /// Defrost is excluded on purpose: clearing the glass comes first, and the
    /// A/C still dries the air with a cold engine.
    fn wants_heat(&self) -> bool {
        match self.mode {
            HVACMode::MaxHeat => true,
            HVACMode::Auto => self.cabin_temp < self.set_point,
            _ => false,
        }
    }

    fn calculate_cold_lockout(&self) -> bool {
        // Hysteresis so the blower doesn't flicker on and off around the
        // threshold.
        const LOCK_BELOW: i32 = 35;
        const RELEASE_AT: i32 = 40;

        match self.coolant_temp {
            // Sensor fault: fail open, i.e. never lock out. A broken wire
            // shouldn't leave you without a blower.
            None => false,
            Some(t) if self.cold_lockout => t < RELEASE_AT,
            Some(t) => t < LOCK_BELOW,
        }
    }

    fn calculate_auto_blower(&self) -> u8 {
        // Scale blower with how far off the cabin is, in either direction
        // (heating or cooling). Never fully stop in auto mode.
        const MIN_BLOWER_DUTY: u8 = 40;
        const GAIN: f32 = 15.0; // TODO: tune this for blower motor

        let error = (self.set_point - self.cabin_temp).unsigned_abs();
        let duty: u8 = (error as f32 * GAIN) as u8; // float->int cast saturates
        duty.clamp(MIN_BLOWER_DUTY, 255)
    }

    fn calculate_auto_valve(&self) -> u8 {
        // Proportional control: half open at the set point, opening further
        // when the cabin is cold and closing when it's hot.
        // TODO: tune, and probably add an integral term. A pure P loop will
        // settle a little off the set point.
        const CENTER_PCT: i32 = 50;
        const GAIN_PCT_PER_DEG: i32 = 10;

        let error = self.set_point - self.cabin_temp;
        (CENTER_PCT + error * GAIN_PCT_PER_DEG).clamp(0, 100) as u8
    }
}

/// Flap positions, each 0-100%.
/// For the air outlets, 0 = closed and 100 = fully open.
/// For `recirc`, 0 = fresh air and 100 = full recirculation.
#[derive(Default)]
pub struct VentConfig {
    pub center: u8,
    pub defrost: u8,
    pub foot: u8,
    pub recirc: u8,
    pub main_airflow: u8,
}

impl VentConfig {
    pub fn off() -> Self {
        Self {
            center: 0,
            defrost: 0,
            foot: 0,
            recirc: 0,
            main_airflow: 0,
        }
    }

    // TODO: these copy the old open/closed vacuum-pod behavior. Now that the
    // flaps are proportional, modes can split air (e.g. mostly foot with a
    // little defrost when heating).
    pub fn from_mode(mode: &HVACMode) -> Self {
        match mode {
            HVACMode::Off => Self::off(),
            HVACMode::FanOnly | HVACMode::Auto | HVACMode::MaxCool => Self {
                center: 100,
                defrost: 0,
                foot: 0,
                recirc: 0,
                main_airflow: 100,
            },
            HVACMode::MaxHeat => Self {
                center: 0,
                defrost: 0,
                foot: 100,
                recirc: 0,
                main_airflow: 100,
            },
            HVACMode::Defrost => Self {
                center: 0,
                defrost: 100,
                foot: 0,
                recirc: 0,
                main_airflow: 100,
            },
        }
    }
}
