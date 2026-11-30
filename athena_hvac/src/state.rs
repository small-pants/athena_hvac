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
    /// How far the heater valve is open, 0 (no coolant) to 100 (full heat).
    pub heater_valve_pct: u8,
    pub compressor_on: bool,
    pub pressure_switch: bool,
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
            heater_valve_pct: 0,
            compressor_on: false,
            pressure_switch: false,
            coolant_temp: None,
            cold_lockout: false,
            aux_pump_on: false,
            vents: VentConfig::default(),
        }
    }

    pub fn update(&mut self) {
        match self.mode {
            HVACMode::Off => {
                self.blower_duty = 0;
                // Fully open = valve de-energized, so it draws no current.
                self.heater_valve_pct = 100;
                self.compressor_on = false;
                self.vents = VentConfig::off();
            }

            HVACMode::FanOnly => {
                // TODO: set fan directly to dial setting
                self.heater_valve_pct = 0;
                self.compressor_on = false;
                self.vents = VentConfig::from_mode(&self.mode);
            }

            HVACMode::Auto => {
                self.blower_duty = self.calculate_auto_blower();
                self.heater_valve_pct = self.calculate_auto_valve();
                self.compressor_on = self.should_run_compressor();
                self.vents = VentConfig::from_mode(&self.mode);
            }

            HVACMode::MaxCool => {
                self.blower_duty = 255;
                self.heater_valve_pct = 0;
                self.compressor_on = self.should_run_compressor();
                self.vents = VentConfig::from_mode(&self.mode);
            }

            HVACMode::MaxHeat => {
                self.blower_duty = 255;
                self.heater_valve_pct = 100;
                self.compressor_on = false;
                self.vents = VentConfig::from_mode(&self.mode);
            }

            HVACMode::Defrost => {
                self.blower_duty = 255;
                // Full heat plus compressor: the A/C dries the air, the heater
                // warms the glass.
                self.heater_valve_pct = 100;
                self.compressor_on = self.should_run_compressor();
                self.vents = VentConfig::from_mode(&self.mode);
            }
        }

        // Cold-engine lockout: when heat is wanted but the coolant is still
        // cold, keep the blower off so it doesn't blow cold air at people.
        self.cold_lockout = self.calculate_cold_lockout();
        if self.cold_lockout && self.wants_heat() {
            self.blower_duty = 0;
        }

        // The aux pump pushes coolant through the heater core whenever the
        // valve is allowed to pass any.
        self.aux_pump_on =
            !matches!(self.mode, HVACMode::Off) && self.heater_valve_pct > 0;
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

    fn should_run_compressor(&self) -> bool {
        // Protect compressor from running if evap is too cold (ice up)
        const EVAP_FREEZE_THRESHOLD: f32 = 2.0;

        // Protect from low pressure switch
        if !self.pressure_switch {
            return false;
        }

        // Prevent evaporator icing
        if (self.output_temp as f32) < EVAP_FREEZE_THRESHOLD {
            return false;
        }

        true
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
