use crate::TICK_MS;
use crate::can_msgs::{FanLevel, FanSetting, Faults, HvacStatus, PowerState, to_i16};
use crate::settings::Settings;
use crate::tunables::{
    AUTO_BLEND_BAND, FAN_HIGH_DUTY, FAN_LOW_DUTY, FAN_MED_DUTY, MAX_COOL_AT_OR_BELOW,
    MAX_HEAT_AT_OR_ABOVE,
};

/// What the module is doing with temperature and blower, chosen from the
/// settings in precedence order: OFF, DEFROST, then the set point's range
/// ends, then normal (Auto) temperature control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HVACMode {
    Off,
    Auto,
    MaxCool,
    MaxHeat,
    Defrost,
}

impl HVACMode {
    fn from_settings(s: &Settings) -> Self {
        if s.off {
            Self::Off
        } else if s.defrost {
            Self::Defrost
        } else if s.set_point <= MAX_COOL_AT_OR_BELOW {
            Self::MaxCool
        } else if s.set_point >= MAX_HEAT_AT_OR_ABOVE {
            Self::MaxHeat
        } else {
            Self::Auto
        }
    }
}

/// All temperatures are in hundredths of °C, as on the bus.
///
/// Temperature control is "reheat" style: the A/C evaporator chills all the
/// air, then the mono valve meters hot coolant through the heater core to warm
/// it back up to the set point. There is no blend door.
pub struct HVACState {
    /// What the driver asked for, latched from HVAC_CMD (see `link`).
    pub settings: Settings,
    pub mode: HVACMode,

    // ---- Inputs, written by the firmware each tick ----
    pub cabin_temp: i32,
    /// Evaporator outlet air.
    pub output_temp: i32,
    /// Engine coolant temperature. None = sensor fault (open/short).
    pub coolant_temp: Option<i32>,
    /// Low-pressure switch closed: refrigerant pressure OK.
    pub pressure_switch: bool,
    /// PCA9685 servo driver not responding.
    pub servo_driver_fault: bool,

    // ---- Outputs ----
    pub blower_duty: u8,
    /// Fan level actually applied, for HVAC_STATUS.
    pub fan_level: FanLevel,
    /// How far the heater valve is open, 0 (no coolant) to 100 (full heat).
    pub heater_valve_pct: u8,
    /// The mode wants the compressor and A/C (or DEFROST) allows it. Whether
    /// it actually runs is up to the interlocks: see `compressor_on`.
    pub compressor_wanted: bool,
    pub compressor_on: bool,
    /// Evaporator too cold; compressor held off until it warms back up.
    pub evap_frozen: bool,
    /// Control ticks since `compressor_on` last changed (saturating).
    compressor_ticks: u32,
    /// True while the engine is too cold for the heater to help.
    pub cold_lockout: bool,
    /// The cold lockout is actually holding the blower off this tick.
    pub cold_lockout_active: bool,
    pub aux_pump_on: bool,
    pub vents: VentConfig,
}

impl HVACState {
    pub fn new() -> HVACState {
        Self {
            settings: Settings::boot_default(),
            mode: HVACMode::Auto,
            cabin_temp: 2100,
            output_temp: 2100,
            coolant_temp: None,
            pressure_switch: false,
            servo_driver_fault: false,
            blower_duty: 0,
            fan_level: FanLevel::Off,
            heater_valve_pct: 0,
            compressor_wanted: false,
            compressor_on: false,
            evap_frozen: false,
            compressor_ticks: 0,
            cold_lockout: false,
            cold_lockout_active: false,
            aux_pump_on: false,
            vents: VentConfig::off(),
        }
    }

    /// Call once per control tick (`TICK_MS`), after the inputs and settings
    /// for this tick are in place.
    pub fn update(&mut self) {
        let s = self.settings;
        self.mode = HVACMode::from_settings(&s);

        // Temperature, blower and air direction for the mode. Each mode says
        // whether it *wants* the compressor; A/C and the interlocks decide
        // below whether it runs.
        let (upper, lower);
        let mode_wants_compressor = match self.mode {
            HVACMode::Off => {
                self.blower_duty = 0;
                self.fan_level = FanLevel::Off;
                // Fully open = valve de-energized, so it draws no current.
                self.heater_valve_pct = 100;
                (upper, lower) = (0, 0);
                false
            }

            HVACMode::Defrost => {
                // Full heat plus compressor: the A/C dries the air, the heater
                // warms the glass.
                self.blower_duty = FAN_HIGH_DUTY;
                self.fan_level = FanLevel::High;
                self.heater_valve_pct = 100;
                (upper, lower) = (0, 0);
                true
            }

            HVACMode::MaxCool => {
                self.blower_duty = FAN_HIGH_DUTY;
                self.fan_level = FanLevel::High;
                self.heater_valve_pct = 0;
                (upper, lower) = (100, 0);
                true
            }

            HVACMode::MaxHeat => {
                self.blower_duty = FAN_HIGH_DUTY;
                self.fan_level = FanLevel::High;
                self.heater_valve_pct = 100;
                (upper, lower) = (0, 100);
                false
            }

            HVACMode::Auto => {
                (self.blower_duty, self.fan_level) = match s.fan {
                    FanSetting::Auto => (self.calculate_auto_blower(), FanLevel::Auto),
                    FanSetting::Low => (FAN_LOW_DUTY, FanLevel::Low),
                    FanSetting::Med => (FAN_MED_DUTY, FanLevel::Med),
                    FanSetting::High => (FAN_HIGH_DUTY, FanLevel::High),
                };
                self.heater_valve_pct = self.calculate_auto_valve();
                (upper, lower) = self.air_direction();
                true
            }
        };

        self.vents = match self.mode {
            HVACMode::Off => VentConfig::off(),
            HVACMode::Defrost => VentConfig {
                center: 0,
                defrost: 100,
                foot: 0,
                // Fresh air while defrosting, so the glass doesn't fog.
                recirc: 0,
                main_airflow: 100,
            },
            _ => VentConfig {
                center: upper,
                defrost: 0,
                foot: lower,
                recirc: if s.recirc { 100 } else { 0 },
                main_airflow: 100,
            },
        };

        // A/C off means the compressor never runs, except for DEFROST.
        self.compressor_wanted = mode_wants_compressor && self.ac_enabled();

        // Cold-engine lockout: when heat is wanted but the coolant is still
        // cold, keep the blower off so it doesn't blow cold air at people.
        self.cold_lockout = self.calculate_cold_lockout();
        self.cold_lockout_active = self.cold_lockout && self.wants_heat();
        if self.cold_lockout_active {
            self.blower_duty = 0;
            self.fan_level = FanLevel::Off;
        }

        // Must come after everything that can change blower_duty.
        self.update_compressor(self.compressor_wanted);

        // The aux pump pushes coolant through the heater core whenever the
        // valve is allowed to pass any.
        self.aux_pump_on = self.mode != HVACMode::Off && self.heater_valve_pct > 0;
    }

    /// The compressor is allowed to run (subject to interlocks): A/C is on,
    /// or DEFROST overrides it.
    pub fn ac_enabled(&self) -> bool {
        match self.mode {
            HVACMode::Off => false,
            HVACMode::Defrost => true,
            _ => self.settings.ac,
        }
    }

    /// (upper %, lower %) outside DEFROST and the range ends.
    fn air_direction(&self) -> (u8, u8) {
        let s = &self.settings;
        if s.auto {
            // Upper when cooling, lower when heating, blended near the set
            // point. AUTO ignores UPPER and LOWER.
            let error = s.set_point - self.cabin_temp; // > 0: cabin is cold
            let lower = (50 + 50 * error / AUTO_BLEND_BAND).clamp(0, 100) as u8;
            (100 - lower, lower)
        } else {
            match (s.upper, s.lower) {
                (true, true) => (50, 50),
                (false, true) => (0, 100),
                // UPPER only, or neither.
                _ => (100, 0),
            }
        }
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
        const FREEZE_BELOW: i32 = 200;
        const THAWED_AT: i32 = 500;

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
            HVACMode::Auto => self.cabin_temp < self.settings.set_point,
            _ => false,
        }
    }

    fn calculate_cold_lockout(&self) -> bool {
        // Hysteresis so the blower doesn't flicker on and off around the
        // threshold.
        const LOCK_BELOW: i32 = 3500;
        const RELEASE_AT: i32 = 4000;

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
        const GAIN_PER_DEG: u32 = 15; // TODO: tune this for blower motor

        let error = (self.settings.set_point - self.cabin_temp).unsigned_abs();
        let duty = (error * GAIN_PER_DEG / 100).min(255) as u8;
        duty.clamp(MIN_BLOWER_DUTY, 255)
    }

    fn calculate_auto_valve(&self) -> u8 {
        // Proportional control: half open at the set point, opening further
        // when the cabin is cold and closing when it's hot.
        // TODO: tune, and probably add an integral term. A pure P loop will
        // settle a little off the set point.
        const CENTER_PCT: i32 = 50;
        const GAIN_PCT_PER_DEG: i32 = 10;

        let error = self.settings.set_point - self.cabin_temp;
        (CENTER_PCT + error * GAIN_PCT_PER_DEG / 100).clamp(0, 100) as u8
    }

    // ---- Reporting ----

    pub fn faults(&self, cmd_stale: bool) -> Faults {
        Faults {
            coolant_sensor: self.coolant_temp.is_none(),
            servo_driver: self.servo_driver_fault,
            refrigerant_low: self.compressor_wanted && !self.pressure_switch,
            evap_frozen: self.evap_frozen,
            cold_lockout: self.cold_lockout_active,
            cmd_stale,
        }
    }

    /// HVAC_STATUS: what was actually applied, after every interlock.
    pub fn status(&self, cmd_stale: bool) -> HvacStatus {
        let on = self.mode != HVACMode::Off;
        HvacStatus {
            cabin_temp: to_i16(self.cabin_temp),
            set_point: to_i16(self.settings.set_point),
            off: !on,
            // AUTO's air-direction choice is in effect unless OFF or DEFROST
            // override it (at the range ends it picks what AUTO would).
            auto: self.settings.auto
                && matches!(self.mode, HVACMode::Auto | HVACMode::MaxCool | HVACMode::MaxHeat),
            ac_enabled: self.ac_enabled(),
            recirc: self.vents.recirc > 50,
            defrost: self.mode == HVACMode::Defrost,
            upper: on && self.vents.center >= 50,
            lower: on && self.vents.foot >= 50,
            compressor_running: self.compressor_on,
            fan: self.fan_level,
            // The PWR node runs the condenser fan whenever the compressor
            // does.
            aux_fan_request: self.compressor_on,
            faults: self.faults(cmd_stale),
        }
    }

    pub fn power_state(&self) -> PowerState {
        if self.mode == HVACMode::Off { PowerState::Standby } else { PowerState::Running }
    }
}

impl Default for HVACState {
    fn default() -> Self {
        Self::new()
    }
}

/// Flap positions, each 0-100%.
/// For the air outlets, 0 = closed and 100 = fully open.
/// For `recirc`, 0 = fresh air and 100 = full recirculation.
/// `center` is the upper (dash) outlets, `foot` the lower.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct VentConfig {
    pub center: u8,
    pub defrost: u8,
    pub foot: u8,
    pub recirc: u8,
    pub main_airflow: u8,
}

impl VentConfig {
    pub const fn off() -> Self {
        Self {
            center: 0,
            defrost: 0,
            foot: 0,
            recirc: 0,
            main_airflow: 0,
        }
    }
}

#[cfg(test)]
mod tests;
