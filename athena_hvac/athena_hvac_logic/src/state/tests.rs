//! HVAC_CMD → applied state: every mapping rule, and the interlocks that
//! override them.

use super::*;
use crate::can_msgs::HvacCmd;

/// Healthy sensors, warm engine, cabin at 21 °C.
fn healthy() -> HVACState {
    let mut s = HVACState::new();
    s.cabin_temp = 2100;
    s.output_temp = 1000;
    s.coolant_temp = Some(8000);
    s.pressure_switch = true;
    s
}

fn cmd() -> HvacCmd {
    HvacCmd {
        set_temp: 2100,
        off: false,
        auto: false,
        ac: false,
        recirc: false,
        defrost: false,
        upper: true,
        lower: false,
        fan: FanSetting::Low,
    }
}

fn command(s: &mut HVACState, c: HvacCmd) {
    s.settings.apply_command(&c);
}

fn run(s: &mut HVACState, ticks: u32) {
    for _ in 0..ticks {
        s.update();
    }
}

/// Past the compressor's 10 s minimum rest time.
const COMPRESSOR_START_TICKS: u32 = 101;

// ---- Boot ------------------------------------------------------------------

#[test]
fn boot_default_state() {
    let mut s = healthy();
    run(&mut s, 1);
    assert_eq!(s.mode, HVACMode::Auto);
    assert_eq!(s.settings.set_point, 2100);
    assert_eq!(s.blower_duty, 85);
    assert_eq!((s.vents.center, s.vents.foot), (50, 50));
    assert_eq!(s.vents.recirc, 0);
    assert!(!s.compressor_wanted);

    let st = s.status(false);
    assert!(!st.off && !st.auto && !st.ac_enabled && !st.recirc && !st.defrost);
    assert!(st.upper && st.lower);
    assert_eq!(st.fan, FanLevel::Low);
    assert_eq!(st.set_point, 2100);
}

// ---- 1. OFF ------------------------------------------------------------------

#[test]
fn off_turns_everything_off() {
    let mut s = healthy();
    command(&mut s, HvacCmd { ac: true, fan: FanSetting::High, ..cmd() });
    run(&mut s, COMPRESSOR_START_TICKS);
    assert!(s.compressor_on);

    command(&mut s, HvacCmd { off: true, ..cmd() });
    run(&mut s, 1);
    assert_eq!(s.mode, HVACMode::Off);
    assert_eq!(s.blower_duty, 0);
    assert!(!s.compressor_on, "OFF stops the compressor at once");
    assert_eq!(s.heater_valve_pct, 100, "valve de-energised");
    assert_eq!(s.vents, VentConfig::off());
    assert!(!s.aux_pump_on);
}

#[test]
fn off_overrides_defrost_and_everything_else() {
    let mut s = healthy();
    command(
        &mut s,
        HvacCmd {
            off: true,
            defrost: true,
            ac: true,
            auto: true,
            recirc: true,
            fan: FanSetting::High,
            set_temp: 1556,
            ..cmd()
        },
    );
    run(&mut s, COMPRESSOR_START_TICKS);
    assert_eq!(s.mode, HVACMode::Off);
    assert_eq!(s.blower_duty, 0);
    assert!(!s.compressor_on);
    assert_eq!(s.vents, VentConfig::off());

    let st = s.status(false);
    assert!(st.off);
    assert!(!st.defrost && !st.auto && !st.ac_enabled && !st.recirc && !st.upper && !st.lower);
    assert_eq!(st.fan, FanLevel::Off);
    assert!(!st.compressor_running);
}

#[test]
fn set_point_survives_off() {
    let mut s = healthy();
    command(&mut s, HvacCmd { set_temp: 2400, ..cmd() });
    command(&mut s, HvacCmd { off: true, set_temp: 1600, ..cmd() });
    run(&mut s, 1);
    assert_eq!(s.status(false).set_point, 2400);
    command(&mut s, HvacCmd { set_temp: 2400, ..cmd() });
    run(&mut s, 1);
    assert_eq!(s.mode, HVACMode::Auto);
    assert_eq!(s.settings.set_point, 2400);
}

// ---- 2. DEFROST --------------------------------------------------------------

#[test]
fn defrost_takes_precedence_over_everything_but_off() {
    let mut s = healthy();
    command(
        &mut s,
        HvacCmd {
            defrost: true,
            set_temp: 1556, // would be MaxCool
            auto: true,
            upper: true,
            lower: true,
            recirc: true,
            fan: FanSetting::Low,
            ..cmd()
        },
    );
    run(&mut s, 1);
    assert_eq!(s.mode, HVACMode::Defrost);
    assert_eq!(s.blower_duty, 255);
    assert_eq!(s.heater_valve_pct, 100);
    assert_eq!(
        s.vents,
        VentConfig { center: 0, defrost: 100, foot: 0, recirc: 0, main_airflow: 100 }
    );

    let st = s.status(false);
    assert!(st.defrost && !st.recirc && !st.auto && !st.upper && !st.lower);
    assert_eq!(st.fan, FanLevel::High);
}

#[test]
fn defrost_runs_compressor_even_with_ac_off() {
    let mut s = healthy();
    command(&mut s, HvacCmd { defrost: true, ac: false, ..cmd() });
    run(&mut s, COMPRESSOR_START_TICKS);
    assert!(s.compressor_wanted);
    assert!(s.compressor_on);
    assert!(s.status(false).ac_enabled);
}

// ---- 3/4. Set point and range ends -------------------------------------------

#[test]
fn range_ends_select_max_cool_and_max_heat() {
    let mut s = healthy();
    // 60 °F, with OVHD rounding either way.
    for set_temp in [1555, 1556] {
        command(&mut s, HvacCmd { set_temp, ac: true, fan: FanSetting::Low, ..cmd() });
        run(&mut s, 1);
        assert_eq!(s.mode, HVACMode::MaxCool, "{set_temp}");
        assert_eq!(s.blower_duty, 255);
        assert_eq!(s.heater_valve_pct, 0);
        assert_eq!((s.vents.center, s.vents.foot), (100, 0));
        assert!(s.compressor_wanted);
    }
    // 85 °F.
    for set_temp in [2944, 2945] {
        command(&mut s, HvacCmd { set_temp, ac: true, ..cmd() });
        run(&mut s, 1);
        assert_eq!(s.mode, HVACMode::MaxHeat, "{set_temp}");
        assert_eq!(s.blower_duty, 255);
        assert_eq!(s.heater_valve_pct, 100);
        assert_eq!((s.vents.center, s.vents.foot), (0, 100));
        assert!(!s.compressor_wanted);
    }
    // 61 °F and 84 °F are normal control.
    for set_temp in [1611, 2889] {
        command(&mut s, HvacCmd { set_temp, ..cmd() });
        run(&mut s, 1);
        assert_eq!(s.mode, HVACMode::Auto, "{set_temp}");
    }
}

#[test]
fn max_cool_still_respects_ac_off() {
    let mut s = healthy();
    command(&mut s, HvacCmd { set_temp: 1556, ac: false, ..cmd() });
    run(&mut s, COMPRESSOR_START_TICKS);
    assert_eq!(s.mode, HVACMode::MaxCool);
    assert!(!s.compressor_on);
}

#[test]
fn valve_follows_set_point_in_hundredths() {
    let mut s = healthy();
    s.cabin_temp = 2000;
    command(&mut s, HvacCmd { set_temp: 2150, ..cmd() }); // 1.5 °C cold
    run(&mut s, 1);
    assert_eq!(s.heater_valve_pct, 65);
    s.cabin_temp = 2300; // 1.5 °C warm
    run(&mut s, 1);
    assert_eq!(s.heater_valve_pct, 35);
}

// ---- 5. FAN ------------------------------------------------------------------

#[test]
fn fixed_fan_duties() {
    let mut s = healthy();
    for (fan, duty, level) in [
        (FanSetting::Low, 85, FanLevel::Low),
        (FanSetting::Med, 170, FanLevel::Med),
        (FanSetting::High, 255, FanLevel::High),
    ] {
        command(&mut s, HvacCmd { fan, ..cmd() });
        run(&mut s, 1);
        assert_eq!(s.blower_duty, duty);
        assert_eq!(s.status(false).fan, level);
    }
}

#[test]
fn auto_fan_uses_auto_blower() {
    let mut s = healthy();
    s.cabin_temp = 2100;
    command(&mut s, HvacCmd { fan: FanSetting::Auto, set_temp: 2100, ..cmd() });
    run(&mut s, 1);
    assert_eq!(s.blower_duty, 40, "minimum at the set point");
    s.cabin_temp = 1100; // 10 °C off: 150
    run(&mut s, 1);
    assert_eq!(s.blower_duty, 150);
    assert_eq!(s.status(false).fan, FanLevel::Auto);
}

// ---- 6. A/C ------------------------------------------------------------------

#[test]
fn ac_on_lets_compressor_run() {
    let mut s = healthy();
    command(&mut s, HvacCmd { ac: true, ..cmd() });
    run(&mut s, COMPRESSOR_START_TICKS - 1);
    assert!(!s.compressor_on, "still in the minimum rest time");
    run(&mut s, 1);
    assert!(s.compressor_on);
}

#[test]
fn ac_off_never_runs_compressor() {
    let mut s = healthy();
    command(&mut s, HvacCmd { ac: false, ..cmd() });
    run(&mut s, 1000);
    assert!(!s.compressor_wanted);
    assert!(!s.compressor_on);
    assert!(!s.status(false).ac_enabled);
}

// ---- 7/8. Air direction --------------------------------------------------------

#[test]
fn auto_picks_direction_and_ignores_upper_lower() {
    let mut s = healthy();
    for (upper, lower) in [(false, false), (true, false), (false, true), (true, true)] {
        command(&mut s, HvacCmd { auto: true, upper, lower, set_temp: 2100, ..cmd() });

        s.cabin_temp = 2500; // cooling: upper
        run(&mut s, 1);
        assert_eq!((s.vents.center, s.vents.foot), (100, 0));

        s.cabin_temp = 1700; // heating: lower
        run(&mut s, 1);
        assert_eq!((s.vents.center, s.vents.foot), (0, 100));

        s.cabin_temp = 2100; // at the set point: blended
        run(&mut s, 1);
        assert_eq!((s.vents.center, s.vents.foot), (50, 50));

        s.cabin_temp = 2175; // half a band warm
        run(&mut s, 1);
        assert_eq!((s.vents.center, s.vents.foot), (75, 25));
        assert!(s.status(false).auto);
    }
}

#[test]
fn manual_upper_lower() {
    let mut s = healthy();
    let cases = [
        ((true, false), (100, 0), (true, false)),
        ((false, true), (0, 100), (false, true)),
        ((true, true), (50, 50), (true, true)),
        ((false, false), (100, 0), (true, false)),
    ];
    for ((upper, lower), vents, lamps) in cases {
        command(&mut s, HvacCmd { auto: false, upper, lower, ..cmd() });
        run(&mut s, 1);
        assert_eq!((s.vents.center, s.vents.foot), vents, "{upper} {lower}");
        let st = s.status(false);
        assert_eq!((st.upper, st.lower), lamps);
        assert!(!st.auto);
    }
}

// ---- 9. RECIRC -----------------------------------------------------------------

#[test]
fn recirc_sets_flap() {
    let mut s = healthy();
    command(&mut s, HvacCmd { recirc: true, ..cmd() });
    run(&mut s, 1);
    assert_eq!(s.vents.recirc, 100);
    assert!(s.status(false).recirc);
    command(&mut s, HvacCmd { recirc: false, ..cmd() });
    run(&mut s, 1);
    assert_eq!(s.vents.recirc, 0);
    assert!(!s.status(false).recirc);
}

// ---- 10. Interlocks override commands, and the status shows it ----------------

#[test]
fn cold_lockout_holds_blower_and_reports_it() {
    let mut s = healthy();
    s.coolant_temp = Some(2000);
    command(&mut s, HvacCmd { set_temp: 2944, ..cmd() }); // MaxHeat
    run(&mut s, 1);
    assert_eq!(s.blower_duty, 0);
    let st = s.status(false);
    assert_eq!(st.fan, FanLevel::Off);
    assert!(st.faults.cold_lockout);

    // Engine warms up past the release point.
    s.coolant_temp = Some(4000);
    run(&mut s, 1);
    assert_eq!(s.blower_duty, 255);
    assert!(!s.status(false).faults.cold_lockout);
}

#[test]
fn cold_lockout_does_not_hold_defrost() {
    let mut s = healthy();
    s.coolant_temp = Some(2000);
    command(&mut s, HvacCmd { defrost: true, ..cmd() });
    run(&mut s, 1);
    assert_eq!(s.blower_duty, 255);
    assert!(!s.status(false).faults.cold_lockout);
}

#[test]
fn compressor_stops_when_lockout_stops_blower() {
    let mut s = healthy();
    s.cabin_temp = 1800; // cold cabin: heat wanted
    command(&mut s, HvacCmd { ac: true, set_temp: 2100, ..cmd() });
    run(&mut s, COMPRESSOR_START_TICKS);
    assert!(s.compressor_on);
    s.coolant_temp = Some(2000);
    run(&mut s, 1);
    assert_eq!(s.blower_duty, 0);
    assert!(!s.compressor_on);
    assert!(!s.status(false).compressor_running);
}

#[test]
fn low_pressure_blocks_compressor_and_reports_it() {
    let mut s = healthy();
    s.pressure_switch = false;
    command(&mut s, HvacCmd { ac: true, ..cmd() });
    run(&mut s, COMPRESSOR_START_TICKS);
    assert!(!s.compressor_on);
    let st = s.status(false);
    assert!(st.ac_enabled, "A/C is still enabled, it just can't run");
    assert!(!st.compressor_running);
    assert!(st.faults.refrigerant_low);
}

#[test]
fn low_pressure_not_reported_when_compressor_not_wanted() {
    let mut s = healthy();
    s.pressure_switch = false;
    command(&mut s, HvacCmd { ac: false, ..cmd() });
    run(&mut s, 1);
    assert!(!s.status(false).faults.refrigerant_low);
}

#[test]
fn evap_freeze_stops_compressor_and_reports_it() {
    let mut s = healthy();
    command(&mut s, HvacCmd { ac: true, ..cmd() });
    run(&mut s, COMPRESSOR_START_TICKS);
    assert!(s.compressor_on);
    s.output_temp = 100;
    run(&mut s, 1);
    assert!(!s.compressor_on);
    assert!(s.status(false).faults.evap_frozen);
}

#[test]
fn sensor_and_driver_faults_are_reported() {
    let mut s = healthy();
    s.coolant_temp = None;
    s.servo_driver_fault = true;
    run(&mut s, 1);
    let f = s.status(true).faults;
    assert!(f.coolant_sensor && f.servo_driver && f.cmd_stale);
    assert_eq!(f.count(), 3);
}

// ---- Aux fan request -----------------------------------------------------------

#[test]
fn aux_fan_request_follows_compressor() {
    let mut s = healthy();
    command(&mut s, HvacCmd { ac: true, ..cmd() });
    for _ in 0..COMPRESSOR_START_TICKS + 50 {
        s.update();
        assert_eq!(s.status(false).aux_fan_request, s.compressor_on);
    }
    assert!(s.compressor_on);
    s.pressure_switch = false;
    s.update();
    let st = s.status(false);
    assert!(!st.compressor_running && !st.aux_fan_request);
}

// ---- Power state ---------------------------------------------------------------

#[test]
fn power_state_follows_off() {
    let mut s = healthy();
    run(&mut s, 1);
    assert_eq!(s.power_state(), PowerState::Running);
    command(&mut s, HvacCmd { off: true, ..cmd() });
    run(&mut s, 1);
    assert_eq!(s.power_state(), PowerState::Standby);
}
