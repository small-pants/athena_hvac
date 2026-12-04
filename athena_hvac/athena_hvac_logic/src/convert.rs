//! Sensor millivolts to temperature, in hundredths of °C.

/// TMP36: 500 mV offset, 10 mV/°C, so 1 mV = 0.1 °C = 10 hundredths.
pub fn tmp36_mv_to_centi(mv: u16) -> i32 {
    (mv as i32 - 500) * 10
}

// ---- Coolant thermistor ----------------------------------------------------
//
// Circuit: 3.3V -- COOLANT_PULLUP_OHMS -- ADC pin -- NTC thermistor -- GND
//
// Use a dedicated sensor, not the dash gauge's sender: that one is wired to
// the gauge and won't read correctly through this divider.
//
// TODO: the table below is a generic 10k NTC (B=3950). Replace it with the
// resistance table from your sensor's datasheet, and pick a pull-up close to
// the sensor's resistance around the lockout temperature (~40°C).

const SUPPLY_MV: u32 = 3300;
const COOLANT_PULLUP_OHMS: u32 = 10_000;

/// (resistance in ohms, hundredths of °C), resistance strictly decreasing.
const NTC_TABLE: [(u32, i32); 11] = [
    (105_400, -2000),
    (33_600, 0),
    (12_540, 2000),
    (8_040, 3000),
    (5_300, 4000),
    (3_590, 5000),
    (2_490, 6000),
    (1_270, 8000),
    (698, 10_000),
    (407, 12_000),
    (250, 14_000),
];

/// Returns None if the reading looks like an open or shorted sensor.
pub fn coolant_mv_to_centi(mv: u16) -> Option<i32> {
    let mv = mv as u32;
    // Near the rails = broken wire (pulled up to 3.3V) or short to ground.
    if !(50..=3200).contains(&mv) {
        return None;
    }
    let ohms = COOLANT_PULLUP_OHMS * mv / (SUPPLY_MV - mv);

    let (first_r, first_t) = NTC_TABLE[0];
    if ohms >= first_r {
        return Some(first_t);
    }
    for pair in NTC_TABLE.windows(2) {
        let (r_hi, t_lo) = pair[0];
        let (r_lo, t_hi) = pair[1];
        if ohms >= r_lo {
            // Linear interpolation between the two table points.
            let frac_num = (r_hi - ohms) as i32;
            let frac_den = (r_hi - r_lo) as i32;
            return Some(t_lo + (t_hi - t_lo) * frac_num / frac_den);
        }
    }
    Some(NTC_TABLE[NTC_TABLE.len() - 1].1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tmp36_scaling() {
        assert_eq!(tmp36_mv_to_centi(500), 0);
        assert_eq!(tmp36_mv_to_centi(750), 2500);
        assert_eq!(tmp36_mv_to_centi(400), -1000);
    }

    #[test]
    fn coolant_table_points_and_faults() {
        // 10k pull-up and 5.3k at 40 °C: 3300 * 5300 / 15300 = 1143 mV.
        let t = coolant_mv_to_centi(1143).unwrap();
        assert!((3980..=4020).contains(&t), "{t}");
        assert_eq!(coolant_mv_to_centi(3300), None); // open circuit
        assert_eq!(coolant_mv_to_centi(10), None); // short to ground
    }
}
