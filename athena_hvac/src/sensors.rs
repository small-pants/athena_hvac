use esp_hal::analog::adc::{
    Adc, AdcCalCurve, AdcCalScheme, AdcChannel, AdcConfig, AdcPin, Attenuation,
};
use esp_hal::gpio::AnalogPin;
use esp_hal::peripherals::ADC1;

use crate::filter::{Ema, median};
use crate::state::HVACState;

type CalPin<'d, P> = AdcPin<P, ADC1<'d>, AdcCalCurve<ADC1<'d>>>;

/// Samples taken per channel per tick; the median is kept.
const SAMPLES: usize = 5;

/// Temperature sensors on the ESP32's own ADC. (The dials are on the ADS1115;
/// see `dials.rs`.)
pub struct Sensors<'d, CabinPin, EvapPin, CoolantPin>
where
    CabinPin: AdcChannel + AnalogPin,
    EvapPin: AdcChannel + AnalogPin,
    CoolantPin: AdcChannel + AnalogPin,
{
    adc: Adc<'d, ADC1<'d>, esp_hal::Blocking>,
    cabin_pin: CalPin<'d, CabinPin>,
    evap_pin: CalPin<'d, EvapPin>,
    coolant_pin: CalPin<'d, CoolantPin>,
    // Temperatures change slowly, so a heavy average (1/8 per tick).
    cabin_ema: Ema<3>,
    evap_ema: Ema<3>,
    coolant_ema: Ema<3>,
}

impl<'d, CabinPin, EvapPin, CoolantPin> Sensors<'d, CabinPin, EvapPin, CoolantPin>
where
    CabinPin: AdcChannel + AnalogPin,
    EvapPin: AdcChannel + AnalogPin,
    CoolantPin: AdcChannel + AnalogPin,
{
    pub fn new(
        adc1: ADC1<'d>,
        cabin_pin: CabinPin,
        evap_pin: EvapPin,
        coolant_pin: CoolantPin,
    ) -> Self {
        let mut config = AdcConfig::new();

        let cabin_pin = config.enable_pin_with_cal::<_, AdcCalCurve<_>>(
            cabin_pin,
            // _6dB tops out around 2V on the C6 (~1.1V reference). That's enough
            // for a TMP36, which only outputs 0.1-1.75V.
            Attenuation::_6dB,
        );
        let evap_pin = config.enable_pin_with_cal::<_, AdcCalCurve<_>>(
            evap_pin,
            Attenuation::_6dB,
        );
        let coolant_pin = config.enable_pin_with_cal::<_, AdcCalCurve<_>>(
            coolant_pin,
            // Thermistor divider can sit anywhere in 0-3.3V.
            Attenuation::_11dB,
        );

        let adc = Adc::new(adc1, config);

        Self {
            adc,
            cabin_pin,
            evap_pin,
            coolant_pin,
            cabin_ema: Ema::new(),
            evap_ema: Ema::new(),
            coolant_ema: Ema::new(),
        }
    }

    pub fn update(&mut self, state: &mut HVACState) {
        // AdcCalCurve returns millivolts directly. A failed read keeps the
        // previous value, except for coolant (below).
        if let Some(mv) = read_median(&mut self.adc, &mut self.cabin_pin) {
            state.cabin_temp = mv_to_celsius(self.cabin_ema.update(mv));
        }
        if let Some(mv) = read_median(&mut self.adc, &mut self.evap_pin) {
            state.output_temp = mv_to_celsius(self.evap_ema.update(mv));
        }
        // A failed read counts as a sensor fault (None), same as a broken
        // wire. A broken wire shows up after the average catches up, about a
        // second.
        state.coolant_temp = read_median(&mut self.adc, &mut self.coolant_pin)
            .map(|mv| self.coolant_ema.update(mv))
            .and_then(coolant_mv_to_celsius);
    }
}

/// Take `SAMPLES` readings and return the median. None if any read fails.
fn read_median<'d, P, CS>(
    adc: &mut Adc<'d, ADC1<'d>, esp_hal::Blocking>,
    pin: &mut AdcPin<P, ADC1<'d>, CS>,
) -> Option<u16>
where
    P: AdcChannel,
    CS: AdcCalScheme<ADC1<'d>>,
{
    let mut samples = [0u16; SAMPLES];
    for sample in &mut samples {
        *sample = nb::block!(adc.read_oneshot(pin)).ok()?;
    }
    Some(median(&mut samples))
}

/// Convert a TMP36 reading to Celsius (500mV offset, 10mV/°C)
fn mv_to_celsius(mv: u16) -> i32 {
    (mv as i32 - 500) / 10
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

/// (resistance in ohms, °C), resistance strictly decreasing.
const NTC_TABLE: [(u32, i32); 11] = [
    (105_400, -20),
    (33_600, 0),
    (12_540, 20),
    (8_040, 30),
    (5_300, 40),
    (3_590, 50),
    (2_490, 60),
    (1_270, 80),
    (698, 100),
    (407, 120),
    (250, 140),
];

/// Returns None if the reading looks like an open or shorted sensor.
fn coolant_mv_to_celsius(mv: u16) -> Option<i32> {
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
