use esp_hal::analog::adc::{
    Adc, AdcCalCurve, AdcCalScheme, AdcChannel, AdcConfig, AdcPin, Attenuation,
};
use esp_hal::gpio::AnalogPin;
use esp_hal::peripherals::ADC1;

use athena_hvac_logic::convert::{coolant_mv_to_centi, tmp36_mv_to_centi};
use athena_hvac_logic::filter::{Ema, median};
use athena_hvac_logic::state::HVACState;

type CalPin<'d, P> = AdcPin<P, ADC1<'d>, AdcCalCurve<ADC1<'d>>>;

/// Samples taken per channel per tick; the median is kept.
const SAMPLES: usize = 5;

/// Temperature sensors on the ESP32's own ADC. Readings go into the state in
/// hundredths of °C; the conversions live in `athena_hvac_logic::convert`.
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
            state.cabin_temp = tmp36_mv_to_centi(self.cabin_ema.update(mv));
        }
        if let Some(mv) = read_median(&mut self.adc, &mut self.evap_pin) {
            state.output_temp = tmp36_mv_to_centi(self.evap_ema.update(mv));
        }
        // A failed read counts as a sensor fault (None), same as a broken
        // wire. A broken wire shows up after the average catches up, about a
        // second.
        state.coolant_temp = read_median(&mut self.adc, &mut self.coolant_pin)
            .map(|mv| self.coolant_ema.update(mv))
            .and_then(coolant_mv_to_centi);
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
