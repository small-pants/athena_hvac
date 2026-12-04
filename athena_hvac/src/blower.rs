use esp_hal::gpio::{Level, Output, OutputConfig, OutputPin};
use esp_hal::ledc::LowSpeed;
use esp_hal::ledc::channel::{Channel, ChannelIFace};

use athena_hvac_logic::state::HVACState;

/// Blower motor: PWM speed control plus a power relay.
pub struct Blower<'d> {
    /// None if the LEDC setup failed. The relay then stays off: without PWM
    /// there's no speed control, and an uncontrolled blower is worse than
    /// none.
    pwm: Option<Channel<'d, LowSpeed>>,
    relay: Output<'d>,
}

impl<'d> Blower<'d> {
    /// `pwm` must be an already-configured LEDC channel (see main.rs), or
    /// None if that failed.
    pub fn new(pwm: Option<Channel<'d, LowSpeed>>, relay: impl OutputPin + 'd) -> Self {
        if let Some(pwm) = &pwm {
            let _ = pwm.set_duty(0);
        }
        Self {
            pwm,
            relay: Output::new(relay, Level::Low, OutputConfig::default()),
        }
    }

    pub fn apply(&mut self, state: &HVACState) {
        let Some(pwm) = &self.pwm else {
            self.relay.set_low();
            return;
        };
        let pct = (state.blower_duty as u32 * 100 / 255) as u8;
        let _ = pwm.set_duty(pct);
        if state.blower_duty > 0 {
            self.relay.set_high();
        } else {
            self.relay.set_low();
        }
    }
}
