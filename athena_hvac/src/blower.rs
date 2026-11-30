use esp_hal::gpio::{Level, Output, OutputConfig, OutputPin};
use esp_hal::ledc::LowSpeed;
use esp_hal::ledc::channel::{Channel, ChannelIFace};

use crate::state::HVACState;

/// Blower motor: PWM speed control plus a power relay.
pub struct Blower<'d> {
    pwm: Channel<'d, LowSpeed>,
    relay: Output<'d>,
}

impl<'d> Blower<'d> {
    /// `pwm` must be an already-configured LEDC channel (see main.rs).
    pub fn new(pwm: Channel<'d, LowSpeed>, relay: impl OutputPin + 'd) -> Self {
        let _ = pwm.set_duty(0);
        Self {
            pwm,
            relay: Output::new(relay, Level::Low, OutputConfig::default()),
        }
    }

    pub fn apply(&mut self, state: &HVACState) {
        let pct = (state.blower_duty as u32 * 100 / 255) as u8;
        let _ = self.pwm.set_duty(pct);
        if state.blower_duty > 0 {
            self.relay.set_high();
        } else {
            self.relay.set_low();
        }
    }
}
