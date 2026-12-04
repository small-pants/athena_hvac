//! Athena CAN bus over the TWAI peripheral: receive HVAC_CMD, send
//! HVAC_STATUS and HEARTBEAT.

use athena_hvac_logic::can_msgs::{HVAC_CMD_ID, HvacCmd};
use embedded_can::{Frame, Id};
use embedded_hal::delay::DelayNs;
use esp_hal::Blocking;
use esp_hal::twai::filter::SingleStandardFilter;
use esp_hal::twai::{EspTwaiError, EspTwaiFrame, StandardId, Twai, TwaiConfiguration};

/// How long `send` waits for the single TX buffer to free up. A frame takes
/// about 0.25 ms at 500 kbit/s, so this covers one frame ahead of us plus
/// some arbitration losses. If the bus is dead (no ACKs), we give up and drop
/// the frame rather than stall the control loop.
const TX_WAIT_US: u32 = 2_000;
const TX_POLL_US: u32 = 50;

/// Minimum ticks between bus-off recovery attempts (1 s).
const RECOVERY_INTERVAL_TICKS: u32 = 10;

pub struct CanBus<'d> {
    /// Always Some except briefly during bus-off recovery.
    twai: Option<Twai<'d, Blocking>>,
    ticks_since_recovery: u32,
    warned_tx: bool,
}

impl<'d> CanBus<'d> {
    pub fn new(mut config: TwaiConfiguration<'d, Blocking>) -> Self {
        // Only accept HVAC_CMD in hardware. The receive FIFO holds just a few
        // frames, and the other nodes' traffic would otherwise crowd it out
        // between our 100 ms polls.
        match (StandardId::new(HVAC_CMD_ID), StandardId::new(StandardId::MAX.as_raw())) {
            (Some(code), Some(mask)) => {
                config.set_filter(SingleStandardFilter::new_from_code_mask(
                    code, mask, false, true, [0, 0], [0, 0],
                ));
            }
            _ => defmt::warn!("CAN: couldn't build HVAC_CMD filter; accepting all frames"),
        }
        Self {
            twai: Some(config.start()),
            ticks_since_recovery: RECOVERY_INTERVAL_TICKS,
            warned_tx: false,
        }
    }

    /// Call once per tick before receiving. Recovers from bus-off.
    pub fn service(&mut self) {
        self.ticks_since_recovery = self.ticks_since_recovery.saturating_add(1);
        let bus_off = self.twai.as_ref().is_some_and(|t| t.is_bus_off());
        if bus_off && self.ticks_since_recovery >= RECOVERY_INTERVAL_TICKS {
            defmt::warn!("CAN: bus-off, restarting controller");
            if let Some(twai) = self.twai.take() {
                self.twai = Some(twai.stop().start());
            }
            self.ticks_since_recovery = 0;
        }
    }

    /// Drain the receive FIFO and return the newest valid HVAC_CMD, if any.
    pub fn receive_cmd(&mut self) -> Option<HvacCmd> {
        let twai = self.twai.as_mut()?;
        let mut newest = None;
        // Bounded so a babbling bus can't hold the loop here.
        for _ in 0..32 {
            match twai.receive() {
                Ok(frame) => {
                    if let Some(cmd) = decode_cmd(&frame) {
                        newest = Some(cmd);
                    }
                }
                Err(nb::Error::WouldBlock) => break,
                Err(nb::Error::Other(e)) => {
                    // Overrun or a bad frame: skip it and keep draining.
                    log_rx_error(e);
                }
            }
        }
        newest
    }

    /// Send a standard-ID frame. Returns false if it was dropped.
    pub fn send(&mut self, id: u16, data: &[u8], delay: &mut impl DelayNs) -> bool {
        let Some(twai) = self.twai.as_mut() else { return false };
        let Some(frame) = StandardId::new(id).and_then(|id| EspTwaiFrame::new(id, data)) else {
            return false;
        };
        let mut waited = 0;
        loop {
            match twai.transmit(&frame) {
                Ok(()) => {
                    self.warned_tx = false;
                    return true;
                }
                Err(nb::Error::WouldBlock) if waited < TX_WAIT_US => {
                    delay.delay_us(TX_POLL_US);
                    waited += TX_POLL_US;
                }
                Err(_) => {
                    if !self.warned_tx {
                        defmt::warn!("CAN: transmit failing (no ACK or bus-off); dropping frames");
                        self.warned_tx = true;
                    }
                    return false;
                }
            }
        }
    }
}

fn decode_cmd(frame: &EspTwaiFrame) -> Option<HvacCmd> {
    if frame.is_remote_frame() {
        return None;
    }
    // The hardware filter can let through extended IDs that share the bit
    // pattern, so check the ID type here too.
    let Id::Standard(id) = frame.id() else { return None };
    HvacCmd::decode(id.as_raw(), frame.data()).ok()
}

fn log_rx_error(e: EspTwaiError) {
    defmt::debug!("CAN: receive error {}", e);
}
