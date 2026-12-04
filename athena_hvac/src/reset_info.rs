//! Why did we last reset? Reported in HEARTBEAT.
//!
//! A panic halts the CPU in esp-backtrace's handler. The main loop stops
//! feeding the watchdog, which resets the chip within 1 s. So the hardware
//! reports a watchdog reset, and a flag left in RTC memory (which survives
//! resets, not power cycles) tells us it was really a panic.

use athena_hvac_logic::can_msgs::ResetReason;
use athena_hvac_logic::reset::{HwReset, PANIC_MAGIC, classify, panic_flag_set};
use esp_hal::ram;
use esp_hal::rtc_cntl::SocResetReason;

/// Zeroed by esp-hal on the first boot after power-on, then left alone across
/// resets.
#[ram(unstable(rtc_fast, persistent))]
static mut PANIC_FLAG: u32 = 0;

/// Called by esp-backtrace (feature `custom-pre-backtrace`) at the start of
/// its panic handler, before it prints the backtrace and halts.
#[unsafe(no_mangle)]
fn custom_pre_backtrace() {
    // SAFETY: single core, and we're in the panic handler: nothing else runs.
    unsafe { core::ptr::addr_of_mut!(PANIC_FLAG).write_volatile(PANIC_MAGIC) };
}

/// Read the reset cause and the panic flag, then clear the flag so the next
/// reset starts fresh. Call once at boot.
pub fn take_reset_reason() -> ResetReason {
    // SAFETY: called once at boot, before anything else touches the flag.
    let raw = unsafe {
        let p = core::ptr::addr_of_mut!(PANIC_FLAG);
        let raw = p.read_volatile();
        p.write_volatile(0);
        raw
    };
    let hw = match esp_hal::system::reset_reason() {
        // On the C6 a chip-level brownout or super-watchdog reset also
        // reports as ChipPowerOn (0x01); they can't be told apart here.
        Some(SocResetReason::ChipPowerOn) => HwReset::PowerOn,
        Some(SocResetReason::SysBrownOut) => HwReset::Brownout,
        Some(
            SocResetReason::CoreMwdt0
            | SocResetReason::CoreMwdt1
            | SocResetReason::Cpu0Mwdt0
            | SocResetReason::Cpu0Mwdt1
            | SocResetReason::CoreRtcWdt
            | SocResetReason::Cpu0RtcWdt
            | SocResetReason::SysRtcWdt
            | SocResetReason::SysSuperWdt,
        ) => HwReset::Watchdog,
        _ => HwReset::Other,
    };
    classify(hw, panic_flag_set(raw))
}
