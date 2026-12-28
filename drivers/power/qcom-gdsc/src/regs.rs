//! linux: drivers/clk/qcom/gdsc-regulator.c REG_OFFSET.
hw::regs! {
    /// Single-domain control window.
    pub map GDSC {
        /// Global distributed switch control and status.
        GDSCR: u32 = 0x0, unordered;
    }
}
hw::regs! {
    /// Companion words of one domain, each at its own offset.
    pub map COMPANION {
        /// The whole word at a [`crate::Layout`] offset.
        WORD: u32 = 0x0, unordered;
    }
}
hw::regs! {
    /// Second word of a domain that reports finished transitions.
    /// linux: gdsc.c CFG_GDSCR_OFFSET.
    pub map CONFIG {
        /// Transition status.
        CFG_GDSCR: u32 = 0x4, unordered;
    }
}
/// The domain finished powering up.
pub const POWER_UP_COMPLETE: u32 = 1 << 16;
/// The domain finished powering down.
pub const POWER_DOWN_COMPLETE: u32 = 1 << 15;
/// Wait count of the remaining switches.
pub const EN_REST_WAIT: u32 = 15 << 20;
/// Wait count of the first few switches.
pub const EN_FEW_WAIT: u32 = 15 << 16;
/// Block reset, in each of the three graphics reset words.
pub const BCR_BLK_ARES: u32 = 1;
/// Isolate the graphics memory's outputs, in the domain word.
pub const GMEM_CLAMP_IO: u32 = 1;
/// Reset the graphics memory's always-on logic, in the domain word.
pub const GMEM_RESET: u32 = 1 << 4;
/// Observed power state.
pub const PWR_ON: u32 = 1 << 31;
/// Clock disable wait count.
pub const CLK_DIS_WAIT: u32 = 15 << 12;
/// Retain flip-flops.
pub const RETAIN_FF_ENABLE: u32 = 1 << 11;
/// Override hardware power switches.
pub const SW_OVERRIDE: u32 = 1 << 2;
/// Hardware trigger.
pub const HW_CONTROL: u32 = 1 << 1;
/// Software collapse request.
pub const SW_COLLAPSE: u32 = 1;
/// Return the firmware handoff value with software control and optional
/// wait cycles. Invalid cycle counts leave the register untouched.
pub const fn takeover(raw: u32, cycles: Option<u8>) -> Option<u32> {
    let control = raw & !(SW_OVERRIDE | HW_CONTROL);
    match cycles {
        None => Some(control),
        Some(n) if n < 16 => Some((control & !CLK_DIS_WAIT) | ((n as u32) << 12)),
        _ => None,
    }
}
/// Replace the power-up wait counts, `[rest, few]`. Counts that do not fit
/// are refused.
pub const fn ramp(raw: u32, [rest, few]: [u8; 2]) -> Option<u32> {
    if rest > 15 || few > 15 {
        return None;
    }
    let waits = (rest as u32) << 20 | (few as u32) << 16;
    Some(raw & !(EN_REST_WAIT | EN_FEW_WAIT) | waits)
}
