//! linux: drivers/clk/qcom/gdsc-regulator.c REG_OFFSET.
hw::regs! {
    /// Single-domain control window.
    pub map GDSC {
        /// Global distributed switch control and status.
        GDSCR: u32 = 0x0, unordered;
    }
}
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
