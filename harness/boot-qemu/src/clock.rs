//! The generic timer's physical counter as a nanosecond clock.
//!
//! `CNTPCT_EL0` counts at `CNTFRQ_EL0` Hz from reset; QEMU's `virt` machine
//! reports 62.5 MHz or 1 GHz depending on the machine version. Both
//! registers are readable from EL1 without any setup.

use core::arch::asm;

/// Counter frequency in Hz.
pub fn frequency_hz() -> u64 {
    let f: u64;
    // SAFETY: reading CNTFRQ_EL0 has no side effects and is permitted at EL1.
    unsafe { asm!("mrs {}, cntfrq_el0", out(reg) f, options(nomem, nostack, preserves_flags)) };
    f
}

/// Raw counter value. The `isb` keeps the read from being hoisted above
/// preceding instructions, as the architecture allows otherwise.
pub fn ticks() -> u64 {
    let t: u64;
    // SAFETY: reading CNTPCT_EL0 has no side effects and is permitted at EL1.
    unsafe {
        asm!(
            "isb",
            "mrs {}, cntpct_el0",
            out(reg) t,
            options(nomem, nostack, preserves_flags)
        );
    }
    t
}

/// Monotonic nanoseconds since reset. The 128-bit intermediate means no
/// overflow for any realistic frequency or uptime.
pub fn now_ns() -> u64 {
    let f = frequency_hz().max(1);
    (u128::from(ticks()) * 1_000_000_000 / u128::from(f)) as u64
}
