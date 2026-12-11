//! The HPET register map (IA-PC HPET 1.0a §2.3), with the names of Linux
//! `arch/x86/include/asm/hpet.h` and `include/linux/hpet.h`.
//!
//! The block is 1 KiB (`HPET_MMAP_SIZE`). Every register is 64 bits wide
//! but the spec guarantees 32-bit accesses and Linux only ever issues
//! `readl`/`writel` (`hpet_readl`/`hpet_writel`), so the `Reg`s here are
//! 32-bit halves: `HPET_ID` is the low dword of the General Capabilities
//! register and `HPET_PERIOD` its high dword, and so on. Timer `n`'s block
//! starts at `0x100 + 0x20 * n`.

use hw::{Reg, bitfield};

/// Size of the register block (`HPET_MMAP_SIZE`).
pub const HPET_MMAP_SIZE: usize = 1024;
/// Most timers an HPET block can have (`HPET_MAX_TIMERS`): `NUM_TIM_CAP` is 5 bits.
pub const HPET_MAX_TIMERS: usize = 32;
/// Femtoseconds per second (`FSEC_PER_SEC`).
pub const FSEC_PER_SEC: u64 = 1_000_000_000_000_000;

hw::regs! {
    /// The HPET register block (HPET 1.0a §2.3, Linux `asm/hpet.h`).
    pub map HPET {
        /// `HPET_ID`: low dword of General Capabilities and ID.
        HPET_ID: Id = 0x000;
        /// `HPET_PERIOD`: high dword of General Capabilities and ID, the main
        /// counter tick period in femtoseconds (`COUNTER_CLK_PERIOD`).
        HPET_PERIOD: u32 = 0x004;
        /// `HPET_CFG`: General Configuration (low dword; the high dword is reserved).
        HPET_CFG: Cfg = 0x010;
        /// `HPET_STATUS`: General Interrupt Status, one RW1C bit per timer (level
        /// mode only; edge-triggered timers leave it alone).
        HPET_STATUS: u32 = 0x020;
        /// `HPET_COUNTER`: low dword of the main counter.
        HPET_COUNTER: u32 = 0x0f0;
        /// High dword of the main counter.
        HPET_COUNTER_HI: u32 = 0x0f4;
        /// `HPET_Tn_CFG(n)`: timer configuration and capabilities, low dword.
        HPET_TN_CFG: TnCfg = 0x100, array(HPET_MAX_TIMERS, TIMER_STRIDE);
        /// High dword of `HPET_Tn_CFG(n)`: `Tn_INT_ROUTE_CAP`, one bit per
        /// I/O APIC input the timer can be routed to.
        HPET_TN_ROUTE_CAP: u32 = 0x104, array(HPET_MAX_TIMERS, TIMER_STRIDE);
        /// `HPET_Tn_CMP(n)`: comparator, low dword.
        HPET_TN_CMP: u32 = 0x108, array(HPET_MAX_TIMERS, TIMER_STRIDE);
        /// High dword of `HPET_Tn_CMP(n)` (64-bit timers only).
        HPET_TN_CMP_HI: u32 = 0x10c, array(HPET_MAX_TIMERS, TIMER_STRIDE);
        /// `HPET_Tn_ROUTE(n)`: FSB interrupt route, low dword = message value
        /// (`Tn_FSB_INT_VAL`, what Linux writes `msg->data` to).
        HPET_TN_ROUTE: u32 = 0x110, array(HPET_MAX_TIMERS, TIMER_STRIDE);
        /// `HPET_Tn_ROUTE(n) + 4`: FSB interrupt route, high dword = message
        /// address (`Tn_FSB_INT_ADDR`, what Linux writes `msg->address_lo` to).
        HPET_TN_ROUTE_ADDR: u32 = 0x114, array(HPET_MAX_TIMERS, TIMER_STRIDE);
    }
}

/// Bytes between two timers' register blocks.
pub const TIMER_STRIDE: usize = 0x20;

/// Byte offset of timer `n`'s block.
#[inline(always)]
#[must_use]
pub const fn timer_base(n: u8) -> usize {
    HPET_TN_CFG.at(n as usize, TIMER_STRIDE).offset
}
/// `HPET_Tn_CFG(n)`.
#[inline(always)]
#[must_use]
pub const fn hpet_tn_cfg(n: u8) -> Reg<TnCfg> {
    HPET_TN_CFG.at(n as usize, TIMER_STRIDE)
}
/// `Tn_INT_ROUTE_CAP` of timer `n`.
#[inline(always)]
#[must_use]
pub const fn hpet_tn_route_cap(n: u8) -> Reg<u32> {
    HPET_TN_ROUTE_CAP.at(n as usize, TIMER_STRIDE)
}
/// `HPET_Tn_CMP(n)`.
#[inline(always)]
#[must_use]
pub const fn hpet_tn_cmp(n: u8) -> Reg<u32> {
    HPET_TN_CMP.at(n as usize, TIMER_STRIDE)
}
/// High dword of `HPET_Tn_CMP(n)`.
#[inline(always)]
#[must_use]
pub const fn hpet_tn_cmp_hi(n: u8) -> Reg<u32> {
    HPET_TN_CMP_HI.at(n as usize, TIMER_STRIDE)
}
/// `HPET_Tn_ROUTE(n)`.
#[inline(always)]
#[must_use]
pub const fn hpet_tn_route(n: u8) -> Reg<u32> {
    HPET_TN_ROUTE.at(n as usize, TIMER_STRIDE)
}
/// `HPET_Tn_ROUTE(n) + 4`.
#[inline(always)]
#[must_use]
pub const fn hpet_tn_route_addr(n: u8) -> Reg<u32> {
    HPET_TN_ROUTE_ADDR.at(n as usize, TIMER_STRIDE)
}

bitfield! {
    /// General Capabilities and ID, low dword (`HPET_ID_*`).
    pub struct Id(u32) {
        /// `HPET_ID_REV`: revision; a value of zero means "not an HPET".
        REV: [0..8],
        /// `HPET_ID_NUMBER`: number of timers minus one (`NUM_TIM_CAP`).
        NUMBER: [8..13],
        /// `HPET_ID_64BIT`: the main counter is 64 bits (`COUNT_SIZE_CAP`).
        BIT64: [13],
        /// `HPET_ID_LEGSUP`: legacy replacement routing supported (`LEG_RT_CAP`).
        LEGSUP: [15],
        /// `HPET_ID_VENDOR`: PCI vendor id of the implementor.
        VENDOR: [16..32],
    }
}

bitfield! {
    /// General Configuration (`HPET_CFG_*`).
    pub struct Cfg(u32) {
        /// `HPET_CFG_ENABLE`: the main counter runs and timers may interrupt (`ENABLE_CNF`).
        ENABLE: [0],
        /// `HPET_CFG_LEGACY`: timer 0 drives IRQ0/IOAPIC 2, timer 1 IRQ8 (`LEG_RT_CNF`).
        LEGACY: [1],
    }
}

bitfield! {
    /// Timer configuration and capabilities, low dword (`HPET_TN_*`).
    pub struct TnCfg(u32) {
        /// `HPET_TN_LEVEL`: level-triggered interrupt (`Tn_INT_TYPE_CNF`); clear = edge.
        LEVEL: [1],
        /// `HPET_TN_ENABLE`: interrupt enable (`Tn_INT_ENB_CNF`).
        ENABLE: [2],
        /// `HPET_TN_PERIODIC`: periodic mode (`Tn_TYPE_CNF`).
        PERIODIC: [3],
        /// `HPET_TN_PERIODIC_CAP`: periodic mode supported (`Tn_PER_INT_CAP`, read only).
        PERIODIC_CAP: [4],
        /// `HPET_TN_64BIT_CAP`: 64-bit comparator (`Tn_SIZE_CAP`, read only).
        BIT64_CAP: [5],
        /// `HPET_TN_SETVAL`: the next comparator write sets the accumulator
        /// in periodic mode (`Tn_VAL_SET_CNF`); self-clearing.
        SETVAL: [6],
        /// `HPET_TN_32BIT`: force a 64-bit timer to 32-bit mode (`Tn_32MODE_CNF`).
        BIT32: [8],
        /// `HPET_TN_ROUTE`: I/O APIC input the interrupt goes to (`Tn_INT_ROUTE_CNF`).
        ROUTE: [9..14],
        /// `HPET_TN_FSB`: deliver the interrupt as an FSB (MSI) message (`Tn_FSB_EN_CNF`).
        FSB: [14],
        /// `HPET_TN_FSB_CAP`: FSB delivery supported (`Tn_FSB_INT_DELCAP`, read only).
        FSB_CAP: [15],
    }
}

/// `HPET_TN_ROUTE_SHIFT`: bit position of `TnCfg::ROUTE`.
pub const HPET_TN_ROUTE_SHIFT: u32 = 9;
/// `HPET_LEGACY_8254`: the I/O APIC input timer 0 drives in legacy mode.
pub const HPET_LEGACY_8254: u8 = 2;
/// `HPET_LEGACY_RTC`: the I/O APIC input timer 1 drives in legacy mode.
pub const HPET_LEGACY_RTC: u8 = 8;

impl TnCfg {
    /// The bits `hpet_enable()` treats as capabilities or routing and
    /// does not complain about: everything else set in a timer's boot
    /// configuration is "Unknown bits".
    pub const KNOWN: u32 =
        0x0008 | 0x0010 | 0x0020 | 0x0100 | 0x3e00 | 0x4000 | 0x8000 | 0x0004 | 0x0002;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_offsets_and_masks() {
        assert_eq!(hpet_tn_cfg(0).offset, 0x100);
        assert_eq!(hpet_tn_cmp(0).offset, 0x108);
        assert_eq!(hpet_tn_route(0).offset, 0x110);
        assert_eq!(hpet_tn_cfg(1).offset, 0x120);
        assert_eq!(hpet_tn_cmp(2).offset, 0x148);
        assert_eq!(hpet_tn_route(2).offset, 0x150);
        assert_eq!(Id::NUMBER.mask(), 0x1f00);
        assert_eq!(Id::BIT64.mask(), 0x2000);
        assert_eq!(Id::LEGSUP.mask(), 0x8000);
        assert_eq!(Id::VENDOR.mask(), 0xffff_0000);
        assert_eq!(TnCfg::LEVEL.mask(), 0x0002);
        assert_eq!(TnCfg::ENABLE.mask(), 0x0004);
        assert_eq!(TnCfg::PERIODIC.mask(), 0x0008);
        assert_eq!(TnCfg::PERIODIC_CAP.mask(), 0x0010);
        assert_eq!(TnCfg::BIT64_CAP.mask(), 0x0020);
        assert_eq!(TnCfg::SETVAL.mask(), 0x0040);
        assert_eq!(TnCfg::BIT32.mask(), 0x0100);
        assert_eq!(TnCfg::ROUTE.mask(), 0x3e00);
        assert_eq!(TnCfg::FSB.mask(), 0x4000);
        assert_eq!(TnCfg::FSB_CAP.mask(), 0x8000);
        assert_eq!(TnCfg::ROUTE.shift, HPET_TN_ROUTE_SHIFT);
        assert_eq!(Cfg::ENABLE.mask(), 1);
        assert_eq!(Cfg::LEGACY.mask(), 2);
    }
}
