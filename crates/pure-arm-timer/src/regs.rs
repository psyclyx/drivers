//! Timer register bit fields (Arm ARM D11, "The Generic Timer") with the
//! names of `include/clocksource/arm_arch_timer.h`, and the memory-mapped
//! `CNTBaseN` frame offsets (Arm ARM I5.8; Linux `arch_timer_mem`,
//! `CNTPCT_LO` .. `CNTV_CTL` in `arm_arch_timer.c`).

use pure_hw::{Reg, bitfield};

bitfield! {
    /// `CNTP_CTL_EL0` / `CNTV_CTL_EL0`, also `CNTP_CTL`/`CNTV_CTL` of a frame.
    pub struct Ctl(u32) {
        /// Timer enable (`ARCH_TIMER_CTRL_ENABLE`).
        ENABLE: [0],
        /// Interrupt mask: 1 masks the output (`ARCH_TIMER_CTRL_IT_MASK`).
        IMASK: [1],
        /// Interrupt status, read-only: the condition `CNT >= CVAL` holds
        /// while enabled (`ARCH_TIMER_CTRL_IT_STAT`).
        ISTATUS: [2],
    }
}

bitfield! {
    /// `CNTKCTL_EL1`: EL0 access and the event stream
    /// (`ARCH_TIMER_USR_*`, `ARCH_TIMER_EVT_*`).
    pub struct Cntkctl(u32) {
        /// EL0 may read the physical counter (`ARCH_TIMER_USR_PCT_ACCESS_EN`).
        EL0PCTEN: [0],
        /// EL0 may read the virtual counter (`ARCH_TIMER_USR_VCT_ACCESS_EN`).
        EL0VCTEN: [1],
        /// Event stream enable (`ARCH_TIMER_VIRT_EVT_EN`).
        EVNTEN: [2],
        /// Event stream direction: 1 = on the 1→0 transition.
        EVNTDIR: [3],
        /// Event stream trigger bit of the counter (`ARCH_TIMER_EVT_TRIGGER_*`).
        EVNTI: [4..8],
        /// EL0 may access the virtual timer registers (`ARCH_TIMER_USR_VT_ACCESS_EN`).
        EL0VTEN: [8],
        /// EL0 may access the physical timer registers (`ARCH_TIMER_USR_PT_ACCESS_EN`).
        EL0PTEN: [9],
        /// FEAT_ECV: `EVNTI` selects bit `EVNTI + 8` (`ARCH_TIMER_EVT_INTERVAL_SCALE`, EVNTIS).
        EVNTIS: [17],
    }
}

/// The memory-mapped timer frame (`CNTBaseN`), 4 KiB.
pub mod frame {
    use super::{Ctl, Reg};

    /// Physical count (`CNTPCT_LO`/`_HI`).
    pub const CNTPCT: Reg<u64> = Reg::new(0x00);
    /// Virtual count (`CNTVCT_LO`/`_HI`).
    pub const CNTVCT: Reg<u64> = Reg::new(0x08);
    /// Counter frequency (`CNTFRQ`), Hz.
    pub const CNTFRQ: Reg<u32> = Reg::new(0x10);
    /// EL0 access control (`CNTEL0ACR`); the frame's `CNTKCTL` analogue.
    pub const CNTEL0ACR: Reg<u32> = Reg::new(0x14);
    /// Virtual offset (`CNTVOFF`), read-only in a frame.
    pub const CNTVOFF: Reg<u64> = Reg::new(0x18);
    /// Physical timer compare value (`CNTP_CVAL_LO`/`_HI`).
    pub const CNTP_CVAL: Reg<u64> = Reg::new(0x20);
    /// Physical timer value (`CNTP_TVAL`): `CVAL - CNT`, signed 32-bit.
    pub const CNTP_TVAL: Reg<u32> = Reg::new(0x28);
    /// Physical timer control (`CNTP_CTL`).
    pub const CNTP_CTL: Reg<Ctl> = Reg::new(0x2c);
    /// Virtual timer compare value (`CNTV_CVAL_LO`/`_HI`).
    pub const CNTV_CVAL: Reg<u64> = Reg::new(0x30);
    /// Virtual timer value (`CNTV_TVAL`).
    pub const CNTV_TVAL: Reg<u32> = Reg::new(0x38);
    /// Virtual timer control (`CNTV_CTL`).
    pub const CNTV_CTL: Reg<Ctl> = Reg::new(0x3c);
    /// Bytes in a frame.
    pub const SIZE: usize = 0x1000;
}

/// `CNTHCTL_EL2` bits Linux names (`CNTHCTL_*`), for a hypervisor caller.
pub mod cnthctl {
    /// `CNTHCTL_EL1PCTEN`.
    pub const EL1PCTEN: u32 = 1 << 0;
    /// `CNTHCTL_EL1PCEN`.
    pub const EL1PCEN: u32 = 1 << 1;
    /// `CNTHCTL_EVNTEN`.
    pub const EVNTEN: u32 = 1 << 2;
    /// `CNTHCTL_EVNTDIR`.
    pub const EVNTDIR: u32 = 1 << 3;
    /// `CNTHCTL_EVNTI`.
    pub const EVNTI: u32 = 0xf << 4;
    /// `CNTHCTL_ECV`.
    pub const ECV: u32 = 1 << 12;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bits_match_linux() {
        assert_eq!(Ctl::ENABLE.mask(), 1 << 0);
        assert_eq!(Ctl::IMASK.mask(), 1 << 1);
        assert_eq!(Ctl::ISTATUS.mask(), 1 << 2);
        assert_eq!(Cntkctl::EL0PCTEN.mask(), 1 << 0);
        assert_eq!(Cntkctl::EL0VCTEN.mask(), 1 << 1);
        assert_eq!(Cntkctl::EVNTEN.mask(), 1 << 2);
        assert_eq!(Cntkctl::EVNTI.mask(), 0xf << 4);
        assert_eq!(Cntkctl::EL0VTEN.mask(), 1 << 8);
        assert_eq!(Cntkctl::EL0PTEN.mask(), 1 << 9);
        assert_eq!(Cntkctl::EVNTIS.mask(), 1 << 17);
        assert_eq!(frame::CNTVCT.offset, 0x08);
        assert_eq!(frame::CNTFRQ.offset, 0x10);
        assert_eq!(frame::CNTP_CVAL.offset, 0x20);
        assert_eq!(frame::CNTP_CTL.offset, 0x2c);
        assert_eq!(frame::CNTV_CVAL.offset, 0x30);
        assert_eq!(frame::CNTV_CTL.offset, 0x3c);
        assert_eq!(cnthctl::ECV, 1 << 12);
    }
}
