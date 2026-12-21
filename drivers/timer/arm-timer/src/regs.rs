//! Timer register bit fields (Arm ARM D11, "The Generic Timer") with the
//! names of `include/clocksource/arm_arch_timer.h`, and the memory-mapped
//! `CNTBaseN` frame offsets (Arm ARM I5.8; Linux `arch_timer_mem`,
//! `CNTPCT_LO` .. `CNTV_CTL` in `arm_arch_timer.c`).

use hw::bitfield;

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
    use super::Ctl;

    hw::regs! {
        /// One `CNTBaseN` frame (Arm ARM I5.8; Linux `arch_timer_mem`).
        /// Nothing here publishes memory: every row is `unordered`.
        pub map CNTBASE {
            /// Physical count (`CNTPCT_LO`/`_HI`).
            CNTPCT: u64 = 0x00, unordered;
            /// Virtual count (`CNTVCT_LO`/`_HI`).
            CNTVCT: u64 = 0x08, unordered;
            /// Counter frequency (`CNTFRQ`), Hz.
            CNTFRQ: u32 = 0x10, unordered;
            /// EL0 access control (`CNTEL0ACR`); the frame's `CNTKCTL` analogue.
            CNTEL0ACR: u32 = 0x14, unordered;
            /// Virtual offset (`CNTVOFF`), read-only in a frame.
            CNTVOFF: u64 = 0x18, unordered;
            /// Physical timer compare value (`CNTP_CVAL_LO`/`_HI`).
            CNTP_CVAL: u64 = 0x20, unordered;
            /// Physical timer value (`CNTP_TVAL`): `CVAL - CNT`, signed 32-bit.
            CNTP_TVAL: u32 = 0x28, unordered;
            /// Physical timer control (`CNTP_CTL`).
            CNTP_CTL: Ctl = 0x2c, unordered;
            /// Virtual timer compare value (`CNTV_CVAL_LO`/`_HI`).
            CNTV_CVAL: u64 = 0x30, unordered;
            /// Virtual timer value (`CNTV_TVAL`).
            CNTV_TVAL: u32 = 0x38, unordered;
            /// Virtual timer control (`CNTV_CTL`).
            CNTV_CTL: Ctl = 0x3c, unordered;
        }
    }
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
        let hit = hw::regmap::lookup(frame::CNTBASE, 0x3c).unwrap();
        assert_eq!((hit.reg.name, frame::CNTBASE.len()), ("CNTV_CTL", 11));
    }
}

/// Memory timer control frame. Linux arm_arch_timer.c, CNTCTLBase.
pub mod control {
    hw::regs! {
        /// Control and per-frame permissions. No DMA.
        pub map CNTCTLBASE {
            /// Timer identification, one nibble per frame.
            CNTTIDR: u32 = 0x08, unordered;
            /// Counter and timer read/write access for each frame.
            CNTACR: u32 = 0x40, array(8, 4), unordered;
        }
    }
    /// Read the physical counter.
    pub const CNTACR_RPCT: u32 = 1;
    /// Read the virtual counter.
    pub const CNTACR_RVCT: u32 = 1 << 1;
    /// Read the counter frequency.
    pub const CNTACR_RFRQ: u32 = 1 << 2;
    /// Read the virtual offset.
    pub const CNTACR_RVOFF: u32 = 1 << 3;
    /// Read and write the virtual timer.
    pub const CNTACR_RWVT: u32 = 1 << 4;
    /// Read and write the physical timer.
    pub const CNTACR_RWPT: u32 = 1 << 5;
    /// Timer and counter permissions requested by Linux.
    pub const ACCESS: u32 =
        CNTACR_RPCT | CNTACR_RVCT | CNTACR_RFRQ | CNTACR_RVOFF | CNTACR_RWVT | CNTACR_RWPT;
    /// Number of access control registers.
    pub const FRAMES: usize = 8;
}
