//! Configuration shared by every part of the GIC: the quirk set, the EOI
//! mode, the priority mask, the bounds on Linux's register polls.

use hw::time::{s, us};
use hw::{Bound, Mmio};

use crate::quirks::{Firmware, GICV2_QUIRKS, GICV3_QUIRKS, Quirks, quirks_for};
use crate::regs::{gicc, gicd};
use crate::wire::prio::DEFAULT_PMR_VALUE;

/// Every bounded wait the control path performs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `GICD_CTLR.RWP`/`GICR_CTLR.RWP` to clear (`gic_do_wait_for_rwp`:
    /// `readl_relaxed_poll_timeout_atomic(.., 1, USEC_PER_SEC)`): 1 s,
    /// polled every 1 µs.
    pub rwp: Bound,
    /// `GICR_WAKER.ChildrenAsleep` to follow `ProcessorSleep`
    /// (`gic_enable_redist`: 1 s, polled every 1 µs).
    pub waker: Bound,
}

impl Timeouts {
    /// The Linux-derived values.
    pub const LINUX: Self = Self {
        rwp: Bound::new(s(1), us(1)),
        waker: Bound::new(s(1), us(1)),
    };
}

/// A distributor or redistributor write whose effect the GIC applies
/// asynchronously: until `GICD_CTLR.RWP`/`GICR_CTLR.RWP` clears, the
/// interrupt may still be forwarded. Returned by the sync `mask_nowait`
/// (callable from any context: `&self`, no `hal`); hand it to the same
/// frame's `wait_rwp` where the caller needs the mask to have taken effect
/// (Linux `gic_mask_irq` waits at once). Dropping it is allowed: the
/// write still happens, only the confirmation is skipped.
#[must_use = "the mask has taken effect only once wait_rwp returns"]
#[derive(Debug, PartialEq, Eq)]
pub struct RwpPending {
    _private: (),
}

impl RwpPending {
    #[inline]
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }
}

/// Caller-supplied configuration: what `gic_init_bases` decides from the
/// quirk table, the exception level and firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Workarounds in effect.
    pub quirks: Quirks,
    /// `supports_deactivate_key`: EOI mode 1, where the acknowledge path
    /// drops priority (`ICC_EOIR1_EL1`) and the end of the handler
    /// deactivates (`ICC_DIR_EL1`). Linux turns it off when no EL2 exists
    /// (`!is_hyp_mode_available()`), and on GICv2 also when the CPU
    /// interface region is too small for `GICC_DIR` (`gic_check_eoimode`).
    pub split_eoi: bool,
    /// The priority mask programmed into the CPU interface
    /// (`DEFAULT_PMR_VALUE` = `0xf0` on GICv3, `GICC_INT_PRI_THRESHOLD` =
    /// `0xf0` on GICv2).
    pub pmr: u8,
    /// Bounds on register polls.
    pub timeouts: Timeouts,
}

impl Config {
    /// `gic_init_bases` for a GICv3 whose `GICD_IIDR` reads `iidr`:
    /// `gic_enable_quirks` + `gic_enable_of_quirks` over `fw`, split EOI
    /// when `hyp_mode_available`.
    #[must_use]
    pub fn for_iidr(iidr: u32, fw: &Firmware<'_>, hyp_mode_available: bool) -> Self {
        Self {
            quirks: quirks_for(GICV3_QUIRKS, iidr, fw),
            split_eoi: hyp_mode_available,
            pmr: DEFAULT_PMR_VALUE,
            timeouts: Timeouts::LINUX,
        }
    }

    /// [`for_iidr`](Self::for_iidr) with `GICD_IIDR` read from the
    /// distributor.
    #[must_use]
    pub fn for_regs(dist: &impl Mmio, fw: &Firmware<'_>, hyp_mode_available: bool) -> Self {
        Self::for_iidr(dist.read32(gicd::IIDR.offset), fw, hyp_mode_available)
    }

    /// `gic_of_setup` for a GICv2: `irq-gic.c`'s quirks over `fw`; split
    /// EOI when `hyp_mode_available` and the CPU interface region holds
    /// `GICC_DIR` (`gic_check_eoimode`: at least 8 KiB).
    #[must_use]
    pub fn for_gicv2(fw: &Firmware<'_>, hyp_mode_available: bool, cpu_if_len: usize) -> Self {
        Self {
            quirks: quirks_for(GICV2_QUIRKS, 0, fw),
            split_eoi: hyp_mode_available && cpu_if_len > gicc::DEACTIVATE.offset,
            pmr: gicc::INT_PRI_THRESHOLD as u8,
            timeouts: Timeouts::LINUX,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;

    #[test]
    fn defaults_follow_linux() {
        let c = Config::for_iidr(0x0100_043b, &Firmware::default(), false);
        assert_eq!(c.quirks, Quirks::NONE);
        assert!(!c.split_eoi);
        assert_eq!(c.pmr, 0xf0);
        assert_eq!(c.timeouts, Timeouts::LINUX);
        let m = ArrayMmio::<4>::new();
        m.set_word(8, 0xa000_034c);
        let c = Config::for_regs(&m, &Firmware::default(), true);
        assert_eq!(c.quirks, Quirks::CAVIUM_ERRATUM_38539);
        assert!(c.split_eoi);
        assert!(Config::for_gicv2(&Firmware::default(), true, 0x2000).split_eoi);
        assert!(!Config::for_gicv2(&Firmware::default(), true, 0x1000).split_eoi);
        assert!(!Config::for_gicv2(&Firmware::default(), false, 0x2000).split_eoi);
    }
}
