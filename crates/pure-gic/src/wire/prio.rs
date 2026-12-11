//! Priorities: Linux's priority constants (`arm-gic-v3-prio.h`), the
//! non-secure view (`__gicv3_prio_to_ns`), the security-state decision of
//! `gic_prio_init`, and the active-priority register count
//! `gic_cpu_sys_reg_init` derives from `ICC_CTLR_EL1.PRIbits`.

use crate::regs::IccCtlr;

/// `GICV3_PRIO_UNMASKED`: the PMR view that lets IRQs and pseudo-NMIs in.
pub const GICV3_PRIO_UNMASKED: u8 = 0xe0;
/// `GICV3_PRIO_IRQ`: the priority of every regular interrupt.
pub const GICV3_PRIO_IRQ: u8 = 0xc0;
/// `GICV3_PRIO_NMI`: the priority of pseudo-NMIs.
pub const GICV3_PRIO_NMI: u8 = 0x80;
/// `DEFAULT_PMR_VALUE`: the `ICC_PMR_EL1` Linux programs without
/// pseudo-NMIs.
pub const DEFAULT_PMR_VALUE: u8 = 0xf0;

/// `__gicv3_prio_to_ns`: the value to program in a (re)distributor so the
/// CPU interface sees `p` when the GIC shifts non-secure priorities.
#[must_use]
pub const fn prio_to_ns(p: u8) -> u8 {
    p << 1
}

/// `__gicv3_ns_to_prio`: what the CPU interface sees for a non-secure
/// (re)distributor priority `ns` with security enabled.
#[must_use]
pub const fn ns_to_prio(ns: u8) -> u8 {
    0x80 | (ns >> 1)
}

/// `gic_get_pribits`: implemented priority bits (`ICC_CTLR_EL1.PRIbits + 1`).
#[must_use]
pub const fn pribits(ctlr: IccCtlr) -> u32 {
    ctlr.get(IccCtlr::PRI_BITS) + 1
}

/// `gic_has_group0`'s probe value: the highest non-zero priority with
/// `pribits` implemented bits (`BIT(8 - pribits)`).
#[must_use]
pub const fn group0_probe(pribits: u32) -> u8 {
    let p = if pribits > 8 { 8 } else { pribits };
    if p == 0 {
        0x80
    } else {
        (1u32 << (8 - p)) as u8
    }
}

/// How many `ICC_AP{0,1}R<n>_EL1` registers `gic_cpu_sys_reg_init` clears
/// for `pribits` implemented priority bits (4 for 7–8, 2 for 6, 1 for 4–5).
#[must_use]
pub const fn ap_regs(pribits: u32) -> u32 {
    match pribits {
        7 | 8 => 4,
        6 => 2,
        4 | 5 => 1,
        _ => 0,
    }
}

/// `REPEAT_BYTE_U32`: a priority in every byte of an `IPRIORITYR` word.
#[must_use]
pub const fn repeat_byte(p: u8) -> u32 {
    u32::from_ne_bytes([p, p, p, p])
}

/// The outcome of `gic_prio_init`: which priorities the (re)distributors
/// are programmed with, given what the CPU interface and distributor say
/// about security.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Priorities {
    /// `dist_prio_irq`.
    pub irq: u8,
    /// `dist_prio_nmi`.
    pub nmi: u8,
    /// `cpus_have_group0`: Group 0 is under the kernel's control
    /// (`SCR_EL3.FIQ` clear or no EL3).
    pub group0: bool,
    /// `cpus_have_security_disabled` (`GICD_CTLR.DS`).
    pub security_disabled: bool,
}

impl Priorities {
    /// `gic_prio_init`: when Group 0 is ours but the GIC has two security
    /// states, the distributor sees non-secure priorities and the values
    /// programmed there are pre-shifted so the PMR comparison matches.
    #[must_use]
    pub const fn new(group0: bool, security_disabled: bool) -> Self {
        let (irq, nmi) = if group0 && !security_disabled {
            (prio_to_ns(GICV3_PRIO_IRQ), prio_to_ns(GICV3_PRIO_NMI))
        } else {
            (GICV3_PRIO_IRQ, GICV3_PRIO_NMI)
        };
        Self {
            irq,
            nmi,
            group0,
            security_disabled,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_constants_and_views() {
        // static_assert(__gicv3_prio_valid_ns(GICV3_PRIO_NMI / _IRQ)).
        assert_eq!(ns_to_prio(prio_to_ns(GICV3_PRIO_NMI)), GICV3_PRIO_NMI);
        assert_eq!(ns_to_prio(prio_to_ns(GICV3_PRIO_IRQ)), GICV3_PRIO_IRQ);
        const { assert!(GICV3_PRIO_NMI < GICV3_PRIO_IRQ && GICV3_PRIO_IRQ < GICV3_PRIO_UNMASKED) };
        assert_eq!(prio_to_ns(0xc0), 0x80);
        assert_eq!(pribits(IccCtlr(0).with(IccCtlr::PRI_BITS, 4)), 5);
        assert_eq!(group0_probe(5), 0x08);
        assert_eq!(group0_probe(8), 0x01);
        assert_eq!(group0_probe(0), 0x80);
        assert_eq!(group0_probe(9), 0x01);
        assert_eq!(
            [
                ap_regs(8),
                ap_regs(7),
                ap_regs(6),
                ap_regs(5),
                ap_regs(4),
                ap_regs(3)
            ],
            [4, 4, 2, 1, 1, 0]
        );
        assert_eq!(repeat_byte(0xa0), 0xa0a0_a0a0);
    }

    #[test]
    fn prio_init_table() {
        // DS=1: unchanged; DS=0, FIQ=1 (no group 0): unchanged; DS=0, FIQ=0: shifted.
        assert_eq!(Priorities::new(true, true).irq, 0xc0);
        assert_eq!(Priorities::new(false, false).irq, 0xc0);
        let p = Priorities::new(true, false);
        assert_eq!((p.irq, p.nmi), (0x80, 0x00));
        assert!(p.group0 && !p.security_disabled);
    }
}
