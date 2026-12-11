//! Small capability decodes: PTM (`pcie/ptm.c`), ACS (`pci.c`:
//! `pci_std_enable_acs()`, `pci_acs_flags_enabled()`, `pci_acs_enabled()`)
//! and ARI (`pci_configure_ari()`, `next_ari_fn()`).

use super::pcie::PortType;
use crate::regs::{
    PCI_ACS_CR, PCI_ACS_EC, PCI_ACS_RR, PCI_ACS_SV, PCI_ACS_TB, PCI_ACS_UF, PCI_ARI_CAP_ACS,
    PCI_ARI_CAP_MFVC, PCI_PTM_CAP_REQ, PCI_PTM_CAP_RES, PCI_PTM_CAP_ROOT, PCI_PTM_CTRL_ENABLE,
    PCI_PTM_CTRL_ROOT, PCI_PTM_GRANULARITY_MASK,
};

// ---------------------------------------------------------------------------
// PTM
// ---------------------------------------------------------------------------

/// `PCI_PTM_CAP` decoded (`pci_ptm_init()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PtmCap {
    /// `PCI_PTM_CAP_REQ`.
    pub requester: bool,
    /// `PCI_PTM_CAP_RES`.
    pub responder: bool,
    /// `PCI_PTM_CAP_ROOT`.
    pub root: bool,
    /// `PCI_PTM_GRANULARITY_MASK`: local clock granularity in ns (0
    /// unknown, 255 means more than 254 ns).
    pub granularity: u8,
}

impl PtmCap {
    /// Decode the capability register.
    #[must_use]
    pub const fn decode(cap: u32) -> Self {
        Self {
            requester: cap & PCI_PTM_CAP_REQ != 0,
            responder: cap & PCI_PTM_CAP_RES != 0,
            root: cap & PCI_PTM_CAP_ROOT != 0,
            granularity: ((cap & PCI_PTM_GRANULARITY_MASK) >> 8) as u8,
        }
    }
}

/// `pci_ptm_init()`'s effective granularity rule: with an upstream PTM
/// time source of `upstream` granularity, "the Effective Granularity is
/// the maximum Local Clock Granularity reported by the PTM Root and all
/// intervening PTM Time Sources", and unknown (0) upstream makes ours
/// unknown. Without an upstream source the local value stands.
#[inline]
#[must_use]
pub const fn effective_granularity(local: u8, upstream: Option<u8>) -> u8 {
    match upstream {
        Some(0) => 0,
        Some(u) if u > local => u,
        _ => local,
    }
}

/// Which role `__pci_enable_ptm()` lets a port of `ty` with `cap` take:
/// `Err(())` is its `-EINVAL`.
#[must_use]
pub const fn ptm_role_allowed(ty: PortType, cap: PtmCap, is_root: bool) -> bool {
    match ty {
        PortType::RootPort => is_root,
        PortType::Upstream => cap.responder,
        PortType::Endpoint | PortType::LegacyEndpoint => cap.requester,
        _ => false,
    }
}

/// `__pci_enable_ptm()`'s new control word: enable, the effective
/// granularity, and root select for the PTM root.
#[must_use]
pub const fn ptm_ctrl_enable(ctrl: u32, granularity: u8, is_root: bool) -> u32 {
    let mut c = ctrl | PCI_PTM_CTRL_ENABLE;
    c = (c & !PCI_PTM_GRANULARITY_MASK) | ((granularity as u32) << 8);
    if is_root {
        c |= PCI_PTM_CTRL_ROOT;
    }
    c
}

/// `__pci_disable_ptm()`'s control word.
#[inline]
#[must_use]
pub const fn ptm_ctrl_disable(ctrl: u32) -> u32 {
    ctrl & !(PCI_PTM_CTRL_ENABLE | PCI_PTM_CTRL_ROOT)
}

// ---------------------------------------------------------------------------
// ACS
// ---------------------------------------------------------------------------

/// `pci_std_enable_acs()`: the control bits the kernel enables by default
/// given the capability word; translation blocking only for external or
/// untrusted devices (or when ATS is disabled).
#[must_use]
pub const fn std_acs_ctrl(cap: u16, ctrl: u16, translation_blocking: bool) -> u16 {
    let mut c = ctrl;
    c |= cap & PCI_ACS_SV;
    c |= cap & PCI_ACS_RR;
    c |= cap & PCI_ACS_CR;
    c |= cap & PCI_ACS_UF;
    if translation_blocking {
        c |= cap & PCI_ACS_TB;
    }
    c
}

/// `pci_acs_flags_enabled()`: are all of `flags` in effect? Features the
/// capability lacks are hard-wired enabled, except egress control.
#[inline]
#[must_use]
pub const fn acs_flags_enabled(cap: u16, ctrl: u16, flags: u16) -> bool {
    let f = flags & (cap | PCI_ACS_EC);
    ctrl & f == f
}

/// `pci_acs_enabled()`'s type rule: whether ACS applies to a port of `ty`
/// at all (`None` means "no ACS capability needed, treat as enabled"),
/// whether it never applies (`Some(false)`), or whether the capability
/// decides (`Some(true)`).
#[must_use]
pub const fn acs_applicability(ty: PortType, multifunction: bool) -> Option<bool> {
    match ty {
        PortType::PcieBridge | PortType::PciBridge | PortType::RcEventCollector => Some(false),
        PortType::Downstream | PortType::RootPort => Some(true),
        PortType::Endpoint
        | PortType::Upstream
        | PortType::LegacyEndpoint
        | PortType::RcEndpoint => {
            if multifunction {
                Some(true)
            } else {
                None
            }
        }
        PortType::Reserved(_) => None,
    }
}

// ---------------------------------------------------------------------------
// ARI
// ---------------------------------------------------------------------------

/// `PCI_ARI_CAP` decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AriCap {
    /// `PCI_ARI_CAP_MFVC`.
    pub mfvc_groups: bool,
    /// `PCI_ARI_CAP_ACS`.
    pub acs_groups: bool,
    /// `PCI_ARI_CAP_NFN`: next function number in the device, 0 at the end.
    pub next_function: u8,
}

impl AriCap {
    /// Decode the capability register.
    #[must_use]
    pub const fn decode(cap: u16) -> Self {
        Self {
            mfvc_groups: cap & PCI_ARI_CAP_MFVC != 0,
            acs_groups: cap & PCI_ARI_CAP_ACS != 0,
            next_function: (cap >> 8) as u8,
        }
    }
}

/// `next_ari_fn()`: with ARI the capability's next-function pointer
/// drives the scan (functions may be 0..=255 and sparse); `None` ends it
/// (a pointer of 0 or one not above the current function).
#[inline]
#[must_use]
pub const fn next_ari_fn(current: u8, next_function: u8) -> Option<u8> {
    if next_function == 0 || next_function <= current {
        None
    } else {
        Some(next_function)
    }
}

/// `next_fn()` without ARI: functions 0..=7, only when the device is
/// multifunction.
#[inline]
#[must_use]
pub const fn next_fn(current: u8, multifunction: bool) -> Option<u8> {
    if current >= 7 || !multifunction {
        None
    } else {
        Some(current + 1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ptm() {
        let c = PtmCap::decode(0x0000_1007);
        assert!(c.requester && c.responder && c.root);
        assert_eq!(c.granularity, 16);
        assert_eq!(effective_granularity(16, None), 16);
        assert_eq!(effective_granularity(16, Some(0)), 0);
        assert_eq!(effective_granularity(16, Some(32)), 32);
        assert_eq!(effective_granularity(16, Some(8)), 16);
        assert!(ptm_role_allowed(PortType::RootPort, c, true));
        assert!(!ptm_role_allowed(PortType::RootPort, c, false));
        assert!(ptm_role_allowed(PortType::Endpoint, c, false));
        assert!(!ptm_role_allowed(PortType::Downstream, c, false));
        assert_eq!(ptm_ctrl_enable(0, 16, true), 0x1003);
        assert_eq!(ptm_ctrl_enable(0xff00, 4, false), 0x0401);
        assert_eq!(ptm_ctrl_disable(0x1003), 0x1000);
    }

    #[test]
    fn acs() {
        let cap = PCI_ACS_SV | PCI_ACS_TB | PCI_ACS_RR | PCI_ACS_CR | PCI_ACS_UF | PCI_ACS_EC;
        assert_eq!(
            std_acs_ctrl(cap, 0, false),
            PCI_ACS_SV | PCI_ACS_RR | PCI_ACS_CR | PCI_ACS_UF
        );
        assert_eq!(std_acs_ctrl(cap, 0, true) & PCI_ACS_TB, PCI_ACS_TB);
        assert_eq!(std_acs_ctrl(PCI_ACS_RR, 0, true), PCI_ACS_RR);
        // Missing from the capability: assumed enabled.
        assert!(acs_flags_enabled(
            PCI_ACS_RR,
            PCI_ACS_RR,
            PCI_ACS_RR | PCI_ACS_CR
        ));
        assert!(!acs_flags_enabled(PCI_ACS_RR, 0, PCI_ACS_RR));
        // Except egress control.
        assert!(!acs_flags_enabled(0, 0, PCI_ACS_EC));
        assert_eq!(acs_applicability(PortType::RootPort, false), Some(true));
        assert_eq!(acs_applicability(PortType::Endpoint, false), None);
        assert_eq!(acs_applicability(PortType::Endpoint, true), Some(true));
        assert_eq!(acs_applicability(PortType::PciBridge, true), Some(false));
    }

    #[test]
    fn ari() {
        let a = AriCap::decode(0x0302);
        assert!(a.acs_groups && !a.mfvc_groups);
        assert_eq!(a.next_function, 3);
        assert_eq!(next_ari_fn(0, 3), Some(3));
        assert_eq!(next_ari_fn(3, 0), None);
        assert_eq!(next_ari_fn(3, 2), None);
        assert_eq!(next_fn(0, true), Some(1));
        assert_eq!(next_fn(0, false), None);
        assert_eq!(next_fn(7, true), None);
    }
}
