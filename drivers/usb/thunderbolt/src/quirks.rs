//! Which PCI functions are NHIs, and what Linux knows about each
//! (`drivers/thunderbolt/pci.c` `nhi_ids[]`, `nhi_pci_check_quirks()`),
//! resolved once at attach.
//!
//! * [`board_for`]: the `nhi_ids[]` row: which `tb_nhi_ops` the function
//!   gets ([`Ops::Icl`] for Ice Lake and later integrated controllers,
//!   whose firmware must be powered through PCI configuration space).
//! * [`quirks_for`]: the host-interface quirks: every Intel NHI clears
//!   ring interrupt status automatically ([`Quirks::AUTO_CLEAR_INT`]);
//!   Falcon Ridge needs end-to-end flow control on an unused HopID
//!   ([`Quirks::E2E`]).

use hw::pci::vendor::INTEL;
use hw::{PciId, PciKey};

hw::flags! {
    /// Host interface quirks (`nhi.h` `QUIRK_*`).
    pub struct Quirks(u32) {
        /// Reading the notify registers clears ring interrupt status, and
        /// `REG_DMA_MISC_INT_AUTO_CLEAR` is set instead of
        /// `REG_DMA_MISC_DISABLE_AUTO_CLEAR`.
        AUTO_CLEAR_INT = 0, "QUIRK_AUTO_CLEAR_INT";
        /// RX rings with end-to-end flow control send credits to the
        /// reserved HopID 1, and auto-allocated rings start at HopID 2.
        E2E = 1, "QUIRK_E2E";
    }
}

/// The `struct tb_nhi_ops` a function gets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ops {
    /// `pci_nhi_default_ops`.
    Default,
    /// `icl_nhi_ops`: force power and wait for firmware through
    /// `VS_CAP_22`/`VS_CAP_9`, program LTR (`icl_nhi_resume()`).
    Icl,
}

/// One `nhi_ids[]` row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    /// The controller's name (from the `PCI_DEVICE_ID_INTEL_*` define).
    pub name: &'static str,
    /// Its ops.
    pub ops: Ops,
}

/// `PCI_CLASS_SERIAL_USB_USB4`: any USB4 host interface.
pub const PCI_CLASS_SERIAL_USB_USB4: u32 = 0x0c_0340;
/// `PCI_CLASS_SYSTEM_OTHER << 8`: what Thunderbolt 1/2 NHIs report.
pub const PCI_CLASS_SYSTEM_OTHER: u32 = 0x08_8000;

const fn row(name: &'static str, ops: Ops) -> Board {
    Board { name, ops }
}

/// Intel NHIs bound by id (`PCI_VDEVICE(INTEL, ..)`), any class.
const INTEL_IDS: &[(u16, Board)] = &[
    (0x1575, row("ALPINE_RIDGE_2C_NHI", Ops::Default)),
    (0x1577, row("ALPINE_RIDGE_4C_NHI", Ops::Default)),
    (0x15dd, row("ALPINE_RIDGE_USBONLY_NHI", Ops::Default)),
    (0x15bf, row("ALPINE_RIDGE_LP_NHI", Ops::Default)),
    (0x15dc, row("ALPINE_RIDGE_LP_USBONLY_NHI", Ops::Default)),
    (0x15d9, row("ALPINE_RIDGE_C_2C_NHI", Ops::Default)),
    (0x15d2, row("ALPINE_RIDGE_C_4C_NHI", Ops::Default)),
    (0x15de, row("ALPINE_RIDGE_C_USBONLY_NHI", Ops::Default)),
    (0x15e8, row("TITAN_RIDGE_2C_NHI", Ops::Default)),
    (0x15eb, row("TITAN_RIDGE_4C_NHI", Ops::Default)),
    (0x8a17, row("ICL_NHI0", Ops::Icl)),
    (0x8a0d, row("ICL_NHI1", Ops::Icl)),
    (0x9a1b, row("TGL_NHI0", Ops::Icl)),
    (0x9a1d, row("TGL_NHI1", Ops::Icl)),
    (0x9a1f, row("TGL_H_NHI0", Ops::Icl)),
    (0x9a21, row("TGL_H_NHI1", Ops::Icl)),
    (0x463e, row("ADL_NHI0", Ops::Icl)),
    (0x466d, row("ADL_NHI1", Ops::Icl)),
    (0xa73e, row("RPL_NHI0", Ops::Icl)),
    (0xa76d, row("RPL_NHI1", Ops::Icl)),
    (0x7eb2, row("MTL_M_NHI0", Ops::Icl)),
    (0x7ec2, row("MTL_P_NHI0", Ops::Icl)),
    (0x7ec3, row("MTL_P_NHI1", Ops::Icl)),
    (0xa833, row("LNL_NHI0", Ops::Icl)),
    (0xa834, row("LNL_NHI1", Ops::Icl)),
    (0xe333, row("PTL_M_NHI0", Ops::Icl)),
    (0xe334, row("PTL_M_NHI1", Ops::Icl)),
    (0xe433, row("PTL_P_NHI0", Ops::Icl)),
    (0xe434, row("PTL_P_NHI1", Ops::Icl)),
    (0x4d33, row("WCL_NHI0", Ops::Icl)),
    (0x5781, row("BARLOW_RIDGE_HOST_80G_NHI", Ops::Default)),
    (0x5784, row("BARLOW_RIDGE_HOST_40G_NHI", Ops::Default)),
];

/// `PCI_DEVICE_ID_INTEL_LIGHT_RIDGE`.
pub const LIGHT_RIDGE: u16 = 0x1513;
/// `PCI_DEVICE_ID_INTEL_CACTUS_RIDGE_4C`.
pub const CACTUS_RIDGE_4C: u16 = 0x1547;
/// `PCI_DEVICE_ID_INTEL_FALCON_RIDGE_2C_NHI`.
pub const FALCON_RIDGE_2C_NHI: u16 = 0x156a;
/// `PCI_DEVICE_ID_INTEL_FALCON_RIDGE_4C_NHI`.
pub const FALCON_RIDGE_4C_NHI: u16 = 0x156c;

/// The `nhi_ids[]` row that binds `key`, or `None` if Linux would not
/// bind it.
///
/// * Light Ridge and Cactus Ridge 4C: class "system other" and only
///   with subsystem 2222:1111 (Apple's; "Thunderbolt 1 ... cannot be
///   used on non-Apple hardware").
/// * Falcon Ridge 2C/4C: class "system other", any subsystem.
/// * The Intel ids above, any class.
/// * Any function of class `PCI_CLASS_SERIAL_USB_USB4`, any vendor.
#[must_use]
pub fn board_for(key: PciKey) -> Option<Board> {
    let PciId { vendor, device } = key.id;
    if vendor == INTEL {
        match device {
            LIGHT_RIDGE | CACTUS_RIDGE_4C => {
                if key.class == PCI_CLASS_SYSTEM_OTHER
                    && key.subsystem == PciId::new(0x2222, 0x1111)
                {
                    let name = if device == LIGHT_RIDGE {
                        "LIGHT_RIDGE"
                    } else {
                        "CACTUS_RIDGE_4C"
                    };
                    return Some(row(name, Ops::Default));
                }
            }
            FALCON_RIDGE_2C_NHI | FALCON_RIDGE_4C_NHI => {
                if key.class == PCI_CLASS_SYSTEM_OTHER {
                    let name = if device == FALCON_RIDGE_2C_NHI {
                        "FALCON_RIDGE_2C_NHI"
                    } else {
                        "FALCON_RIDGE_4C_NHI"
                    };
                    return Some(row(name, Ops::Default));
                }
            }
            _ => {
                if let Some((_, b)) = INTEL_IDS.iter().find(|(d, _)| *d == device) {
                    return Some(*b);
                }
            }
        }
    }
    (key.class == PCI_CLASS_SERIAL_USB_USB4).then_some(row("USB4", Ops::Default))
}

/// `nhi_pci_check_quirks()`: every Intel NHI auto-clears ("Intel
/// hardware supports auto clear of the interrupt status register right
/// after interrupt is being issued"); Falcon Ridge also needs E2E
/// ("Falcon Ridge controller needs the end-to-end flow control
/// workaround to avoid losing Rx packets when RING_FLAG_E2E is set").
#[must_use]
pub fn quirks_for(id: PciId) -> Quirks {
    if id.vendor != INTEL {
        return Quirks::NONE;
    }
    let mut q = Quirks::AUTO_CLEAR_INT;
    if matches!(id.device, FALCON_RIDGE_2C_NHI | FALCON_RIDGE_4C_NHI) {
        q |= Quirks::E2E;
    }
    q
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_table() {
        let icl = PciKey::new(PciId::new(INTEL, 0x8a17));
        assert_eq!(board_for(icl).unwrap().ops, Ops::Icl);
        assert_eq!(quirks_for(icl.id), Quirks::AUTO_CLEAR_INT);
        let fr = PciKey {
            class: PCI_CLASS_SYSTEM_OTHER,
            ..PciKey::new(PciId::new(INTEL, FALCON_RIDGE_4C_NHI))
        };
        assert_eq!(board_for(fr).unwrap().name, "FALCON_RIDGE_4C_NHI");
        assert!(quirks_for(fr.id).contains(Quirks::E2E));
        // Light Ridge only on Apple's subsystem.
        let lr = PciKey {
            class: PCI_CLASS_SYSTEM_OTHER,
            ..PciKey::new(PciId::new(INTEL, LIGHT_RIDGE))
        };
        assert_eq!(board_for(lr), None);
        assert!(board_for(lr.with_subsystem(PciId::new(0x2222, 0x1111))).is_some());
        // Any USB4 host, any vendor; nothing else.
        let amd = PciKey {
            class: PCI_CLASS_SERIAL_USB_USB4,
            ..PciKey::new(PciId::new(0x1022, 0x1668))
        };
        assert_eq!(board_for(amd).unwrap().ops, Ops::Default);
        assert_eq!(quirks_for(amd.id), Quirks::NONE);
        assert_eq!(board_for(PciKey::new(PciId::new(0x1022, 0x1668))), None);
        // Ids are unique.
        for (i, (a, _)) in INTEL_IDS.iter().enumerate() {
            assert!(INTEL_IDS[i + 1..].iter().all(|(b, _)| a != b));
        }
    }
}
