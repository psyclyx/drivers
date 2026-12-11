//! Per-function quirks (`drivers/pci/quirks.c`), as a flag set keyed on
//! [`PciId`]: the `PCI_DEV_FLAGS_*` bits of `enum pci_dev_flags` at
//! Linux's bit numbers, plus the `struct pci_dev` one-bit fields this crate
//! acts on (`mmio_always_on`, `io_window_1k`) above them.
//!
//! [`pci_quirks`] is the id table; [`quirks_for`] adds what Linux keys on
//! the class code ([`CLASS_QUIRKS`]); [`function_quirks`] adds the one
//! fixup keyed on a configuration register, so the enumerator calls it
//! once per function.

use hw::{PciConfig, PciId, PciKey};

use crate::regs::PCI_CLASS_BRIDGE_HOST;

hw::flags! {
    /// What `quirks.c` sets on a function, bit-compatible with Linux's
    /// `enum pci_dev_flags` below bit 16.
    pub struct Quirks(u32) {
        /// INTx disable does not stop MSI-capable devices raising INTx.
        MSI_INTX_DISABLE_BUG = 0, "PCI_DEV_FLAGS_MSI_INTX_DISABLE_BUG";
        /// Never put the function in D3.
        NO_D3 = 1, "PCI_DEV_FLAGS_NO_D3";
        /// A secondary bus reset of the bridge above hangs or breaks the
        /// function (`quirk_no_bus_reset()`).
        NO_BUS_RESET = 6, "PCI_DEV_FLAGS_NO_BUS_RESET";
        /// D3hot→D0 does not reset the function usefully (`quirk_no_pm_reset()`).
        NO_PM_RESET = 7, "PCI_DEV_FLAGS_NO_PM_RESET";
        /// FLR is advertised but broken (`quirk_no_flr()`).
        NO_FLR_RESET = 10, "PCI_DEV_FLAGS_NO_FLR_RESET";
        /// Memory decoding may not be turned off, not even to size BARs
        /// (`quirk_mmio_always_on()`: host bridges).
        MMIO_ALWAYS_ON = 16, "dev->mmio_always_on";
        /// The bridge's I/O window has 1 KiB granularity
        /// (`quirk_p64h2_1k_io()`).
        IO_WINDOW_1K = 17, "dev->io_window_1k";
    }
}

use hw::pci::vendor::{AMD, ASMEDIA, ATI, CAVIUM, INTEL, MELLANOX, NVIDIA, QCOM, TI};

/// `PCI_VENDOR_ID_ATHEROS` (not in `hw::pci::vendor`).
const ATHEROS: u16 = 0x168c;
/// `PCI_VENDOR_ID_MEDIATEK` (not in `hw::pci::vendor`).
const MEDIATEK: u16 = 0x14c3;

const fn q(vendor: u16, device: u16, f: Quirks) -> (PciId, Quirks) {
    (PciId::new(vendor, device), f)
}

/// The id-keyed rows of `quirks.c` this crate acts on.
pub const PCI_QUIRKS: &[(PciId, Quirks)] = &[
    // quirk_no_flr()
    q(AMD, 0x1487, Quirks::NO_FLR_RESET),
    q(AMD, 0x148c, Quirks::NO_FLR_RESET),
    q(AMD, 0x149c, Quirks::NO_FLR_RESET),
    q(AMD, 0x7901, Quirks::NO_FLR_RESET),
    q(AMD, 0x1502, Quirks::NO_FLR_RESET),
    q(AMD, 0x17f0, Quirks::NO_FLR_RESET),
    q(INTEL, 0x1502, Quirks::NO_FLR_RESET),
    q(INTEL, 0x1503, Quirks::NO_FLR_RESET),
    q(MEDIATEK, 0x0616, Quirks::NO_FLR_RESET),
    q(MEDIATEK, 0x7925, Quirks::NO_FLR_RESET),
    // quirk_no_bus_reset() (Intel 0x4905 has both)
    q(
        INTEL,
        0x4905,
        Quirks(Quirks::NO_FLR_RESET.0 | Quirks::NO_BUS_RESET.0),
    ),
    q(NVIDIA, 0x22ce, Quirks::NO_BUS_RESET),
    q(NVIDIA, 0x22d0, Quirks::NO_BUS_RESET),
    q(ATHEROS, 0x0030, Quirks::NO_BUS_RESET),
    q(ATHEROS, 0x0032, Quirks::NO_BUS_RESET),
    q(ATHEROS, 0x003c, Quirks::NO_BUS_RESET),
    q(ATHEROS, 0x0033, Quirks::NO_BUS_RESET),
    q(ATHEROS, 0x0034, Quirks::NO_BUS_RESET),
    q(ATHEROS, 0x003e, Quirks::NO_BUS_RESET),
    q(QCOM, 0x1103, Quirks::NO_BUS_RESET),
    q(QCOM, 0x1107, Quirks::NO_BUS_RESET),
    q(QCOM, 0x0308, Quirks::NO_BUS_RESET),
    q(CAVIUM, 0xa100, Quirks::NO_BUS_RESET),
    q(TI, 0xb005, Quirks::NO_BUS_RESET),
    q(ASMEDIA, 0x1164, Quirks::NO_BUS_RESET),
    // quirk_no_pm_reset()
    q(MELLANOX, 0xcb84, Quirks::NO_PM_RESET),
    q(MELLANOX, 0xcf6c, Quirks::NO_PM_RESET),
    q(MELLANOX, 0xcf70, Quirks::NO_PM_RESET),
    q(MELLANOX, 0xcf80, Quirks::NO_PM_RESET),
];

/// The id table's row for `id` ([`Quirks::NONE`] if none).
#[must_use]
pub fn pci_quirks(id: PciId) -> Quirks {
    PCI_QUIRKS
        .iter()
        .find(|(k, _)| *k == id)
        .map_or(Quirks::NONE, |(_, f)| *f)
}

/// `PCI_CLASS_DISPLAY_VGA`.
const PCI_CLASS_DISPLAY_VGA: u16 = 0x0300;

/// The class-keyed fixups: `(vendor, 16-bit class, flags)`, any vendor
/// when `None`.
pub const CLASS_QUIRKS: &[(Option<u16>, u16, Quirks)] = &[
    // quirk_mmio_always_on(): DECLARE_PCI_FIXUP_CLASS_EARLY(PCI_ANY_ID, ..,
    // PCI_CLASS_BRIDGE_HOST, ..)
    (None, PCI_CLASS_BRIDGE_HOST, Quirks::MMIO_ALWAYS_ON),
    // quirk_no_pm_reset(): DECLARE_PCI_FIXUP_CLASS_HEADER(PCI_VENDOR_ID_ATI,
    // PCI_ANY_ID, PCI_CLASS_DISPLAY_VGA, ..)
    (Some(ATI), PCI_CLASS_DISPLAY_VGA, Quirks::NO_PM_RESET),
];

/// What Linux's id- and class-keyed fixups set for `key` (the id
/// table, then [`CLASS_QUIRKS`]).
#[must_use]
pub fn quirks_for(key: PciKey) -> Quirks {
    let class16 = (key.class >> 8) as u16;
    CLASS_QUIRKS
        .iter()
        .filter(|(v, c, _)| *c == class16 && v.is_none_or(|v| v == key.id.vendor))
        .fold(pci_quirks(key.id), |q, (_, _, f)| q.with(*f))
}

/// Intel P64H2 (`quirk_p64h2_1k_io()`).
const P64H2: PciId = PciId::new(INTEL, 0x1460);
/// The P64H2 register and bit enabling 1 KiB I/O granularity.
const P64H2_EN1K: (u16, u16) = (0x40, 0x0200);

/// Everything Linux's fixups set for the function behind `cfg`: its
/// [`PciKey`] through [`quirks_for`], plus the one fixup keyed on a
/// configuration register (`quirk_p64h2_1k_io()`). The enumerator calls
/// it once per function; the result is never changed afterwards.
pub fn function_quirks<C: PciConfig + ?Sized>(cfg: &C) -> Quirks {
    let key = PciKey::new(PciId::read_from(cfg)).with_class(PciId::read_class_from(cfg));
    let io_1k = key.id == P64H2 && cfg.read16(P64H2_EN1K.0) & P64H2_EN1K.1 != 0;
    quirks_for(key).with(if io_1k {
        Quirks::IO_WINDOW_1K
    } else {
        Quirks::NONE
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;

    #[test]
    fn table_and_class_quirks() {
        assert_eq!(pci_quirks(PciId::new(0x1022, 0x1487)), Quirks::NO_FLR_RESET);
        assert!(pci_quirks(PciId::new(0x8086, 0x4905)).contains(Quirks::NO_BUS_RESET));
        assert_eq!(pci_quirks(PciId::new(0x1b36, 0x000c)), Quirks::NONE);
        // Ids are unique in the table.
        for (i, (a, _)) in PCI_QUIRKS.iter().enumerate() {
            assert!(PCI_QUIRKS[i + 1..].iter().all(|(b, _)| a != b), "{a:?}");
        }
        let vga = PciKey::new(PciId::new(ATI, 0x6810)).with_class(0x03_0000);
        assert_eq!(quirks_for(vga), Quirks::NO_PM_RESET);
        let c = ArrayMmio::<64>::new();
        PciConfig::write32(&c, 0, 0x29c0_8086);
        PciConfig::write32(&c, 8, 0x0600_0000);
        assert_eq!(function_quirks(&c), Quirks::MMIO_ALWAYS_ON);
        PciConfig::write32(&c, 0, 0x1460_8086);
        PciConfig::write32(&c, 8, 0x0604_0000);
        assert_eq!(function_quirks(&c), Quirks::NONE);
        PciConfig::write16(&c, 0x40, 0x0200);
        assert_eq!(function_quirks(&c), Quirks::IO_WINDOW_1K);
        PciConfig::write32(&c, 0, 0x6810_1002);
        PciConfig::write32(&c, 8, 0x0300_0000);
        assert_eq!(function_quirks(&c), Quirks::NO_PM_RESET);
    }
}
