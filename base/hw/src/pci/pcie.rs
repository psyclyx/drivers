//! The PCI Express capability, as far as a function driver touches it:
//! Device Control (payload and read-request sizes, relaxed ordering, no
//! snoop) and Link Control (ASPM, clock request).
//!
//! Offsets, field names and bit positions follow
//! `include/uapi/linux/pci_regs.h` (`PCI_EXP_DEVCTL_READRQ` is
//! [`Devctl::READRQ`]). Bus-side logic (MPS policy across a hierarchy,
//! ASPM across a link, the rules for registers a v1 capability lacks)
//! belongs to `subsys/pci`.
//!
//! ```
//! use hw::pci::pcie::{Devctl, mps_bytes, readrq_code};
//!
//! // pcie_set_readrq(pdev, 4096)
//! let ctl = Devctl(0x2810).with(Devctl::READRQ, u16::from(readrq_code(4096).unwrap()));
//! assert_eq!(mps_bytes(ctl.get(Devctl::READRQ) as u8), 4096);
//! ```

use super::{Capability, PCI_CAP_ID_EXP, PciConfig};

/// `PCI_EXP_FLAGS`: capability version and device/port type.
pub const PCI_EXP_FLAGS: u16 = 0x02;
/// `PCI_EXP_DEVCAP`: Device Capabilities.
pub const PCI_EXP_DEVCAP: u16 = 0x04;
/// `PCI_EXP_DEVCTL`: Device Control ([`Devctl`]).
pub const PCI_EXP_DEVCTL: u16 = 0x08;
/// `PCI_EXP_DEVSTA`: Device Status.
pub const PCI_EXP_DEVSTA: u16 = 0x0a;
/// `PCI_EXP_LNKCAP`: Link Capabilities.
pub const PCI_EXP_LNKCAP: u16 = 0x0c;
/// `PCI_EXP_LNKCTL`: Link Control ([`Lnkctl`]).
pub const PCI_EXP_LNKCTL: u16 = 0x10;
/// `PCI_EXP_LNKSTA`: Link Status.
pub const PCI_EXP_LNKSTA: u16 = 0x12;
/// `PCI_EXP_DEVCAP2`: Device Capabilities 2.
pub const PCI_EXP_DEVCAP2: u16 = 0x24;
/// `PCI_EXP_DEVCTL2`: Device Control 2.
pub const PCI_EXP_DEVCTL2: u16 = 0x28;

crate::bitfield! {
    /// `PCI_EXP_DEVCTL`: Device Control.
    pub struct Devctl(u16) {
        /// `PCI_EXP_DEVCTL_CERE`: correctable error reporting.
        CERE: [0],
        /// `PCI_EXP_DEVCTL_NFERE`: non-fatal error reporting.
        NFERE: [1],
        /// `PCI_EXP_DEVCTL_FERE`: fatal error reporting.
        FERE: [2],
        /// `PCI_EXP_DEVCTL_URRE`: unsupported request reporting.
        URRE: [3],
        /// `PCI_EXP_DEVCTL_RELAX_EN`: relaxed ordering.
        RELAX_EN: [4],
        /// `PCI_EXP_DEVCTL_PAYLOAD`: Max_Payload_Size code ([`mps_bytes`]).
        PAYLOAD: [5..8],
        /// `PCI_EXP_DEVCTL_EXT_TAG`: extended tag field.
        EXT_TAG: [8],
        /// `PCI_EXP_DEVCTL_PHANTOM`: phantom functions.
        PHANTOM: [9],
        /// `PCI_EXP_DEVCTL_AUX_PME`: auxiliary power PM.
        AUX_PME: [10],
        /// `PCI_EXP_DEVCTL_NOSNOOP_EN`: no snoop.
        NOSNOOP_EN: [11],
        /// `PCI_EXP_DEVCTL_READRQ`: Max_Read_Request_Size code ([`mps_bytes`]).
        READRQ: [12..15],
        /// `PCI_EXP_DEVCTL_BCR_FLR`: bridge configuration retry / function
        /// level reset.
        BCR_FLR: [15],
    }
}

crate::bitfield! {
    /// `PCI_EXP_LNKCTL`: Link Control.
    pub struct Lnkctl(u16) {
        /// `PCI_EXP_LNKCTL_ASPMC`: ASPM control (bit 0 L0s, bit 1 L1).
        ASPMC: [0..2],
        /// `PCI_EXP_LNKCTL_RCB`: read completion boundary.
        RCB: [3],
        /// `PCI_EXP_LNKCTL_LD`: link disable.
        LD: [4],
        /// `PCI_EXP_LNKCTL_RL`: retrain link.
        RL: [5],
        /// `PCI_EXP_LNKCTL_CCC`: common clock configuration.
        CCC: [6],
        /// `PCI_EXP_LNKCTL_ES`: extended synch.
        ES: [7],
        /// `PCI_EXP_LNKCTL_CLKREQ_EN`: enable clock request.
        CLKREQ_EN: [8],
        /// `PCI_EXP_LNKCTL_HAWD`: hardware autonomous width disable.
        HAWD: [9],
        /// `PCI_EXP_LNKCTL_LBMIE`: link bandwidth management interrupt.
        LBMIE: [10],
        /// `PCI_EXP_LNKCTL_LABIE`: link autonomous bandwidth interrupt.
        LABIE: [11],
    }
}

/// `128 << code`: the bytes a 3-bit payload or read-request size code
/// denotes.
#[inline]
#[must_use]
pub const fn mps_bytes(code: u8) -> u32 {
    128 << (code & 7)
}

/// The Max_Payload_Size code for `bytes` (`pcie_set_mps()`'s validation:
/// a power of two in `128..=4096`; the code is `ffs(bytes) - 8`).
#[inline]
#[must_use]
pub const fn mps_code(bytes: u32) -> Option<u8> {
    if bytes < 128 || bytes > 4096 || !bytes.is_power_of_two() {
        return None;
    }
    Some((bytes.trailing_zeros() - 7) as u8)
}

/// The Max_Read_Request_Size code for `bytes` (`pcie_set_readrq()`): the
/// same encoding as [`mps_code`].
#[inline]
#[must_use]
pub const fn readrq_code(bytes: u32) -> Option<u8> {
    mps_code(bytes)
}

/// A function's PCI Express capability (`dev->pcie_cap`).
///
/// Plain reads and writes of its registers; unlike `subsys/pci`'s handle it
/// does not apply `pcie_capability_read_word()`'s rules for registers a v1
/// capability or a port type lacks, which do not arise for the Device and
/// Link Control of an endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExpCap {
    /// Offset of the capability in configuration space.
    pub offset: u8,
}

impl ExpCap {
    /// `pci_find_capability(dev, PCI_CAP_ID_EXP)`.
    #[inline]
    pub fn find<C: PciConfig + ?Sized>(cfg: &C) -> Option<Self> {
        cfg.find_capability(PCI_CAP_ID_EXP).map(Self::from)
    }
    /// The 16-bit register at `reg` (a `PCI_EXP_*` offset).
    #[inline]
    pub fn read16<C: PciConfig + ?Sized>(self, cfg: &C, reg: u16) -> u16 {
        cfg.read16(u16::from(self.offset) + reg)
    }
    /// Write the 16-bit register at `reg`.
    #[inline]
    pub fn write16<C: PciConfig + ?Sized>(self, cfg: &C, reg: u16, v: u16) {
        cfg.write16(u16::from(self.offset) + reg, v);
    }
    /// The 32-bit register at `reg`.
    #[inline]
    pub fn read32<C: PciConfig + ?Sized>(self, cfg: &C, reg: u16) -> u32 {
        cfg.read32(u16::from(self.offset) + reg)
    }
    /// Device Control.
    #[inline]
    pub fn devctl<C: PciConfig + ?Sized>(self, cfg: &C) -> Devctl {
        Devctl(self.read16(cfg, PCI_EXP_DEVCTL))
    }
    /// Read-modify-write Device Control (`pcie_capability_clear_and_set_word`,
    /// which always writes).
    #[inline]
    pub fn modify_devctl<C: PciConfig + ?Sized>(self, cfg: &C, f: impl FnOnce(Devctl) -> Devctl) {
        let v = f(self.devctl(cfg));
        self.write16(cfg, PCI_EXP_DEVCTL, v.0);
    }
    /// Link Control.
    #[inline]
    pub fn lnkctl<C: PciConfig + ?Sized>(self, cfg: &C) -> Lnkctl {
        Lnkctl(self.read16(cfg, PCI_EXP_LNKCTL))
    }
    /// Read-modify-write Link Control (always writes).
    #[inline]
    pub fn modify_lnkctl<C: PciConfig + ?Sized>(self, cfg: &C, f: impl FnOnce(Lnkctl) -> Lnkctl) {
        let v = f(self.lnkctl(cfg));
        self.write16(cfg, PCI_EXP_LNKCTL, v.0);
    }
}

impl From<Capability> for ExpCap {
    #[inline]
    fn from(c: Capability) -> Self {
        Self { offset: c.offset }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bits::Field;
    use core::cell::RefCell;
    use proptest::prelude::*;

    #[test]
    fn field_positions_match_pci_regs_h() {
        let mask = |f: Field<u16>| f.mask();
        assert_eq!(mask(Devctl::PAYLOAD), 0x00e0);
        assert_eq!(mask(Devctl::READRQ), 0x7000);
        assert_eq!(mask(Devctl::NOSNOOP_EN), 0x0800);
        assert_eq!(mask(Devctl::BCR_FLR), 0x8000);
        assert_eq!(mask(Lnkctl::ASPMC), 0x0003);
        assert_eq!(mask(Lnkctl::CLKREQ_EN), 0x0100);
        assert_eq!(mask(Lnkctl::LABIE), 0x0800);
    }

    #[test]
    fn readrq_codes() {
        assert_eq!(readrq_code(128), Some(0));
        assert_eq!(readrq_code(512), Some(2));
        assert_eq!(readrq_code(4096), Some(5));
        assert_eq!(readrq_code(4000), None);
        assert_eq!(readrq_code(64), None);
        assert_eq!(readrq_code(8192), None);
    }

    proptest! {
        #[test]
        fn codes_roundtrip(code in 0u8..=5) {
            prop_assert_eq!(mps_code(mps_bytes(code)), Some(code));
        }
        #[test]
        fn only_powers_of_two_in_range_encode(bytes: u32) {
            let ok = (128..=4096).contains(&bytes) && bytes.is_power_of_two();
            prop_assert_eq!(mps_code(bytes).is_some(), ok);
        }
    }

    struct Space(RefCell<[u32; 64]>);
    impl PciConfig for Space {
        fn read32(&self, o: u16) -> u32 {
            self.0.borrow()[usize::from(o / 4)]
        }
        fn write32(&self, o: u16, v: u32) {
            self.0.borrow_mut()[usize::from(o / 4)] = v;
        }
    }

    #[test]
    fn find_and_modify() {
        let s = Space(RefCell::new([0; 64]));
        s.write16(crate::pci::PCI_STATUS, crate::pci::PCI_STATUS_CAP_LIST);
        s.write8(crate::pci::PCI_CAPABILITY_LIST, 0x40);
        s.write8(0x40, PCI_CAP_ID_EXP);
        s.write16(0x40 + PCI_EXP_LNKCTL, 0x0042);
        let cap = ExpCap::find(&s).unwrap();
        assert_eq!(cap.offset, 0x40);
        cap.modify_lnkctl(&s, |l| l.with(Lnkctl::CLKREQ_EN, 1));
        assert_eq!(cap.lnkctl(&s).0, 0x0142);
        cap.modify_devctl(&s, |d| d.with(Devctl::READRQ, 5));
        assert_eq!(s.read16(0x40 + PCI_EXP_DEVCTL), 0x5000);
    }
}
