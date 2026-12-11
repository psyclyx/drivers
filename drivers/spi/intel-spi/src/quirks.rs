//! Linux's tables as data: the generations of `enum intel_spi_type`
//! (`include/linux/platform_data/x86/spi-intel.h`) with what
//! `intel_spi_init` derives from each, and `intel_spi_pci_ids[]`
//! (`drivers/spi/spi-intel-pci.c`).
//!
//! Baytrail and Lynx Point are not PCI functions: `lpc_ich` finds the
//! controller behind the LPC bridge and registers
//! `spi-intel-platform`; the caller builds their [`crate::Config`] with
//! [`crate::Config::platform`].

use hw::pci::vendor::INTEL;
use hw::{PciKey, RegMap};

use crate::regs::{self, bxt, cnl, lpt};

/// `enum intel_spi_type`: the register layout generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Kind {
    /// `INTEL_SPI_BYT`: Baytrail.
    Byt,
    /// `INTEL_SPI_LPT`: Lynx Point (and Wildcat Point) PCH.
    Lpt,
    /// `INTEL_SPI_BXT`: Broxton, Apollo Lake, Denverton, Lewisburg ...
    Bxt,
    /// `INTEL_SPI_CNL`: Cannon Lake PCH and later.
    Cnl,
}

/// What `intel_spi_init`'s `switch (ispi->info->type)` sets for a
/// generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// `ispi->pregs`: the protected range registers.
    pub pregs: usize,
    /// `ispi->sregs`: the software sequencer, if any.
    pub sregs: Option<usize>,
    /// `ispi->nregions`.
    pub nregions: usize,
    /// `ispi->pr_num`.
    pub pr_num: usize,
    /// `ispi->swseq_reg`: register commands go through the software
    /// sequencer.
    pub swseq_reg: bool,
    /// The generation has the 64 KiB erase cycle (`erase_64k`, before the
    /// `LVSCC`/`UVSCC` check).
    pub erase_64k: bool,
    /// The register map, for tracing and auditing.
    pub map: RegMap,
}

impl Kind {
    /// The generation's layout.
    #[must_use]
    pub const fn layout(self) -> Layout {
        match self {
            Self::Byt | Self::Lpt => Layout {
                pregs: lpt::PR_BASE,
                sregs: Some(lpt::SREGS),
                nregions: 5,
                pr_num: 5,
                swseq_reg: true,
                erase_64k: false,
                map: lpt::MAP,
            },
            Self::Bxt => Layout {
                pregs: bxt::PR_BASE,
                sregs: Some(bxt::SREGS),
                nregions: regs::FREG_MAX,
                pr_num: 5,
                swseq_reg: false,
                erase_64k: true,
                map: bxt::MAP,
            },
            Self::Cnl => Layout {
                pregs: cnl::PR_BASE,
                sregs: None,
                nregions: 6,
                pr_num: 5,
                swseq_reg: false,
                erase_64k: true,
                map: cnl::MAP,
            },
        }
    }
}

/// `intel_spi_pci_ids[]`: Intel device id → generation (`bxt_info` or
/// `cnl_info`; both set `intel_spi_pci_set_writeable`).
pub const PCI_IDS: &[(u16, Kind)] = &[
    (0x02a4, Kind::Cnl),
    (0x06a4, Kind::Cnl),
    (0x18e0, Kind::Bxt),
    (0x19e0, Kind::Bxt),
    (0x1bca, Kind::Bxt),
    (0x34a4, Kind::Cnl),
    (0x38a4, Kind::Bxt),
    (0x43a4, Kind::Cnl),
    (0x4b24, Kind::Bxt),
    (0x4d23, Kind::Cnl),
    (0x4da4, Kind::Bxt),
    (0x51a4, Kind::Cnl),
    (0x54a4, Kind::Cnl),
    (0x5794, Kind::Cnl),
    (0x5825, Kind::Cnl),
    (0x6e24, Kind::Cnl),
    (0x7723, Kind::Cnl),
    (0x7a24, Kind::Cnl),
    (0x7aa4, Kind::Cnl),
    (0x7e23, Kind::Cnl),
    (0x7f24, Kind::Cnl),
    (0x9d24, Kind::Cnl),
    (0x9da4, Kind::Cnl),
    (0xa0a4, Kind::Cnl),
    (0xa1a4, Kind::Bxt),
    (0xa224, Kind::Bxt),
    (0xa2a4, Kind::Cnl),
    (0xa324, Kind::Cnl),
    (0xa3a4, Kind::Cnl),
    (0xa823, Kind::Cnl),
    (0xd323, Kind::Cnl),
    (0xe323, Kind::Cnl),
    (0xe423, Kind::Cnl),
];

/// The generation Linux binds the PCI function `key` as; `None` if
/// `spi-intel-pci` does not bind it.
#[must_use]
pub fn board_for(key: PciKey) -> Option<Kind> {
    if key.id.vendor != INTEL {
        return None;
    }
    PCI_IDS
        .iter()
        .find(|(d, _)| *d == key.id.device)
        .map(|&(_, k)| k)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::PciId;

    #[test]
    fn rows() {
        assert_eq!(PCI_IDS.len(), 33);
        assert_eq!(
            board_for(PciKey::new(PciId::new(INTEL, 0x18e0))),
            Some(Kind::Bxt)
        );
        assert_eq!(
            board_for(PciKey::new(PciId::new(INTEL, 0x51a4))),
            Some(Kind::Cnl)
        );
        assert_eq!(board_for(PciKey::new(PciId::new(0x1022, 0x51a4))), None);
        assert_eq!(board_for(PciKey::new(PciId::new(INTEL, 0x1234))), None);
        for (i, (a, _)) in PCI_IDS.iter().enumerate() {
            assert!(
                PCI_IDS[i + 1..].iter().all(|(b, _)| a < b),
                "{a:#x} sorted, once"
            );
        }
        assert_eq!(Kind::Cnl.layout().sregs, None);
        assert!(Kind::Lpt.layout().swseq_reg);
    }
}
