//! Linux's device table as data: `mpt3sas_pci_table[]`, the MPI version
//! class of `_scsih_determine_hba_mpi_version()` and the per-id flags
//! `_scsih_probe()` sets (`is_warpdrive`, `is_mcpu_endpoint`,
//! `is_gen35_ioc`, `is_aero_ioc`, `combined_reply_queue`).

use hw::{PciId, PciKey};

/// `MPI2_MFGPAGE_VENDORID_LSI`.
pub const VENDOR_LSI: u16 = 0x1000;
/// `MPI2_MFGPAGE_VENDORID_ATTO`.
pub const VENDOR_ATTO: u16 = 0x117c;

/// Device ids (`mpi/mpi2_cnfg.h`).
pub mod id {
    /// `MPI2_MFGPAGE_DEVID_SAS2004` (Spitfire).
    pub const SAS2004: u16 = 0x0070;
    /// `MPI2_MFGPAGE_DEVID_SAS2008` (Falcon).
    pub const SAS2008: u16 = 0x0072;
    /// `MPI2_MFGPAGE_DEVID_SAS2108_1` (Liberator).
    pub const SAS2108_1: u16 = 0x0074;
    /// `MPI2_MFGPAGE_DEVID_SAS2108_2`.
    pub const SAS2108_2: u16 = 0x0076;
    /// `MPI2_MFGPAGE_DEVID_SAS2108_3`.
    pub const SAS2108_3: u16 = 0x0077;
    /// `MPI2_MFGPAGE_DEVID_SAS2116_1` (Meteor).
    pub const SAS2116_1: u16 = 0x0064;
    /// `MPI2_MFGPAGE_DEVID_SAS2116_2`.
    pub const SAS2116_2: u16 = 0x0065;
    /// `MPI2_MFGPAGE_DEVID_SSS6200` (WarpDrive).
    pub const SSS6200: u16 = 0x007e;
    /// `MPI2_MFGPAGE_DEVID_SAS2208_1`..`_6` (Thunderbolt).
    pub const SAS2208: [u16; 6] = [0x0080, 0x0081, 0x0082, 0x0083, 0x0084, 0x0085];
    /// `MPI2_MFGPAGE_DEVID_SAS2308_1` (Mustang).
    pub const SAS2308_1: u16 = 0x0086;
    /// `MPI2_MFGPAGE_DEVID_SAS2308_2`.
    pub const SAS2308_2: u16 = 0x0087;
    /// `MPI2_MFGPAGE_DEVID_SAS2308_3`.
    pub const SAS2308_3: u16 = 0x006e;
    /// `MPI2_MFGPAGE_DEVID_SWITCH_MPI_EP`.
    pub const SWITCH_MPI_EP: u16 = 0x02b0;
    /// `MPI2_MFGPAGE_DEVID_SWITCH_MPI_EP_1`.
    pub const SWITCH_MPI_EP_1: u16 = 0x02b1;
    /// `MPI25_MFGPAGE_DEVID_SAS3004` (Fury).
    pub const SAS3004: u16 = 0x0096;
    /// `MPI25_MFGPAGE_DEVID_SAS3008`.
    pub const SAS3008: u16 = 0x0097;
    /// `MPI25_MFGPAGE_DEVID_SAS3108_1` (Invader).
    pub const SAS3108_1: u16 = 0x0090;
    /// `MPI25_MFGPAGE_DEVID_SAS3108_2`.
    pub const SAS3108_2: u16 = 0x0091;
    /// `MPI25_MFGPAGE_DEVID_SAS3108_5`.
    pub const SAS3108_5: u16 = 0x0094;
    /// `MPI25_MFGPAGE_DEVID_SAS3108_6`.
    pub const SAS3108_6: u16 = 0x0095;
    /// `MPI26_MFGPAGE_DEVID_SAS3216` (Cutlass).
    pub const SAS3216: u16 = 0x00c9;
    /// `MPI26_MFGPAGE_DEVID_SAS3224`.
    pub const SAS3224: u16 = 0x00c4;
    /// `MPI26_MFGPAGE_DEVID_SAS3316_1`..`_4` (Intruder).
    pub const SAS3316: [u16; 4] = [0x00c5, 0x00c6, 0x00c7, 0x00c8];
    /// `MPI26_MFGPAGE_DEVID_SAS3324_1`..`_4`.
    pub const SAS3324: [u16; 4] = [0x00c0, 0x00c1, 0x00c2, 0x00c3];
    /// `MPI26_MFGPAGE_DEVID_SAS3508` (Ventura).
    pub const SAS3508: u16 = 0x00ad;
    /// `MPI26_MFGPAGE_DEVID_SAS3508_1`.
    pub const SAS3508_1: u16 = 0x00ae;
    /// `MPI26_MFGPAGE_DEVID_SAS3408`.
    pub const SAS3408: u16 = 0x00af;
    /// `MPI26_MFGPAGE_DEVID_SAS3516`.
    pub const SAS3516: u16 = 0x00aa;
    /// `MPI26_MFGPAGE_DEVID_SAS3516_1`.
    pub const SAS3516_1: u16 = 0x00ab;
    /// `MPI26_MFGPAGE_DEVID_SAS3416`.
    pub const SAS3416: u16 = 0x00ac;
    /// `MPI26_MFGPAGE_DEVID_SAS3616` (Mercator).
    pub const SAS3616: u16 = 0x00d1;
    /// `MPI26_ATLAS_PCIe_SWITCH_DEVID`.
    pub const ATLAS_PCIE_SWITCH: u16 = 0x00b2;
    /// `MPI26_MFGPAGE_DEVID_INVALID0_3916` (Aero, invalid).
    pub const INVALID0_3916: u16 = 0x00e0;
    /// `MPI26_MFGPAGE_DEVID_CFG_SEC_3916` (Aero, configurable secure).
    pub const CFG_SEC_3916: u16 = 0x00e1;
    /// `MPI26_MFGPAGE_DEVID_HARD_SEC_3916` (Aero, hard secure).
    pub const HARD_SEC_3916: u16 = 0x00e2;
    /// `MPI26_MFGPAGE_DEVID_INVALID1_3916` (Aero, tampered).
    pub const INVALID1_3916: u16 = 0x00e3;
    /// `MPI26_MFGPAGE_DEVID_INVALID0_3816` (Sea, invalid).
    pub const INVALID0_3816: u16 = 0x00e4;
    /// `MPI26_MFGPAGE_DEVID_CFG_SEC_3816` (Sea, configurable secure).
    pub const CFG_SEC_3816: u16 = 0x00e5;
    /// `MPI26_MFGPAGE_DEVID_HARD_SEC_3816` (Sea, hard secure).
    pub const HARD_SEC_3816: u16 = 0x00e6;
    /// `MPI26_MFGPAGE_DEVID_INVALID1_3816` (Sea, tampered).
    pub const INVALID1_3816: u16 = 0x00e7;
}

/// `SAS3_PCI_DEVICE_C0_REVISION`: SAS3 parts from C0 on have the
/// supplemental reply post host index registers.
pub const SAS3_PCI_DEVICE_C0_REVISION: u8 = 0x02;

/// The MPI version class a device belongs to
/// (`_scsih_determine_hba_mpi_version()`, `hba_mpi_version_belonged`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum MpiVersion {
    /// `MPI2_VERSION` (0x0200): SAS 2.0 (`mpt2sas`): MPI SGLs.
    Mpi2,
    /// `MPI25_VERSION` (0x0205): SAS3004/3008/3108: IEEE SGLs.
    Mpi25,
    /// `MPI26_VERSION` (0x0206): Cutlass, Intruder, Ventura, Aero, Sea.
    Mpi26,
}

impl MpiVersion {
    /// The `MsgVersion` IOC Init carries.
    #[inline]
    #[must_use]
    pub const fn msg_version(self) -> u16 {
        match self {
            Self::Mpi2 => 0x0200,
            Self::Mpi25 => 0x0205,
            Self::Mpi26 => 0x0206,
        }
    }
    /// SCSI IO SGLs are IEEE (`build_sg_scmd = _base_build_sg_scmd_ieee`)
    /// rather than MPI simple elements.
    #[inline]
    #[must_use]
    pub const fn ieee_sgl(self) -> bool {
        !matches!(self, Self::Mpi2)
    }
}

hw::flags! {
    /// What `_scsih_probe()` decides from the device id and revision.
    pub struct Quirks(u8) {
        /// `ioc->is_warpdrive` (SSS6200): an SSD card whose IR volume is
        /// not exposed; this driver treats it as an HBA.
        WARPDRIVE = 0, "is_warpdrive";
        /// `ioc->is_mcpu_endpoint`: request frames are cloned into BAR0
        /// (`_base_clone_mpi_to_sys_mem()`), which this driver does not do.
        MCPU_ENDPOINT = 1, "is_mcpu_endpoint";
        /// `ioc->is_gen35_ioc`: 16 supplemental reply post host index
        /// registers instead of 12.
        GEN35 = 2, "is_gen35_ioc";
        /// `ioc->is_aero_ioc`: register reads that return zero are
        /// retried (`_base_readl_aero()`, `_base_readl_ext_retry()`).
        AERO = 3, "is_aero_ioc";
        /// `ioc->combined_reply_queue`: SAS3 C0 and later, MPI 2.6:
        /// reply post host indexes of more than 8 (16 on gen3.5) MSI-X
        /// vectors go through the supplemental registers.
        COMBINED_REPLY_QUEUE = 4, "combined_reply_queue";
        /// The id is one of the Aero/Sea "configurable secure" parts
        /// (`dev_info(.., "HBA is in Configurable Secure mode")`).
        CONFIGURABLE_SECURE = 5, "CFG_SEC";
    }
}

/// A `mpt3sas_pci_table[]` row resolved.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    /// The MPI version class.
    pub version: MpiVersion,
    /// Id- and revision-keyed decisions.
    pub quirks: Quirks,
}

impl Board {
    /// Supplemental reply post host index registers (0 when the IOC has
    /// no combined reply queue).
    #[inline]
    #[must_use]
    pub const fn sup_reply_post_registers(&self) -> usize {
        if !self.quirks.contains(Quirks::COMBINED_REPLY_QUEUE) {
            0
        } else if self.quirks.contains(Quirks::GEN35) {
            crate::regs::SUP_REPLY_POST_HOST_INDEX_COUNT_G35
        } else {
            crate::regs::SUP_REPLY_POST_HOST_INDEX_COUNT_G3
        }
    }
    /// MSI-X vectors one combined reply queue register bank covers before
    /// the supplemental registers are needed (`MAX_COMBINED_MSIX_VECTORS`).
    #[inline]
    #[must_use]
    pub const fn max_combined_msix_vectors(&self) -> u16 {
        if self.quirks.contains(Quirks::GEN35) {
            16
        } else {
            8
        }
    }
}

/// `_scsih_determine_hba_mpi_version()` with `_scsih_probe()`'s per-id
/// flags. `None` if Linux would not bind: an id outside
/// `mpt3sas_pci_table[]`, or an Aero/Sea part Linux rejects as invalid or
/// tampered (`return 1` from probe).
#[must_use]
pub fn board_for(key: PciKey) -> Option<Board> {
    let PciId { vendor, device } = key.id;
    if vendor == VENDOR_ATTO {
        // linux: the ATTO ExpressSAS H12xx GT row.
        return (device == id::HARD_SEC_3816).then(|| Board {
            version: MpiVersion::Mpi26,
            quirks: combined(
                MpiVersion::Mpi26,
                key.revision,
                Quirks::GEN35.with(Quirks::AERO),
            ),
        });
    }
    if vendor != VENDOR_LSI {
        return None;
    }
    let version = version_of(device)?;
    let quirks = match device {
        id::SSS6200 => Quirks::WARPDRIVE,
        id::SWITCH_MPI_EP | id::SWITCH_MPI_EP_1 => Quirks::MCPU_ENDPOINT,
        id::SAS3508
        | id::SAS3508_1
        | id::SAS3408
        | id::SAS3516
        | id::SAS3516_1
        | id::SAS3416
        | id::SAS3616
        | id::ATLAS_PCIE_SWITCH => Quirks::GEN35,
        id::INVALID0_3816 | id::INVALID0_3916 | id::INVALID1_3816 | id::INVALID1_3916 => {
            return None;
        }
        id::CFG_SEC_3816 | id::CFG_SEC_3916 => Quirks::GEN35
            .with(Quirks::AERO)
            .with(Quirks::CONFIGURABLE_SECURE),
        id::HARD_SEC_3816 | id::HARD_SEC_3916 => Quirks::GEN35.with(Quirks::AERO),
        _ => Quirks::NONE,
    };
    Some(Board {
        version,
        quirks: combined(version, key.revision, quirks),
    })
}

/// `combined_reply_queue = 1` for MPI 2.5 from C0 and for every MPI 2.6 part.
const fn combined(version: MpiVersion, revision: u8, q: Quirks) -> Quirks {
    let yes = match version {
        MpiVersion::Mpi2 => false,
        MpiVersion::Mpi25 => revision >= SAS3_PCI_DEVICE_C0_REVISION,
        MpiVersion::Mpi26 => true,
    };
    if yes {
        q.with(Quirks::COMBINED_REPLY_QUEUE)
    } else {
        q
    }
}

/// `_scsih_determine_hba_mpi_version()`.
#[must_use]
pub const fn version_of(device: u16) -> Option<MpiVersion> {
    Some(match device {
        id::SSS6200
        | id::SAS2004
        | id::SAS2008
        | id::SAS2108_1
        | id::SAS2108_2
        | id::SAS2108_3
        | id::SAS2116_1
        | id::SAS2116_2
        | 0x0080..=0x0085
        | id::SAS2308_1
        | id::SAS2308_2
        | id::SAS2308_3
        | id::SWITCH_MPI_EP
        | id::SWITCH_MPI_EP_1 => MpiVersion::Mpi2,
        id::SAS3004
        | id::SAS3008
        | id::SAS3108_1
        | id::SAS3108_2
        | id::SAS3108_5
        | id::SAS3108_6 => MpiVersion::Mpi25,
        id::SAS3216
        | id::SAS3224
        | 0x00c5..=0x00c8
        | 0x00c0..=0x00c3
        | id::SAS3508
        | id::SAS3508_1
        | id::SAS3408
        | id::SAS3516
        | id::SAS3516_1
        | id::SAS3416
        | id::SAS3616
        | id::ATLAS_PCIE_SWITCH
        | 0x00e0..=0x00e7 => MpiVersion::Mpi26,
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;

    fn key(dev: u16, rev: u8) -> PciKey {
        PciKey::new(PciId::new(VENDOR_LSI, dev)).with_revision(rev)
    }

    #[test]
    fn table_rows() {
        let b = board_for(key(id::SAS2008, 3)).unwrap();
        assert_eq!(b.version, MpiVersion::Mpi2);
        assert_eq!(b.quirks, Quirks::NONE);
        assert_eq!(b.sup_reply_post_registers(), 0);
        let b = board_for(key(id::SAS3008, 1)).unwrap();
        assert_eq!(b.version, MpiVersion::Mpi25);
        assert!(!b.quirks.contains(Quirks::COMBINED_REPLY_QUEUE));
        let b = board_for(key(id::SAS3008, 2)).unwrap();
        assert!(b.quirks.contains(Quirks::COMBINED_REPLY_QUEUE));
        assert_eq!(b.sup_reply_post_registers(), 12);
        let b = board_for(key(id::SAS3516, 0)).unwrap();
        assert_eq!(b.version, MpiVersion::Mpi26);
        assert!(b.quirks.contains(Quirks::GEN35));
        assert_eq!(b.sup_reply_post_registers(), 16);
        assert_eq!(b.max_combined_msix_vectors(), 16);
        let b = board_for(key(id::HARD_SEC_3916, 0)).unwrap();
        assert!(b.quirks.contains(Quirks::AERO));
        assert!(board_for(key(id::INVALID1_3916, 0)).is_none());
        assert!(
            board_for(key(0x0054, 0)).is_none(),
            "SAS1068 is mptsas (MPI 1.5)"
        );
        assert!(
            board_for(key(0x005b, 0)).is_none(),
            "MegaRAID Fusion is megaraid_sas"
        );
        let atto = PciKey::new(PciId::new(VENDOR_ATTO, id::HARD_SEC_3816));
        assert_eq!(board_for(atto).unwrap().version, MpiVersion::Mpi26);
        assert!(board_for(PciKey::new(PciId::new(VENDOR_ATTO, id::SAS3008))).is_none());
        assert!(
            board_for(key(id::SSS6200, 0))
                .unwrap()
                .quirks
                .contains(Quirks::WARPDRIVE)
        );
        assert!(
            board_for(key(id::SWITCH_MPI_EP, 0))
                .unwrap()
                .quirks
                .contains(Quirks::MCPU_ENDPOINT)
        );
    }

    #[test]
    fn every_listed_id_has_a_version() {
        let mut ids = vec![
            id::SAS2004,
            id::SAS2008,
            id::SAS2108_1,
            id::SAS2108_2,
            id::SAS2108_3,
            id::SAS2116_1,
            id::SAS2116_2,
            id::SSS6200,
            id::SAS2308_1,
            id::SAS2308_2,
            id::SAS2308_3,
            id::SWITCH_MPI_EP,
            id::SWITCH_MPI_EP_1,
            id::SAS3004,
            id::SAS3008,
            id::SAS3108_1,
            id::SAS3108_2,
            id::SAS3108_5,
            id::SAS3108_6,
            id::SAS3216,
            id::SAS3224,
            id::SAS3508,
            id::SAS3508_1,
            id::SAS3408,
            id::SAS3516,
            id::SAS3516_1,
            id::SAS3416,
            id::SAS3616,
            id::ATLAS_PCIE_SWITCH,
            id::CFG_SEC_3916,
            id::HARD_SEC_3916,
            id::CFG_SEC_3816,
            id::HARD_SEC_3816,
        ];
        ids.extend(id::SAS2208);
        ids.extend(id::SAS3316);
        ids.extend(id::SAS3324);
        for d in ids {
            assert!(board_for(key(d, 0)).is_some(), "{d:#06x}");
        }
        assert_eq!(version_of(0x0055), None);
    }
}
