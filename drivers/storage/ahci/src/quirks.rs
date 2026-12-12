//! HBA and device quirks: the knowledge in Linux `ahci_pci_tbl[]` /
//! `ahci_port_info[]` (`drivers/ata/ahci.c`), the `AHCI_HFLAG_*` bits
//! (`ahci.h`), the revision fixups in `ahci_init_one()`, and
//! `__ata_dev_quirks[]` (`libata-core.c`), as data.
//!
//! [`Quirks`] bits are numerically identical to `AHCI_HFLAG_*` and
//! [`DevQuirks`] bits to `enum ata_quirks`, so a reader can grep either
//! tree. The PCI table is in Linux's order and, like `pci_match_id()`, the
//! first match wins; the class-matched rows at the end are expressed in
//! [`board_for`] since a [`PciId`] alone cannot match them.
//!
//! The quirks the driver itself acts on are used in `ctrl.rs`:
//! `NO_NCQ`/`YES_NCQ`, `NO_PMP`, `NO_SNTF`, `NO_DEVSLP`, `YES_FBS`/`NO_FBS`,
//! `YES_ALPM`, `NO_SXS`, `32BIT_ONLY` (`ahci_save_initial_config()`),
//! `IGN_IRQ_IF_ERR`, `IGN_SERR_INTERNAL` (`ahci_error_intr()`),
//! `SRST_TOUT_IS_OFFLINE` (`ahci_do_softreset()`), `NO_WRITE_TO_RO`
//! (`ahci_reset_controller()`), `WAKE_BEFORE_STOP` (`ahci_stop_engine()`),
//! `DELAY_ENGINE` (`ahci_start_port()`), `NO_FPDMA_AA` (`ahci_init_one()`),
//! `SECT255` (`ahci_dev_config()`), `INTEL_PCS_QUIRK`
//! ([`Controller::init_pci`](crate::ctrl::Controller::init_pci), through
//! the caller's configuration space), `MV_PATA` (the port map and PATA
//! port interrupts, [`port_map_fixup`]). `NO_MSI`, `MULTI_MSI`,
//! `43BIT_ONLY`, `NO_SUSPEND`, `SUSPEND_PHYS` are for the caller's
//! interrupt, DMA-mask and power code.
//!
//! The chipset fixups of `ahci_init_one()` that are not flags are data
//! and small functions here: the ABAR index ([`abar_index`]), the port
//! map adjustments ([`port_map_fixup`]), ICH6 combined mode
//! ([`ich6::combined_mode`]), the Apple MCP89 mode switch
//! ([`mcp89_apple`]) and the Intel RST remap registers ([`remap`]).

use hw::{Bits, Field, flags};

use crate::regs::{Cap, Cap2};
pub use hw::pci::{PciId, PciKey};

flags! {
    /// HBA quirks, bit-compatible with Linux `AHCI_HFLAG_*`
    /// (`hpriv->flags`).
    pub struct Quirks(u32) {
        /// Turn off `CAP.SNCQ`.
        NO_NCQ = 0, "AHCI_HFLAG_NO_NCQ";
        /// Ignore `PxIS.IFS` (the controller sets it on device errors).
        IGN_IRQ_IF_ERR = 1, "AHCI_HFLAG_IGN_IRQ_IF_ERR";
        /// Ignore `SError.E` (internal error).
        IGN_SERR_INTERNAL = 2, "AHCI_HFLAG_IGN_SERR_INTERNAL";
        /// Force 32-bit DMA: clear `CAP.S64A`, zero PxCLBU/PxFBU.
        BIT32_ONLY = 3, "AHCI_HFLAG_32BIT_ONLY";
        /// Marvell PATA port behind the AHCI (port map masking).
        MV_PATA = 4, "AHCI_HFLAG_MV_PATA";
        /// Do not use PCI MSI.
        NO_MSI = 5, "AHCI_HFLAG_NO_MSI";
        /// Turn off `CAP.SPM`.
        NO_PMP = 6, "AHCI_HFLAG_NO_PMP";
        /// Limit transfers to 255 sectors (SB600).
        SECT255 = 8, "AHCI_HFLAG_SECT255";
        /// Force `CAP.SNCQ` on.
        YES_NCQ = 9, "AHCI_HFLAG_YES_NCQ";
        /// Refuse system suspend.
        NO_SUSPEND = 10, "AHCI_HFLAG_NO_SUSPEND";
        /// Treat a softreset readiness timeout as "link offline".
        SRST_TOUT_IS_OFFLINE = 11, "AHCI_HFLAG_SRST_TOUT_IS_OFFLINE";
        /// Turn off `CAP.SSNTF`.
        NO_SNTF = 12, "AHCI_HFLAG_NO_SNTF";
        /// Do not enable FPDMA auto-activate.
        NO_FPDMA_AA = 13, "AHCI_HFLAG_NO_FPDMA_AA";
        /// Force `CAP.FBSS` on.
        YES_FBS = 14, "AHCI_HFLAG_YES_FBS";
        /// Do not start the engine at port start; wait for error handling.
        DELAY_ENGINE = 15, "AHCI_HFLAG_DELAY_ENGINE";
        /// Turn off `CAP2.SDS`/`SADM`.
        NO_DEVSLP = 17, "AHCI_HFLAG_NO_DEVSLP";
        /// Turn off `CAP.FBSS`.
        NO_FBS = 18, "AHCI_HFLAG_NO_FBS";
        /// Per-port MSI(-X) vectors.
        MULTI_MSI = 20, "AHCI_HFLAG_MULTI_MSI";
        /// Bring the link to active before stopping the DMA engine.
        WAKE_BEFORE_STOP = 22, "AHCI_HFLAG_WAKE_BEFORE_STOP";
        /// Force `CAP.SALP` on.
        YES_ALPM = 23, "AHCI_HFLAG_YES_ALPM";
        /// Do not write CAP/PI back after an HBA reset.
        NO_WRITE_TO_RO = 24, "AHCI_HFLAG_NO_WRITE_TO_RO";
        /// Handle PHYs across suspend/resume.
        SUSPEND_PHYS = 25, "AHCI_HFLAG_SUSPEND_PHYS";
        /// Turn off `CAP.SXS`.
        NO_SXS = 26, "AHCI_HFLAG_NO_SXS";
        /// 43-bit DMA address limit (ASMedia).
        BIT43_ONLY = 27, "AHCI_HFLAG_43BIT_ONLY";
        /// Program the Intel PCS register from the port map after reset.
        INTEL_PCS_QUIRK = 28, "AHCI_HFLAG_INTEL_PCS_QUIRK";
        /// Force ATAPI to DMA (`ATA_QUIRK_ATAPI_MOD16_DMA`).
        ATAPI_DMA_QUIRK = 29, "AHCI_HFLAG_ATAPI_DMA_QUIRK";
    }
}

/// Which capability register a [`CAP_MASKS`] row edits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CapReg {
    /// `HOST_CAP`.
    Cap,
    /// `HOST_CAP2`.
    Cap2,
}

/// What a [`CAP_MASKS`] row does to its field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mask {
    /// The HBA claims it but cannot do it: clear the bit.
    Clear,
    /// The HBA can do it but does not say so: set the bit.
    Set,
}

/// `ahci_save_initial_config()`'s capability fixups as a table, in Linux's
/// order (later rows win: `YES_FBS` and `NO_FBS` together clear `FBSS`).
/// A row applies when its quirk is in the set.
pub const CAP_MASKS: &[(Quirks, CapReg, Field<u32>, Mask)] = &[
    // "some chips have errata preventing 64bit use"
    (Quirks::BIT32_ONLY, CapReg::Cap, Cap::S64A, Mask::Clear),
    (Quirks::NO_NCQ, CapReg::Cap, Cap::SNCQ, Mask::Clear),
    (Quirks::YES_NCQ, CapReg::Cap, Cap::SNCQ, Mask::Set),
    (Quirks::NO_PMP, CapReg::Cap, Cap::SPM, Mask::Clear),
    (Quirks::NO_SNTF, CapReg::Cap, Cap::SSNTF, Mask::Clear),
    (Quirks::NO_DEVSLP, CapReg::Cap2, Cap2::SDS, Mask::Clear),
    (Quirks::NO_DEVSLP, CapReg::Cap2, Cap2::SADM, Mask::Clear),
    (Quirks::YES_FBS, CapReg::Cap, Cap::FBSS, Mask::Set),
    (Quirks::NO_FBS, CapReg::Cap, Cap::FBSS, Mask::Clear),
    (Quirks::YES_ALPM, CapReg::Cap, Cap::SALP, Mask::Set),
    (Quirks::NO_SXS, CapReg::Cap, Cap::SXS, Mask::Clear),
];

/// `CAP` and `CAP2` as the driver uses them: [`CAP_MASKS`] applied for
/// `quirks`.
#[must_use]
pub fn mask_caps(cap: Cap, cap2: Cap2, quirks: Quirks) -> (Cap, Cap2) {
    let (mut cap, mut cap2) = (cap.raw(), cap2.raw());
    for &(q, reg, field, mask) in CAP_MASKS {
        if !quirks.contains(q) {
            continue;
        }
        let r = match reg {
            CapReg::Cap => &mut cap,
            CapReg::Cap2 => &mut cap2,
        };
        *r = match mask {
            Mask::Clear => r.without(field),
            Mask::Set => r.with(field, 1),
        };
    }
    (Cap(cap), Cap2(cap2))
}

/// How a board's hardreset deviates from `ahci_hardreset()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HardresetVariant {
    /// `ahci_hardreset()`.
    Standard,
    /// `ahci_vt8251_hardreset()`: the chip does not clear BSY on the
    /// signature FIS, so a follow-up softreset is required (returns
    /// `-EAGAIN` when online). Implemented as "always softreset after
    /// hardreset".
    Vt8251,
    /// `ahci_avn_hardreset()`: bounce the port through the PCS register
    /// (PCI config 0x92) if `DET` sticks at 1. Needs PCI config space;
    /// reported, not implemented.
    Avoton,
}

/// What `ahci_port_info[board]` says: `AHCI_HFLAGS` plus the link and
/// port-ops differences that are not flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    /// Linux `enum board_ids` name.
    pub name: &'static str,
    /// `hpriv->flags`.
    pub quirks: Quirks,
    /// `ATA_LFLAG_NO_DEBOUNCE_DELAY`: skip the 200 ms pause before
    /// debouncing in `sata_link_resume()`.
    pub no_debounce_delay: bool,
    /// `ATA_FLAG_NO_DIPM` (MCP65).
    pub no_dipm: bool,
    /// `ahci_pmp_retry_srst_ops`: retry softreset on PMP (SB600/SB700).
    pub pmp_retry_srst: bool,
    /// Hardreset variant.
    pub hardreset: HardresetVariant,
}

impl Board {
    const fn plain(name: &'static str, quirks: Quirks) -> Self {
        Self {
            name,
            quirks,
            no_debounce_delay: false,
            no_dipm: false,
            pmp_retry_srst: false,
            hardreset: HardresetVariant::Standard,
        }
    }
}

type Q = Quirks;

/// `ahci_port_info[]`, by feature then by chipset, in Linux's order.
pub mod board {
    use super::{Board, HardresetVariant, Q};

    /// `board_ahci`: no quirks.
    pub const AHCI: Board = Board::plain("board_ahci", Q::NONE);
    /// `board_ahci_43bit_dma`.
    pub const AHCI_43BIT_DMA: Board = Board::plain("board_ahci_43bit_dma", Q::BIT43_ONLY);
    /// `board_ahci_ign_iferr`.
    pub const AHCI_IGN_IFERR: Board = Board::plain("board_ahci_ign_iferr", Q::IGN_IRQ_IF_ERR);
    /// `board_ahci_no_debounce_delay`.
    pub const AHCI_NO_DEBOUNCE_DELAY: Board = Board {
        no_debounce_delay: true,
        ..Board::plain("board_ahci_no_debounce_delay", Q::NONE)
    };
    /// `board_ahci_no_msi`.
    pub const AHCI_NO_MSI: Board = Board::plain("board_ahci_no_msi", Q::NO_MSI);
    /// `board_ahci_pcs_quirk`: legacy Intel platforms.
    pub const AHCI_PCS_QUIRK: Board = Board::plain("board_ahci_pcs_quirk", Q::INTEL_PCS_QUIRK);
    /// `board_ahci_pcs_quirk_no_devslp`.
    pub const AHCI_PCS_QUIRK_NO_DEVSLP: Board = Board::plain(
        "board_ahci_pcs_quirk_no_devslp",
        Q::INTEL_PCS_QUIRK.with(Q::NO_DEVSLP),
    );
    /// `board_ahci_pcs_quirk_no_sntf`.
    pub const AHCI_PCS_QUIRK_NO_SNTF: Board = Board::plain(
        "board_ahci_pcs_quirk_no_sntf",
        Q::INTEL_PCS_QUIRK.with(Q::NO_SNTF),
    );
    /// `board_ahci_yes_fbs`.
    pub const AHCI_YES_FBS: Board = Board::plain("board_ahci_yes_fbs", Q::YES_FBS);
    /// `board_ahci_yes_fbs_atapi_dma`.
    pub const AHCI_YES_FBS_ATAPI_DMA: Board = Board::plain(
        "board_ahci_yes_fbs_atapi_dma",
        Q::YES_FBS.with(Q::ATAPI_DMA_QUIRK),
    );
    /// `board_ahci_al` (Annapurna Labs).
    pub const AHCI_AL: Board = Board::plain("board_ahci_al", Q::NO_PMP.with(Q::NO_MSI));
    /// `board_ahci_avn` (Avoton).
    pub const AHCI_AVN: Board = Board {
        hardreset: HardresetVariant::Avoton,
        ..Board::plain("board_ahci_avn", Q::INTEL_PCS_QUIRK)
    };
    /// `board_ahci_mcp65` (also mcp67, mcp73, mcp_linux aliases).
    pub const AHCI_MCP65: Board = Board {
        no_dipm: true,
        ..Board::plain(
            "board_ahci_mcp65",
            Q::NO_FPDMA_AA.with(Q::NO_PMP).with(Q::YES_NCQ),
        )
    };
    /// `board_ahci_mcp77` (also mcp79).
    pub const AHCI_MCP77: Board = Board::plain("board_ahci_mcp77", Q::NO_FPDMA_AA.with(Q::NO_PMP));
    /// `board_ahci_mcp89`.
    pub const AHCI_MCP89: Board = Board::plain("board_ahci_mcp89", Q::NO_FPDMA_AA);
    /// `board_ahci_mv` (Marvell 6121/6145 with a PATA port).
    pub const AHCI_MV: Board = Board::plain(
        "board_ahci_mv",
        Q::NO_NCQ.with(Q::NO_MSI).with(Q::MV_PATA).with(Q::NO_PMP),
    );
    /// `board_ahci_sb600`.
    pub const AHCI_SB600: Board = Board {
        pmp_retry_srst: true,
        ..Board::plain(
            "board_ahci_sb600",
            Q::IGN_SERR_INTERNAL
                .with(Q::NO_MSI)
                .with(Q::SECT255)
                .with(Q::BIT32_ONLY),
        )
    };
    /// `board_ahci_sb700` (SB700 and SB800).
    pub const AHCI_SB700: Board = Board {
        pmp_retry_srst: true,
        ..Board::plain("board_ahci_sb700", Q::IGN_SERR_INTERNAL)
    };
    /// `board_ahci_vt8251`.
    pub const AHCI_VT8251: Board = Board {
        hardreset: HardresetVariant::Vt8251,
        ..Board::plain("board_ahci_vt8251", Q::NO_NCQ.with(Q::NO_PMP))
    };
}

/// PCI vendor ids in the table (`PCI_VENDOR_ID_*`): `hw::pci::vendor`
/// plus the few it does not name.
pub mod vendor {
    #![allow(missing_docs)]
    pub use hw::pci::vendor::*;
    pub const AL: u16 = 0x10b9;
    pub const AMAZON_ANNAPURNA_LABS: u16 = 0x1c36;
    pub const SI: u16 = 0x1039;
    pub const STMICRO: u16 = 0x104a;
    pub const TTI: u16 = 0x1103;
    pub const PROMISE: u16 = 0x105a;
    pub const ENMOTUS: u16 = 0x1c44;
}

/// PCI class codes (`PCI_CLASS_STORAGE_*`), 24-bit base/sub/prog-if.
pub mod class {
    /// SATA controller, AHCI 1.0 interface.
    pub const SATA_AHCI: u32 = 0x01_0601;
    /// RAID controller (prog-if 0).
    pub const RAID: u32 = 0x01_0400;
}

/// One exact-id row of `ahci_pci_tbl[]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PciQuirk {
    /// The device.
    pub id: PciId,
    /// Its board.
    pub board: Board,
    /// Linux's comment naming the product.
    pub product: &'static str,
}

const fn row(vendor: u16, device: u16, board: Board, product: &'static str) -> PciQuirk {
    PciQuirk {
        id: PciId::new(vendor, device),
        board,
        product,
    }
}

macro_rules! rows {
    ($($vendor:ident $device:literal $board:ident $product:literal;)*) => {
        &[ $( row(vendor::$vendor, $device, board::$board, $product), )* ]
    };
}

/// `ahci_pci_tbl[]`, the exact vendor/device rows, in Linux's order.
/// Rows that match on PCI class or subsystem are in [`board_for`].
pub const PCI_ID_TABLE: &[PciQuirk] = rows! {
    INTEL 0x06d6 AHCI_PCS_QUIRK "Comet Lake PCH-H RAID";
    INTEL 0x2652 AHCI_PCS_QUIRK "ICH6";
    INTEL 0x2653 AHCI_PCS_QUIRK "ICH6M";
    INTEL 0x27c1 AHCI_PCS_QUIRK "ICH7";
    INTEL 0x27c5 AHCI_PCS_QUIRK "ICH7M";
    INTEL 0x27c3 AHCI_PCS_QUIRK "ICH7R";
    AL 0x5288 AHCI_IGN_IFERR "ULi M5288";
    INTEL 0x2681 AHCI_PCS_QUIRK "ESB2";
    INTEL 0x2682 AHCI_PCS_QUIRK "ESB2";
    INTEL 0x2683 AHCI_PCS_QUIRK "ESB2";
    INTEL 0x27c6 AHCI_PCS_QUIRK "ICH7-M DH";
    INTEL 0x2821 AHCI_PCS_QUIRK "ICH8";
    INTEL 0x2822 AHCI_PCS_QUIRK_NO_SNTF "ICH8/Lewisburg RAID";
    INTEL 0x2824 AHCI_PCS_QUIRK "ICH8";
    INTEL 0x2829 AHCI_PCS_QUIRK "ICH8M";
    INTEL 0x282a AHCI_PCS_QUIRK "ICH8M";
    INTEL 0x2922 AHCI_PCS_QUIRK "ICH9";
    INTEL 0x2923 AHCI_PCS_QUIRK "ICH9";
    INTEL 0x2924 AHCI_PCS_QUIRK "ICH9";
    INTEL 0x2925 AHCI_PCS_QUIRK "ICH9";
    INTEL 0x2927 AHCI_PCS_QUIRK "ICH9";
    INTEL 0x2929 AHCI_PCS_QUIRK "ICH9M";
    INTEL 0x292a AHCI_PCS_QUIRK "ICH9M";
    INTEL 0x292b AHCI_PCS_QUIRK "ICH9M";
    INTEL 0x292c AHCI_PCS_QUIRK "ICH9M";
    INTEL 0x292f AHCI_PCS_QUIRK "ICH9M";
    INTEL 0x294d AHCI_PCS_QUIRK "ICH9";
    INTEL 0x294e AHCI_PCS_QUIRK "ICH9M";
    INTEL 0x502a AHCI_PCS_QUIRK "Tolapai";
    INTEL 0x502b AHCI_PCS_QUIRK "Tolapai";
    INTEL 0x3a05 AHCI_PCS_QUIRK "ICH10";
    INTEL 0x3a22 AHCI_PCS_QUIRK "ICH10";
    INTEL 0x3a25 AHCI_PCS_QUIRK "ICH10";
    INTEL 0x3b22 AHCI_PCS_QUIRK "PCH AHCI";
    INTEL 0x3b23 AHCI_PCS_QUIRK "PCH AHCI";
    INTEL 0x3b24 AHCI_PCS_QUIRK "PCH RAID";
    INTEL 0x3b25 AHCI_PCS_QUIRK "PCH RAID";
    INTEL 0x3b29 AHCI_PCS_QUIRK "PCH M AHCI";
    INTEL 0x3b2b AHCI_PCS_QUIRK "PCH RAID";
    INTEL 0x3b2c AHCI_PCS_QUIRK "PCH M RAID";
    INTEL 0x3b2f AHCI_PCS_QUIRK "PCH AHCI";
    INTEL 0x19b0 AHCI "DNV AHCI";
    INTEL 0x19b1 AHCI "DNV AHCI";
    INTEL 0x19b2 AHCI "DNV AHCI";
    INTEL 0x19b3 AHCI "DNV AHCI";
    INTEL 0x19b4 AHCI "DNV AHCI";
    INTEL 0x19b5 AHCI "DNV AHCI";
    INTEL 0x19b6 AHCI "DNV AHCI";
    INTEL 0x19b7 AHCI "DNV AHCI";
    INTEL 0x19be AHCI "DNV AHCI";
    INTEL 0x19bf AHCI "DNV AHCI";
    INTEL 0x19c0 AHCI "DNV AHCI";
    INTEL 0x19c1 AHCI "DNV AHCI";
    INTEL 0x19c2 AHCI "DNV AHCI";
    INTEL 0x19c3 AHCI "DNV AHCI";
    INTEL 0x19c4 AHCI "DNV AHCI";
    INTEL 0x19c5 AHCI "DNV AHCI";
    INTEL 0x19c6 AHCI "DNV AHCI";
    INTEL 0x19c7 AHCI "DNV AHCI";
    INTEL 0x19ce AHCI "DNV AHCI";
    INTEL 0x19cf AHCI "DNV AHCI";
    INTEL 0x1c02 AHCI_PCS_QUIRK "CPT AHCI";
    INTEL 0x1c03 AHCI_PCS_QUIRK "CPT M AHCI";
    INTEL 0x1c04 AHCI_PCS_QUIRK "CPT RAID";
    INTEL 0x1c05 AHCI_PCS_QUIRK "CPT M RAID";
    INTEL 0x1c06 AHCI_PCS_QUIRK "CPT RAID";
    INTEL 0x1c07 AHCI_PCS_QUIRK "CPT RAID";
    INTEL 0x1d02 AHCI_PCS_QUIRK "PBG AHCI";
    INTEL 0x1d04 AHCI_PCS_QUIRK "PBG RAID";
    INTEL 0x1d06 AHCI_PCS_QUIRK "PBG RAID";
    INTEL 0x2323 AHCI_PCS_QUIRK "DH89xxCC AHCI";
    INTEL 0x1e02 AHCI_PCS_QUIRK "Panther Point AHCI";
    INTEL 0x1e03 AHCI_PCS_QUIRK "Panther M AHCI";
    INTEL 0x1e04 AHCI_PCS_QUIRK "Panther Point RAID";
    INTEL 0x1e05 AHCI_PCS_QUIRK "Panther Point RAID";
    INTEL 0x1e06 AHCI_PCS_QUIRK "Panther Point RAID";
    INTEL 0x1e07 AHCI_PCS_QUIRK "Panther M RAID";
    INTEL 0x1e0e AHCI_PCS_QUIRK "Panther Point RAID";
    INTEL 0x8c02 AHCI_PCS_QUIRK "Lynx Point AHCI";
    INTEL 0x8c03 AHCI_PCS_QUIRK "Lynx M AHCI";
    INTEL 0x8c04 AHCI_PCS_QUIRK "Lynx Point RAID";
    INTEL 0x8c05 AHCI_PCS_QUIRK "Lynx M RAID";
    INTEL 0x8c06 AHCI_PCS_QUIRK "Lynx Point RAID";
    INTEL 0x8c07 AHCI_PCS_QUIRK "Lynx M RAID";
    INTEL 0x8c0e AHCI_PCS_QUIRK "Lynx Point RAID";
    INTEL 0x8c0f AHCI_PCS_QUIRK "Lynx M RAID";
    INTEL 0x9c02 AHCI_PCS_QUIRK "Lynx LP AHCI";
    INTEL 0x9c03 AHCI_PCS_QUIRK "Lynx LP AHCI";
    INTEL 0x9c04 AHCI_PCS_QUIRK "Lynx LP RAID";
    INTEL 0x9c05 AHCI_PCS_QUIRK "Lynx LP RAID";
    INTEL 0x9c06 AHCI_PCS_QUIRK "Lynx LP RAID";
    INTEL 0x9c07 AHCI_PCS_QUIRK "Lynx LP RAID";
    INTEL 0x9c0e AHCI_PCS_QUIRK "Lynx LP RAID";
    INTEL 0x9c0f AHCI_PCS_QUIRK "Lynx LP RAID";
    INTEL 0x9dd3 AHCI_PCS_QUIRK "Cannon Lake PCH-LP AHCI";
    INTEL 0x1f22 AHCI_PCS_QUIRK "Avoton AHCI";
    INTEL 0x1f23 AHCI_PCS_QUIRK "Avoton AHCI";
    INTEL 0x1f24 AHCI_PCS_QUIRK "Avoton RAID";
    INTEL 0x1f25 AHCI_PCS_QUIRK "Avoton RAID";
    INTEL 0x1f26 AHCI_PCS_QUIRK "Avoton RAID";
    INTEL 0x1f27 AHCI_PCS_QUIRK "Avoton RAID";
    INTEL 0x1f2e AHCI_PCS_QUIRK "Avoton RAID";
    INTEL 0x1f2f AHCI_PCS_QUIRK "Avoton RAID";
    INTEL 0x1f32 AHCI_AVN "Avoton AHCI";
    INTEL 0x1f33 AHCI_AVN "Avoton AHCI";
    INTEL 0x1f34 AHCI_AVN "Avoton RAID";
    INTEL 0x1f35 AHCI_AVN "Avoton RAID";
    INTEL 0x1f36 AHCI_AVN "Avoton RAID";
    INTEL 0x1f37 AHCI_AVN "Avoton RAID";
    INTEL 0x1f3e AHCI_AVN "Avoton RAID";
    INTEL 0x1f3f AHCI_AVN "Avoton RAID";
    INTEL 0x2823 AHCI_PCS_QUIRK "Wellsburg/Lewisburg AHCI";
    INTEL 0x2826 AHCI_PCS_QUIRK "*burg SATA0 'RAID'";
    INTEL 0x2827 AHCI_PCS_QUIRK "*burg SATA1 'RAID'";
    INTEL 0x282f AHCI_PCS_QUIRK "*burg SATA2 'RAID'";
    INTEL 0x43d4 AHCI_PCS_QUIRK "Rocket Lake PCH-H RAID";
    INTEL 0x43d5 AHCI_PCS_QUIRK "Rocket Lake PCH-H RAID";
    INTEL 0x43d6 AHCI_PCS_QUIRK "Rocket Lake PCH-H RAID";
    INTEL 0x43d7 AHCI_PCS_QUIRK "Rocket Lake PCH-H RAID";
    INTEL 0x8d02 AHCI_PCS_QUIRK "Wellsburg AHCI";
    INTEL 0x8d04 AHCI_PCS_QUIRK "Wellsburg RAID";
    INTEL 0x8d06 AHCI_PCS_QUIRK "Wellsburg RAID";
    INTEL 0x8d0e AHCI_PCS_QUIRK "Wellsburg RAID";
    INTEL 0x8d62 AHCI_PCS_QUIRK "Wellsburg AHCI";
    INTEL 0x8d64 AHCI_PCS_QUIRK "Wellsburg RAID";
    INTEL 0x8d66 AHCI_PCS_QUIRK "Wellsburg RAID";
    INTEL 0x8d6e AHCI_PCS_QUIRK "Wellsburg RAID";
    INTEL 0x23a3 AHCI_PCS_QUIRK "Coleto Creek AHCI";
    INTEL 0x9c83 AHCI_PCS_QUIRK "Wildcat LP AHCI";
    INTEL 0x9c85 AHCI_PCS_QUIRK "Wildcat LP RAID";
    INTEL 0x9c87 AHCI_PCS_QUIRK "Wildcat LP RAID";
    INTEL 0x9c8f AHCI_PCS_QUIRK "Wildcat LP RAID";
    INTEL 0x8c82 AHCI_PCS_QUIRK "9 Series AHCI";
    INTEL 0x8c83 AHCI_PCS_QUIRK "9 Series M AHCI";
    INTEL 0x8c84 AHCI_PCS_QUIRK "9 Series RAID";
    INTEL 0x8c85 AHCI_PCS_QUIRK "9 Series M RAID";
    INTEL 0x8c86 AHCI_PCS_QUIRK "9 Series RAID";
    INTEL 0x8c87 AHCI_PCS_QUIRK "9 Series M RAID";
    INTEL 0x8c8e AHCI_PCS_QUIRK "9 Series RAID";
    INTEL 0x8c8f AHCI_PCS_QUIRK "9 Series M RAID";
    INTEL 0x9d03 AHCI_PCS_QUIRK "Sunrise LP AHCI";
    INTEL 0x9d05 AHCI_PCS_QUIRK "Sunrise LP RAID";
    INTEL 0x9d07 AHCI_PCS_QUIRK "Sunrise LP RAID";
    INTEL 0xa102 AHCI_PCS_QUIRK "Sunrise Point-H AHCI";
    INTEL 0xa103 AHCI_PCS_QUIRK "Sunrise M AHCI";
    INTEL 0xa105 AHCI_PCS_QUIRK "Sunrise Point-H RAID";
    INTEL 0xa106 AHCI_PCS_QUIRK "Sunrise Point-H RAID";
    INTEL 0xa107 AHCI_PCS_QUIRK "Sunrise M RAID";
    INTEL 0xa10f AHCI_PCS_QUIRK "Sunrise Point-H RAID";
    INTEL 0xa182 AHCI_PCS_QUIRK "Lewisburg AHCI";
    INTEL 0xa186 AHCI_PCS_QUIRK "Lewisburg RAID";
    INTEL 0xa1d2 AHCI_PCS_QUIRK "Lewisburg RAID";
    INTEL 0xa1d6 AHCI_PCS_QUIRK "Lewisburg RAID";
    INTEL 0xa202 AHCI_PCS_QUIRK "Lewisburg AHCI";
    INTEL 0xa206 AHCI_PCS_QUIRK "Lewisburg RAID";
    INTEL 0xa252 AHCI_PCS_QUIRK "Lewisburg RAID";
    INTEL 0xa256 AHCI_PCS_QUIRK "Lewisburg RAID";
    INTEL 0xa356 AHCI_PCS_QUIRK "Cannon Lake PCH-H RAID";
    INTEL 0x06d7 AHCI_PCS_QUIRK "Comet Lake-H RAID";
    INTEL 0xa386 AHCI_PCS_QUIRK "Comet Lake PCH-V RAID";
    INTEL 0x0f22 AHCI_PCS_QUIRK "Bay Trail AHCI";
    INTEL 0x0f23 AHCI_PCS_QUIRK_NO_DEVSLP "Bay Trail AHCI";
    INTEL 0x22a3 AHCI_PCS_QUIRK "Cherry Tr. AHCI";
    INTEL 0x5ae3 AHCI_PCS_QUIRK "ApolloLake AHCI";
    INTEL 0x34d3 AHCI_PCS_QUIRK "Ice Lake LP AHCI";
    INTEL 0x02d3 AHCI_PCS_QUIRK "Comet Lake PCH-U AHCI";
    INTEL 0x02d7 AHCI_PCS_QUIRK "Comet Lake PCH RAID";
    INTEL 0x4b63 AHCI_PCS_QUIRK "Elkhart Lake AHCI";
    // JMicron: any device with the AHCI class is in board_for(); these two
    // have an IDE class code on their AHCI function.
    JMICRON 0x2362 AHCI_IGN_IFERR "JMicron 362B";
    JMICRON 0x236f AHCI_IGN_IFERR "JMicron 362C";
    ATI 0x4380 AHCI_SB600 "ATI SB600";
    ATI 0x4390 AHCI_SB700 "ATI SB700/800";
    ATI 0x4391 AHCI_SB700 "ATI SB700/800";
    ATI 0x4392 AHCI_SB700 "ATI SB700/800";
    ATI 0x4393 AHCI_SB700 "ATI SB700/800";
    ATI 0x4394 AHCI_SB700 "ATI SB700/800";
    ATI 0x4395 AHCI_SB700 "ATI SB700/800";
    AMAZON_ANNAPURNA_LABS 0x0031 AHCI_AL "Annapurna Labs";
    AMD 0x7800 AHCI "AMD Hudson-2";
    AMD 0x7801 AHCI_NO_DEBOUNCE_DELAY "AMD Hudson-2 (AHCI mode)";
    AMD 0x7900 AHCI "AMD CZ";
    AMD 0x7901 AHCI "AMD Green Sardine";
    VIA 0x3349 AHCI_VT8251 "VIA VT8251";
    VIA 0x6287 AHCI_VT8251 "VIA VT8251";
    NVIDIA 0x044c AHCI_MCP65 "MCP65";
    NVIDIA 0x044d AHCI_MCP65 "MCP65";
    NVIDIA 0x044e AHCI_MCP65 "MCP65";
    NVIDIA 0x044f AHCI_MCP65 "MCP65";
    NVIDIA 0x045c AHCI_MCP65 "MCP65";
    NVIDIA 0x045d AHCI_MCP65 "MCP65";
    NVIDIA 0x045e AHCI_MCP65 "MCP65";
    NVIDIA 0x045f AHCI_MCP65 "MCP65";
    NVIDIA 0x0550 AHCI_MCP65 "MCP67";
    NVIDIA 0x0551 AHCI_MCP65 "MCP67";
    NVIDIA 0x0552 AHCI_MCP65 "MCP67";
    NVIDIA 0x0553 AHCI_MCP65 "MCP67";
    NVIDIA 0x0554 AHCI_MCP65 "MCP67";
    NVIDIA 0x0555 AHCI_MCP65 "MCP67";
    NVIDIA 0x0556 AHCI_MCP65 "MCP67";
    NVIDIA 0x0557 AHCI_MCP65 "MCP67";
    NVIDIA 0x0558 AHCI_MCP65 "MCP67";
    NVIDIA 0x0559 AHCI_MCP65 "MCP67";
    NVIDIA 0x055a AHCI_MCP65 "MCP67";
    NVIDIA 0x055b AHCI_MCP65 "MCP67";
    NVIDIA 0x0580 AHCI_MCP65 "Linux ID";
    NVIDIA 0x0581 AHCI_MCP65 "Linux ID";
    NVIDIA 0x0582 AHCI_MCP65 "Linux ID";
    NVIDIA 0x0583 AHCI_MCP65 "Linux ID";
    NVIDIA 0x0584 AHCI_MCP65 "Linux ID";
    NVIDIA 0x0585 AHCI_MCP65 "Linux ID";
    NVIDIA 0x0586 AHCI_MCP65 "Linux ID";
    NVIDIA 0x0587 AHCI_MCP65 "Linux ID";
    NVIDIA 0x0588 AHCI_MCP65 "Linux ID";
    NVIDIA 0x0589 AHCI_MCP65 "Linux ID";
    NVIDIA 0x058a AHCI_MCP65 "Linux ID";
    NVIDIA 0x058b AHCI_MCP65 "Linux ID";
    NVIDIA 0x058c AHCI_MCP65 "Linux ID";
    NVIDIA 0x058d AHCI_MCP65 "Linux ID";
    NVIDIA 0x058e AHCI_MCP65 "Linux ID";
    NVIDIA 0x058f AHCI_MCP65 "Linux ID";
    NVIDIA 0x07f0 AHCI_MCP65 "MCP73";
    NVIDIA 0x07f1 AHCI_MCP65 "MCP73";
    NVIDIA 0x07f2 AHCI_MCP65 "MCP73";
    NVIDIA 0x07f3 AHCI_MCP65 "MCP73";
    NVIDIA 0x07f4 AHCI_MCP65 "MCP73";
    NVIDIA 0x07f5 AHCI_MCP65 "MCP73";
    NVIDIA 0x07f6 AHCI_MCP65 "MCP73";
    NVIDIA 0x07f7 AHCI_MCP65 "MCP73";
    NVIDIA 0x07f8 AHCI_MCP65 "MCP73";
    NVIDIA 0x07f9 AHCI_MCP65 "MCP73";
    NVIDIA 0x07fa AHCI_MCP65 "MCP73";
    NVIDIA 0x07fb AHCI_MCP65 "MCP73";
    NVIDIA 0x0ad0 AHCI_MCP77 "MCP77";
    NVIDIA 0x0ad1 AHCI_MCP77 "MCP77";
    NVIDIA 0x0ad2 AHCI_MCP77 "MCP77";
    NVIDIA 0x0ad3 AHCI_MCP77 "MCP77";
    NVIDIA 0x0ad4 AHCI_MCP77 "MCP77";
    NVIDIA 0x0ad5 AHCI_MCP77 "MCP77";
    NVIDIA 0x0ad6 AHCI_MCP77 "MCP77";
    NVIDIA 0x0ad7 AHCI_MCP77 "MCP77";
    NVIDIA 0x0ad8 AHCI_MCP77 "MCP77";
    NVIDIA 0x0ad9 AHCI_MCP77 "MCP77";
    NVIDIA 0x0ada AHCI_MCP77 "MCP77";
    NVIDIA 0x0adb AHCI_MCP77 "MCP77";
    NVIDIA 0x0ab4 AHCI_MCP77 "MCP79";
    NVIDIA 0x0ab5 AHCI_MCP77 "MCP79";
    NVIDIA 0x0ab6 AHCI_MCP77 "MCP79";
    NVIDIA 0x0ab7 AHCI_MCP77 "MCP79";
    NVIDIA 0x0ab8 AHCI_MCP77 "MCP79";
    NVIDIA 0x0ab9 AHCI_MCP77 "MCP79";
    NVIDIA 0x0aba AHCI_MCP77 "MCP79";
    NVIDIA 0x0abb AHCI_MCP77 "MCP79";
    NVIDIA 0x0abc AHCI_MCP77 "MCP79";
    NVIDIA 0x0abd AHCI_MCP77 "MCP79";
    NVIDIA 0x0abe AHCI_MCP77 "MCP79";
    NVIDIA 0x0abf AHCI_MCP77 "MCP79";
    NVIDIA 0x0d84 AHCI_MCP89 "MCP89";
    NVIDIA 0x0d85 AHCI_MCP89 "MCP89";
    NVIDIA 0x0d86 AHCI_MCP89 "MCP89";
    NVIDIA 0x0d87 AHCI_MCP89 "MCP89";
    NVIDIA 0x0d88 AHCI_MCP89 "MCP89";
    NVIDIA 0x0d89 AHCI_MCP89 "MCP89";
    NVIDIA 0x0d8a AHCI_MCP89 "MCP89";
    NVIDIA 0x0d8b AHCI_MCP89 "MCP89";
    NVIDIA 0x0d8c AHCI_MCP89 "MCP89";
    NVIDIA 0x0d8d AHCI_MCP89 "MCP89";
    NVIDIA 0x0d8e AHCI_MCP89 "MCP89";
    NVIDIA 0x0d8f AHCI_MCP89 "MCP89";
    SI 0x1184 AHCI "SiS 966";
    SI 0x1185 AHCI "SiS 968";
    SI 0x0186 AHCI "SiS 968";
    STMICRO 0xcc06 AHCI "ST ConneXt";
    MARVELL 0x6145 AHCI_MV "Marvell 6145";
    MARVELL 0x6121 AHCI_MV "Marvell 6121";
    MARVELL_EXT 0x9123 AHCI_YES_FBS "88se9128";
    MARVELL_EXT 0x9125 AHCI_YES_FBS "88se9125";
    // 88se9170 is PCI_DEVICE_SUB(MARVELL_EXT, 0x9178, MARVELL_EXT, 0x9170):
    // matched on the subsystem id in board_for().
    MARVELL_EXT 0x917a AHCI_YES_FBS "88se9172";
    MARVELL_EXT 0x9172 AHCI_YES_FBS "88se9182";
    MARVELL_EXT 0x9182 AHCI_YES_FBS "88se9172";
    MARVELL_EXT 0x9192 AHCI_YES_FBS "88se9172 on some Gigabyte";
    MARVELL_EXT 0x91a0 AHCI_YES_FBS "88se91a0";
    MARVELL_EXT 0x91a2 AHCI_YES_FBS "88se91a2";
    MARVELL_EXT 0x91a3 AHCI_YES_FBS "88se91a3";
    MARVELL_EXT 0x9215 AHCI_YES_FBS_ATAPI_DMA "88se9215";
    MARVELL_EXT 0x9230 AHCI_YES_FBS "88se9230";
    MARVELL_EXT 0x9235 AHCI_NO_DEBOUNCE_DELAY "88se9235";
    TTI 0x0642 AHCI_YES_FBS "highpoint rocketraid 642L";
    TTI 0x0645 AHCI_YES_FBS "highpoint rocketraid 644L";
    PROMISE 0x3f20 AHCI "PDC42819";
    PROMISE 0x3781 AHCI "FastTrak TX8660 ahci-mode";
    ASMEDIA 0x0601 AHCI_43BIT_DMA "ASM1060";
    ASMEDIA 0x0602 AHCI_43BIT_DMA "ASM1060";
    ASMEDIA 0x0611 AHCI_43BIT_DMA "ASM1061";
    ASMEDIA 0x0612 AHCI_43BIT_DMA "ASM1061/1062";
    ASMEDIA 0x0621 AHCI_43BIT_DMA "ASM1061R";
    ASMEDIA 0x0622 AHCI_43BIT_DMA "ASM1062R";
    ASMEDIA 0x0624 AHCI_43BIT_DMA "ASM1062+JMB575";
    ASMEDIA 0x1062 AHCI "ASM1062A";
    ASMEDIA 0x1064 AHCI "ASM1064";
    ASMEDIA 0x1164 AHCI "ASM1164";
    ASMEDIA 0x1165 AHCI "ASM1165";
    ASMEDIA 0x1166 AHCI "ASM1166";
    // Samsung SSDs found on some macbooks: NCQ times out if MSI is enabled.
    SAMSUNG 0x1600 AHCI_NO_MSI "Samsung";
    SAMSUNG 0xa800 AHCI_NO_MSI "Samsung";
    ENMOTUS 0x8000 AHCI "Enmotus";
    LOONGSON 0x7a08 AHCI "Loongson";
};

/// The exact-id row for `id`, if any (`pci_match_id()`, first match wins).
#[must_use]
pub fn pci_row(id: PciId) -> Option<&'static PciQuirk> {
    PCI_ID_TABLE.iter().find(|r| r.id == id)
}

/// The board for a PCI function, following `ahci_pci_tbl[]` top to bottom
/// including the class/subsystem rows, then the `ahci_init_one()` fixups
/// that depend on the revision. `None` if Linux's table would not bind.
#[must_use]
pub fn board_for(pci: PciKey) -> Option<Board> {
    let base = pci_row(pci.id).map(|r| r.board).or_else(|| {
        // The table rows that are not exact ids, in table order.
        let is_ahci = pci.class == class::SATA_AHCI;
        let is_raid = pci.class == class::RAID;
        if pci.id.vendor == vendor::JMICRON && is_ahci {
            // "JMicron 360/1/3/5/6, match class to avoid IDE function"
            Some(board::AHCI_IGN_IFERR)
        } else if pci.id.vendor == vendor::AMD && is_raid {
            // "AMD is using RAID class only for ahci controllers"
            Some(board::AHCI)
        } else if pci.id.vendor == vendor::INTEL && pci.subsystem.vendor == vendor::DELL && is_raid
        {
            // Dell S140/S150
            Some(board::AHCI_PCS_QUIRK)
        } else if pci.id == PciId::new(vendor::MARVELL_EXT, 0x9178)
            && pci.subsystem.vendor == vendor::MARVELL_EXT
            && pci.subsystem.device == 0x9170
        {
            // 88se9170
            Some(board::AHCI_YES_FBS)
        } else if is_ahci {
            // "Generic, PCI class code for AHCI"
            Some(board::AHCI)
        } else {
            None
        }
    })?;
    Some(revision_fixups(base, pci))
}

/// The revision-dependent adjustments in `ahci_init_one()`.
#[must_use]
pub fn revision_fixups(mut board: Board, pci: PciKey) -> Board {
    // "MCP65 revision A1 and A2 can't do MSI"
    if board.name == board::AHCI_MCP65.name
        && pci.id.vendor == vendor::NVIDIA
        && (0x044c..=0x045f).contains(&pci.id.device)
        && matches!(pci.revision, 0xa1 | 0xa2)
    {
        board.quirks = board.quirks.with(Quirks::NO_MSI);
    }
    // "SB800 does NOT need the workaround to ignore SERR_INTERNAL"
    if board.name == board::AHCI_SB700.name && pci.revision >= 0x40 {
        board.quirks = board.quirks.without(Quirks::IGN_SERR_INTERNAL);
    }
    // Huawei 0xa235 before revision 0x30 (arm64): no SXS.
    if pci.id == PciId::new(vendor::HUAWEI, 0xa235) && pci.revision < 0x30 {
        board.quirks = board.quirks.with(Quirks::NO_SXS);
    }
    board
}

/// QEMU's `ich9-ahci` (ICH9, 8086:2922), what the QEMU scenario and the
/// model tests use.
pub const QEMU_ICH9: PciId = PciId::new(vendor::INTEL, 0x2922);

/// The Intel PCS register quirk (`ahci_intel_pcs_quirk()`): the pure
/// core of [`Controller::init_pci`](crate::ctrl::Controller::init_pci),
/// which applies it through the caller's configuration space.
pub mod intel_pcs {
    /// `PCS_6`: PCI config offset of the 16-bit Port Clock Select / port
    /// enable register on 6-port parts.
    pub const PCS_6: u16 = 0x92;
    /// `PCS_7`: the 7+ port variant (Denverton).
    pub const PCS_7: u16 = 0x94;

    /// What to write to `PCS_6` given its current value and the port map
    /// the driver settled on: Linux ORs the port map in if any of its bits
    /// are missing, and leaves the register alone otherwise. Returns
    /// `None` when no write is needed.
    #[must_use]
    pub const fn fixup(pcs: u16, port_map: u32) -> Option<u16> {
        let pm = port_map as u16;
        if pcs & pm == pm { None } else { Some(pcs | pm) }
    }
}

// ---------------------------------------------------------------------------
// Chipset fixups of ahci_init_one() and friends
// ---------------------------------------------------------------------------

/// `AHCI_PCI_BAR_*` (`ahci.c`): which BAR is the ABAR.
pub mod bar {
    /// `AHCI_PCI_BAR_STANDARD`: BAR5 on every other HBA.
    pub const STANDARD: u8 = 5;
    /// `AHCI_PCI_BAR_STA2X11`.
    pub const STA2X11: u8 = 0;
    /// `AHCI_PCI_BAR_CAVIUM`.
    pub const CAVIUM: u8 = 0;
    /// `AHCI_PCI_BAR_LOONGSON`.
    pub const LOONGSON: u8 = 0;
    /// `AHCI_PCI_BAR_ENMOTUS`.
    pub const ENMOTUS: u8 = 2;
    /// `AHCI_PCI_BAR_CAVIUM_GEN5`.
    pub const CAVIUM_GEN5: u8 = 4;
}

/// The HBAs whose ABAR is not BAR5, in `ahci_init_one()`'s order.
pub const ABAR_ROWS: &[(PciId, u8)] = &[
    (PciId::new(vendor::STMICRO, 0xcc06), bar::STA2X11),
    (PciId::new(vendor::ENMOTUS, 0x8000), bar::ENMOTUS),
    (PciId::new(vendor::CAVIUM, 0xa01c), bar::CAVIUM),
    (PciId::new(vendor::CAVIUM, 0xa084), bar::CAVIUM_GEN5),
    (PciId::new(vendor::LOONGSON, 0x7a08), bar::LOONGSON),
];

/// The BAR the caller maps as the ABAR for `id`.
// linux: ahci_init_one(): "Some devices use non-standard BARs"
#[must_use]
pub const fn abar_index(id: PciId) -> u8 {
    let mut i = 0;
    while i < ABAR_ROWS.len() {
        let (k, b) = ABAR_ROWS[i];
        if k.vendor == id.vendor && k.device == id.device {
            return b;
        }
        i += 1;
    }
    bar::STANDARD
}

/// How `ahci_pci_save_initial_config()` adjusts the port map for a
/// function, given the quirks its board carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PortMapFixup {
    /// `hpriv->saved_port_map` forced (0: none). JMB361: "has only one
    /// port".
    pub force: u32,
    /// `hpriv->mask_port_map` (0: none). `MV_PATA`: the PATA port is
    /// asserted through `PI` and masked out.
    pub mask: u32,
    /// `MV_PATA`: the PATA port whose interrupts
    /// `ahci_pci_init_controller()` masks and clears.
    pub mv_pata_port: Option<u8>,
}

/// [`PortMapFixup`] for `id` with board quirks `quirks`.
// linux: ahci_pci_save_initial_config(), ahci_pci_init_controller()
#[must_use]
pub const fn port_map_fixup(id: PciId, quirks: Quirks) -> PortMapFixup {
    let mut f = PortMapFixup {
        force: 0,
        mask: 0,
        mv_pata_port: None,
    };
    if id.vendor == vendor::JMICRON && id.device == 0x2361 {
        f.force = 1;
    }
    if quirks.contains(Quirks::MV_PATA) {
        let marvell_6121 = id.device == 0x6121;
        f.mask = if marvell_6121 { 0x3 } else { 0xf };
        f.mv_pata_port = Some(if marvell_6121 { 2 } else { 4 });
    }
    f
}

/// ICH6/ICH6M share their id between `ata_piix` and AHCI mode; with the
/// `MAP` register saying combined mode Linux's `ahci` does not bind.
pub mod ich6 {
    use super::{PciId, vendor};

    /// `ICH_MAP`: PCI config offset of the ICH address map register.
    pub const ICH_MAP: u16 = 0x90;

    /// Does `id` with `ICH_MAP` reading `map` mean "combined mode, can't
    /// enable AHCI mode"?
    // linux: ahci_init_one(): "ICH6s share the same PCI ID for both piix
    // and ahci modes. Enabling ahci mode while MAP indicates combined mode
    // is a bad idea. Yield to ata_piix."
    #[must_use]
    pub const fn combined_mode(id: PciId, map: u8) -> bool {
        id.vendor == vendor::INTEL && (id.device == 0x2652 || id.device == 0x2653) && map & 0x3 != 0
    }
}

/// The Apple MCP89 BIOS leaves the SATA function out of AHCI mode
/// (`ahci_mcp89_apple_enable()`); the caller runs [`enable`](mcp89_apple::enable)
/// through configuration space before mapping the ABAR.
pub mod mcp89_apple {
    use hw::PciConfig;

    use super::{PciId, PciKey, vendor};

    /// `PCI_DEVICE_ID_NVIDIA_NFORCE_MCP89_SATA`.
    pub const MCP89_SATA: PciId = PciId::new(vendor::NVIDIA, 0x0d85);
    /// Apple's subsystem id on it.
    pub const APPLE_SUBSYSTEM: PciId = PciId::new(vendor::APPLE, 0xcb89);
    /// Vendor register with the configuration-write unlock (bit 27).
    pub const REG_F8: u16 = 0xf8;
    /// Vendor register gating the mode change (bit 12).
    pub const REG_54C: u16 = 0x54c;
    /// Vendor register taking the AHCI mode value.
    pub const REG_4A4: u16 = 0x4a4;

    /// `is_mcp89_apple()`.
    #[must_use]
    pub const fn matches(key: PciKey) -> bool {
        key.id.vendor == MCP89_SATA.vendor
            && key.id.device == MCP89_SATA.device
            && key.subsystem.vendor == APPLE_SUBSYSTEM.vendor
            && key.subsystem.device == APPLE_SUBSYSTEM.device
    }

    /// `ahci_mcp89_apple_enable()`'s five read-modify-writes, in Linux's
    /// order. Registers 0x4a4 and 0x54c are in extended configuration
    /// space. A read of all ones (the function left the bus) stops the
    /// sequence before its write and returns `false`.
    // linux: ahci_mcp89_apple_enable()
    pub fn enable<C: PciConfig + ?Sized>(pci: &C) -> bool {
        let steps: [(u16, u32, u32); 5] = [
            (REG_F8, !0, 1 << 0x1b),
            (REG_54C, !0, 1 << 0xc),
            (REG_4A4, 0xff, 0x0106_0100),
            (REG_54C, !(1 << 0xc), 0),
            (REG_F8, !(1 << 0x1b), 0),
        ];
        for (reg, keep, set) in steps {
            let v = pci.read32(reg);
            if v == u32::MAX {
                return false;
            }
            pci.write32(reg, (v & keep) | set);
        }
        true
    }
}

/// Intel RST "remapping": NVMe devices hidden behind the AHCI BAR
/// (`ahci_remap_check()`, `include/linux/ahci-remap.h`). The offsets are
/// not in [`AHCI`](crate::regs::AHCI): `REMAP_CAP` and the device class
/// registers overlap the port array of a 32-port HBA, and only exist on
/// Intel parts with a BAR of 512 KiB or more.
pub mod remap {
    /// `AHCI_VSCAP`: vendor-specific capabilities; bit 0 = remapping.
    pub const AHCI_VSCAP: usize = 0xa4;
    /// `AHCI_REMAP_CAP`: one bit per remappable device.
    pub const AHCI_REMAP_CAP: usize = 0x800;
    /// `AHCI_REMAP_N_DCC`: device 0's class code register.
    pub const AHCI_REMAP_N_DCC: usize = 0x880;
    /// `AHCI_MAX_REMAP`.
    pub const AHCI_MAX_REMAP: usize = 3;
    /// The BAR size below which Linux does not look (`SZ_512K`).
    pub const MIN_BAR_LEN: usize = 512 * 1024;
    /// `PCI_CLASS_STORAGE_EXPRESS` (24-bit class, prog-if 2).
    pub const CLASS_STORAGE_EXPRESS: u32 = 0x01_0802;

    /// `ahci_remap_dcc(i)`.
    #[must_use]
    pub const fn dcc(i: usize) -> usize {
        AHCI_REMAP_N_DCC + i * 0x80
    }
}

// ---------------------------------------------------------------------------
// Device quirks
// ---------------------------------------------------------------------------

flags! {
    /// Device quirks, bit-compatible with Linux `enum ata_quirks`
    /// (`dev->quirks`, `ATA_QUIRK_*`).
    pub struct DevQuirks(u64) {
        /// Failed boot diagnostics.
        DIAGNOSTIC = 0, "ATA_QUIRK_DIAGNOSTIC";
        /// DMA problems: PIO only.
        NODMA = 1, "ATA_QUIRK_NODMA";
        /// Do not use NCQ.
        NONCQ = 2, "ATA_QUIRK_NONCQ";
        /// READ NATIVE MAX is broken.
        BROKEN_HPA = 3, "ATA_QUIRK_BROKEN_HPA";
        /// Disable the device.
        DISABLE = 4, "ATA_QUIRK_DISABLE";
        /// Native size off by one.
        HPA_SIZE = 5, "ATA_QUIRK_HPA_SIZE";
        /// Cable detect validity bit bugs.
        IVB = 6, "ATA_QUIRK_IVB";
        /// Stuck ERR on next PACKET.
        STUCK_ERR = 7, "ATA_QUIRK_STUCK_ERR";
        /// No bridge limits.
        BRIDGE_OK = 8, "ATA_QUIRK_BRIDGE_OK";
        /// Use ATAPI DMA for commands not a multiple of 16 bytes.
        ATAPI_MOD16_DMA = 9, "ATA_QUIRK_ATAPI_MOD16_DMA";
        /// Firmware update warning.
        FIRMWARE_WARN = 10, "ATA_QUIRK_FIRMWARE_WARN";
        /// Force 1.5 Gbps.
        GBPS_1_5 = 11, "ATA_QUIRK_1_5_GBPS";
        /// Skip SET FEATURES - transfer mode on SATA.
        NOSETXFER = 12, "ATA_QUIRK_NOSETXFER";
        /// Skip FPDMA auto-activate.
        BROKEN_FPDMA_AA = 13, "ATA_QUIRK_BROKEN_FPDMA_AA";
        /// Dump IDENTIFY data.
        DUMP_ID = 14, "ATA_QUIRK_DUMP_ID";
        /// Set max sectors to 65535.
        MAX_SEC_LBA48 = 15, "ATA_QUIRK_MAX_SEC_LBA48";
        /// Device requires DMADIR.
        ATAPI_DMADIR = 16, "ATA_QUIRK_ATAPI_DMADIR";
        /// Do not use queued TRIM.
        NO_NCQ_TRIM = 17, "ATA_QUIRK_NO_NCQ_TRIM";
        /// Do not use LPM.
        NOLPM = 18, "ATA_QUIRK_NOLPM";
        /// Some WDs have broken LPM at SATA Gen1.
        WD_BROKEN_LPM = 19, "ATA_QUIRK_WD_BROKEN_LPM";
        /// Guarantees zero after TRIM.
        ZERO_AFTER_TRIM = 20, "ATA_QUIRK_ZERO_AFTER_TRIM";
        /// Do not use DMA for log reads.
        NO_DMA_LOG = 21, "ATA_QUIRK_NO_DMA_LOG";
        /// Do not use TRIM.
        NOTRIM = 22, "ATA_QUIRK_NOTRIM";
        /// Limit max sectors (to 128 in `ata_dev_get_quirk_value()`).
        MAX_SEC = 23, "ATA_QUIRK_MAX_SEC";
        /// Limit TRIM to 128 MiB.
        MAX_TRIM_128M = 24, "ATA_QUIRK_MAX_TRIM_128M";
        /// Disable NCQ on ATI chipsets.
        NO_NCQ_ON_ATI = 25, "ATA_QUIRK_NO_NCQ_ON_ATI";
        /// Disable LPM on ATI and AMD chipsets.
        NO_LPM_ON_ATI_AND_AMD = 26, "ATA_QUIRK_NO_LPM_ON_ATI_AND_AMD";
        /// Identify Device log missing.
        NO_ID_DEV_LOG = 27, "ATA_QUIRK_NO_ID_DEV_LOG";
        /// Do not read the log directory.
        NO_LOG_DIR = 28, "ATA_QUIRK_NO_LOG_DIR";
        /// Do not use FUA.
        NO_FUA = 29, "ATA_QUIRK_NO_FUA";
    }
}

/// Sector limit `ATA_QUIRK_MAX_SEC` imposes (`ata_dev_get_quirk_value()`:
/// 128 for `ATA_QUIRK_MAX_SEC`).
pub const MAX_SEC_LIMIT: u32 = 128;

/// One row of `__ata_dev_quirks[]`: model glob, optional firmware glob,
/// quirks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DevQuirk {
    /// Model number glob (`model_num`), matched against the IDENTIFY
    /// model with trailing spaces trimmed.
    pub model: &'static str,
    /// Firmware revision glob (`model_rev`), or any.
    pub firmware: Option<&'static str>,
    /// Quirks.
    pub quirks: DevQuirks,
}

const fn dq(model: &'static str, firmware: Option<&'static str>, quirks: DevQuirks) -> DevQuirk {
    DevQuirk {
        model,
        firmware,
        quirks,
    }
}

type D = DevQuirks;

/// `__ata_dev_quirks[]` (`drivers/ata/libata-core.c`), in Linux's order;
/// first match wins (`ata_dev_quirks()`).
pub const DEV_QUIRKS: &[DevQuirk] = &[
    // Devices with DMA related problems under Linux
    dq("WDC AC11000H", None, D::NODMA),
    dq("WDC AC22100H", None, D::NODMA),
    dq("WDC AC32500H", None, D::NODMA),
    dq("WDC AC33100H", None, D::NODMA),
    dq("WDC AC31600H", None, D::NODMA),
    dq("WDC AC32100H", Some("24.09P07"), D::NODMA),
    dq("WDC AC23200L", Some("21.10N21"), D::NODMA),
    dq("Compaq CRD-8241B", None, D::NODMA),
    dq("CRD-8400B", None, D::NODMA),
    dq("CRD-848[02]B", None, D::NODMA),
    dq("CRD-84", None, D::NODMA),
    dq("SanDisk SDP3B", None, D::NODMA),
    dq("SanDisk SDP3B-64", None, D::NODMA),
    dq("SANYO CD-ROM CRD", None, D::NODMA),
    dq("HITACHI CDR-8", None, D::NODMA),
    dq("HITACHI CDR-8[34]35", None, D::NODMA),
    dq("Toshiba CD-ROM XM-6202B", None, D::NODMA),
    dq("TOSHIBA CD-ROM XM-1702BC", None, D::NODMA),
    dq("CD-532E-A", None, D::NODMA),
    dq("E-IDE CD-ROM CR-840", None, D::NODMA),
    dq("CD-ROM Drive/F5A", None, D::NODMA),
    dq("WPI CDD-820", None, D::NODMA),
    dq("SAMSUNG CD-ROM SC-148C", None, D::NODMA),
    dq("SAMSUNG CD-ROM SC", None, D::NODMA),
    dq("ATAPI CD-ROM DRIVE 40X MAXIMUM", None, D::NODMA),
    dq("_NEC DV5800A", None, D::NODMA),
    dq("SAMSUNG CD-ROM SN-124", Some("N001"), D::NODMA),
    dq("Seagate STT20000A", None, D::NODMA),
    dq(" 2GB ATA Flash Disk", Some("ADMA428M"), D::NODMA),
    dq("VRFDFC22048UCHC-TE*", None, D::NODMA),
    // Odd clown on sil3726/4726 PMPs
    dq("Config  Disk", None, D::DISABLE),
    // Similar story with ASMedia 1092
    dq("ASMT109x- Config", None, D::DISABLE),
    // Weird ATAPI devices
    dq("TORiSAN DVD-ROM DRD-N216", None, D::MAX_SEC),
    dq("QUANTUM DAT    DAT72-000", None, D::ATAPI_MOD16_DMA),
    dq("Slimtype DVD A  DS8A8SH", None, D::MAX_SEC_LBA48),
    dq("Slimtype DVD A  DS8A9SH", None, D::MAX_SEC_LBA48),
    // Causes silent data corruption with higher max sects.
    dq("ST380013AS", Some("3.20"), D::MAX_SEC),
    // These devices time out with higher max sects.
    dq("LITEON CX1-JB*-HP", None, D::MAX_SEC),
    dq("LITEON EP1-*", None, D::MAX_SEC),
    dq("DELLBOSS VD", Some("MV.R00-0"), D::MAX_SEC),
    // Devices where NCQ should be avoided: NCQ is slow
    dq("WDC WD740ADFD-00", None, D::NONCQ),
    dq("WDC WD740ADFD-00NLR1", None, D::NONCQ),
    dq("FUJITSU MHT2060BH", None, D::NONCQ),
    // NCQ is broken
    dq("Maxtor *", Some("BANC*"), D::NONCQ),
    dq("Maxtor 7V300F0", Some("VA111630"), D::NONCQ),
    dq("ST380817AS", Some("3.42"), D::NONCQ),
    dq("ST3160023AS", Some("3.42"), D::NONCQ),
    dq("OCZ CORE_SSD", Some("02.10104"), D::NONCQ),
    // Seagate NCQ + FLUSH CACHE firmware bug
    dq(
        "ST31500341AS",
        Some("SD1[5-9]"),
        D::NONCQ.with(D::FIRMWARE_WARN),
    ),
    dq(
        "ST31000333AS",
        Some("SD1[5-9]"),
        D::NONCQ.with(D::FIRMWARE_WARN),
    ),
    dq(
        "ST3640[36]23AS",
        Some("SD1[5-9]"),
        D::NONCQ.with(D::FIRMWARE_WARN),
    ),
    dq(
        "ST3320[68]13AS",
        Some("SD1[5-9]"),
        D::NONCQ.with(D::FIRMWARE_WARN),
    ),
    // ADATA devices with LPM issues.
    dq("ADATA SU680", None, D::NOLPM),
    // Seagate disks with LPM issues
    dq("ST1000DM010-2EP102", None, D::NOLPM),
    dq("ST2000DM008-2FR102", None, D::NOLPM),
    // drives which fail FPDMA_AA activation (some may freeze afterwards)
    dq(
        "ST1000LM024 HN-M101MBB",
        None,
        D::BROKEN_FPDMA_AA.with(D::NOLPM),
    ),
    dq("VB0250EAVER", Some("HPG7"), D::BROKEN_FPDMA_AA),
    // Blacklist entries taken from Silicon Image 3124/3132 Windows driver .inf file
    dq("HTS541060G9SA00", Some("MB3OC60D"), D::NONCQ),
    dq("HTS541080G9SA00", Some("MB4OC60D"), D::NONCQ),
    dq("HTS541010G9SA00", Some("MBZOC60D"), D::NONCQ),
    // https://bugzilla.kernel.org/show_bug.cgi?id=15573
    dq("C300-CTFDDAC128MAG", Some("0001"), D::NONCQ),
    // Sandisk SD7/8/9s lock up hard on large trims
    dq("SanDisk SD[789]*", None, D::MAX_TRIM_128M),
    // devices which puke on READ_NATIVE_MAX
    dq("HDS724040KLSA80", Some("KFAOA20N"), D::BROKEN_HPA),
    dq(
        "WDC WD3200JD-00KLB0",
        Some("WD-WCAMR1130137"),
        D::BROKEN_HPA,
    ),
    dq(
        "WDC WD2500JD-00HBB0",
        Some("WD-WMAL71490727"),
        D::BROKEN_HPA,
    ),
    dq("MAXTOR 6L080L4", Some("A93.0500"), D::BROKEN_HPA),
    // this one allows HPA unlocking but fails IOs on the area
    dq("OCZ-VERTEX", Some("1.30"), D::BROKEN_HPA.with(D::NO_FUA)),
    // Devices which report 1 sector over size HPA
    dq("ST340823A", None, D::HPA_SIZE),
    dq("ST320413A", None, D::HPA_SIZE),
    dq("ST310211A", None, D::HPA_SIZE),
    // Devices which get the IVB wrong
    dq("QUANTUM FIREBALLlct10 05", Some("A03.0900"), D::IVB),
    dq("TSSTcorp CDDVDW SH-S202[HJN]", Some("SB0[01]"), D::IVB),
    // Devices that do not need bridging limits applied
    dq("MTRON MSP-SATA*", None, D::BRIDGE_OK),
    dq("BUFFALO HD-QSU2/R5", None, D::BRIDGE_OK),
    dq("QEMU HARDDISK", Some("2.5+"), D::BRIDGE_OK),
    // Devices which aren't very happy with higher link speeds
    dq("WD My Book", None, D::GBPS_1_5),
    dq("Seagate FreeAgent GoFlex", None, D::GBPS_1_5),
    // Devices which choke on SETXFER. Applies only if both the device and controller are SATA.
    dq("PIONEER DVD-RW  DVRTD08", None, D::NOSETXFER),
    dq("PIONEER DVD-RW  DVRTD08A", None, D::NOSETXFER),
    dq("PIONEER DVD-RW  DVR-215", None, D::NOSETXFER),
    dq("PIONEER DVD-RW  DVR-212D", None, D::NOSETXFER),
    dq("PIONEER DVD-RW  DVR-216D", None, D::NOSETXFER),
    // These specific Pioneer models have LPM issues
    dq("PIONEER BD-RW   BDR-207M", None, D::NOLPM),
    dq("PIONEER BD-RW   BDR-205", None, D::NOLPM),
    // Crucial devices with broken LPM support
    dq("CT*0BX*00SSD1", None, D::NOLPM),
    // 512GB MX100 with MU01 firmware has both queued TRIM and LPM issues
    dq(
        "Crucial_CT512MX100*",
        Some("MU01"),
        D::NO_NCQ_TRIM.with(D::ZERO_AFTER_TRIM).with(D::NOLPM),
    ),
    // 512GB MX100 with newer firmware has only LPM issues
    dq(
        "Crucial_CT512MX100*",
        None,
        D::ZERO_AFTER_TRIM.with(D::NOLPM),
    ),
    // 480GB+ M500 SSDs have both queued TRIM and LPM issues
    dq(
        "Crucial_CT480M500*",
        None,
        D::NO_NCQ_TRIM.with(D::ZERO_AFTER_TRIM).with(D::NOLPM),
    ),
    dq(
        "Crucial_CT960M500*",
        None,
        D::NO_NCQ_TRIM.with(D::ZERO_AFTER_TRIM).with(D::NOLPM),
    ),
    // AMD Radeon devices with broken LPM support
    dq("R3SL240G", None, D::NOLPM),
    // Apacer models with LPM issues
    dq("Apacer AS340*", None, D::NOLPM),
    // PNY CS900 (Phison PS3111-S11, DRAM-less) drops the link on DIPM
    dq("PNY CS900 1TB SSD", None, D::NOLPM),
    // Silicon Motion models with LPM issues
    dq("MD619HXCLDE3TC", Some("TCVAID"), D::NOLPM),
    dq("MD619GXCLDE3TC", Some("TCV35D"), D::NOLPM),
    // These specific Samsung models/firmware-revs do not handle LPM well
    dq("SAMSUNG MZMPC128HBFU-000MV", Some("CXM14M1Q"), D::NOLPM),
    dq("SAMSUNG SSD PM830 mSATA *", Some("CXM13D1Q"), D::NOLPM),
    dq("SAMSUNG MZ7TD256HAFV-000L9", None, D::NOLPM),
    dq("SAMSUNG MZ7TE512HMHP-000L1", Some("EXT06L0Q"), D::NOLPM),
    // devices that don't properly handle queued TRIM commands
    dq(
        "Micron_M500IT_*",
        Some("MU01"),
        D::NO_NCQ_TRIM.with(D::ZERO_AFTER_TRIM),
    ),
    dq(
        "Micron_M500_*",
        None,
        D::NO_NCQ_TRIM.with(D::ZERO_AFTER_TRIM),
    ),
    dq(
        "Micron_M5[15]0_*",
        Some("MU01"),
        D::NO_NCQ_TRIM.with(D::ZERO_AFTER_TRIM),
    ),
    dq(
        "Micron_1100_*",
        None,
        D::NO_NCQ_TRIM.with(D::ZERO_AFTER_TRIM),
    ),
    dq(
        "Crucial_CT*M500*",
        None,
        D::NO_NCQ_TRIM.with(D::ZERO_AFTER_TRIM),
    ),
    dq(
        "Crucial_CT*M550*",
        Some("MU01"),
        D::NO_NCQ_TRIM.with(D::ZERO_AFTER_TRIM),
    ),
    dq(
        "Crucial_CT*MX100*",
        Some("MU01"),
        D::NO_NCQ_TRIM.with(D::ZERO_AFTER_TRIM),
    ),
    dq(
        "Samsung SSD 840 EVO*",
        None,
        D::NO_NCQ_TRIM.with(D::NO_DMA_LOG).with(D::ZERO_AFTER_TRIM),
    ),
    dq(
        "Samsung SSD 840*",
        None,
        D::NO_NCQ_TRIM.with(D::ZERO_AFTER_TRIM),
    ),
    dq(
        "Samsung SSD 850*",
        None,
        D::NO_NCQ_TRIM.with(D::ZERO_AFTER_TRIM),
    ),
    dq(
        "Samsung SSD 860*",
        None,
        D::NO_NCQ_TRIM
            .with(D::ZERO_AFTER_TRIM)
            .with(D::NO_NCQ_ON_ATI)
            .with(D::NO_LPM_ON_ATI_AND_AMD),
    ),
    dq(
        "Samsung SSD 870*",
        None,
        D::NO_NCQ_TRIM
            .with(D::ZERO_AFTER_TRIM)
            .with(D::NO_NCQ_ON_ATI)
            .with(D::NO_LPM_ON_ATI_AND_AMD),
    ),
    dq(
        "SAMSUNG*MZ7LH*",
        None,
        D::NO_NCQ_TRIM
            .with(D::ZERO_AFTER_TRIM)
            .with(D::NO_NCQ_ON_ATI)
            .with(D::NO_LPM_ON_ATI_AND_AMD),
    ),
    dq("FCCT*M500*", None, D::NO_NCQ_TRIM.with(D::ZERO_AFTER_TRIM)),
    // devices that don't properly handle TRIM commands
    dq("SuperSSpeed S238*", None, D::NOTRIM),
    dq("M88V29*", None, D::NOTRIM),
    // The intel 510 drive has buggy DRAT/RZAT. Explicitly exclude that
    // model before whitelisting all other intel SSDs.
    dq("INTEL*SSDSC2MH*", None, D::NONE),
    dq("Micron*", None, D::ZERO_AFTER_TRIM),
    dq("Crucial*", None, D::ZERO_AFTER_TRIM),
    dq(
        "INTEL SSDSC2KG480G8",
        Some("XCV10120"),
        D::ZERO_AFTER_TRIM.with(D::MAX_SEC),
    ),
    dq("INTEL*SSDSC2CT*", None, D::ZERO_AFTER_TRIM.with(D::NO_FUA)),
    dq("INTEL*SSD*", None, D::ZERO_AFTER_TRIM),
    dq("SSD*INTEL*", None, D::ZERO_AFTER_TRIM),
    dq("Samsung*SSD*", None, D::ZERO_AFTER_TRIM),
    dq("SAMSUNG*SSD*", None, D::ZERO_AFTER_TRIM),
    dq("SAMSUNG*MZ7KM*", None, D::ZERO_AFTER_TRIM),
    dq("ST[1248][0248]0[FH]*", None, D::ZERO_AFTER_TRIM),
    // Some WD SATA-I drives spin up and down erratically when the link is
    // put into the slumber mode.
    dq("WDC WD800JD-*", None, D::WD_BROKEN_LPM),
    dq("WDC WD1200JD-*", None, D::WD_BROKEN_LPM),
    dq("WDC WD1600JD-*", None, D::WD_BROKEN_LPM),
    dq("WDC WD2000JD-*", None, D::WD_BROKEN_LPM),
    dq("WDC WD2500JD-*", None, D::WD_BROKEN_LPM.with(D::NO_FUA)),
    dq("WDC WD3000JD-*", None, D::WD_BROKEN_LPM),
    dq("WDC WD3200JD-*", None, D::WD_BROKEN_LPM),
    // WD drives with LPM issues (irrespective of supported SATA speeds).
    dq("WDC WD100EFGX-68CPLN0", None, D::NOLPM),
    dq("WDC WD102KFBX-68M95N0", None, D::NOLPM),
    dq("WDC WD141KFGX-68FH9N0", None, D::NOLPM),
    dq("WD Green 2.5 480GB", None, D::NOLPM),
    // This sata dom device goes on a walkabout when the ATA_LOG_DIRECTORY log page is accessed.
    dq("SATADOM-ML 3ME", None, D::NO_LOG_DIR),
    // Buggy FUA
    dq("Maxtor", Some("BANC1G10"), D::NO_FUA),
    dq("WDC*WD2500J*", None, D::NO_FUA),
    dq("OCZ-VERTEX*", None, D::NO_FUA),
];

/// Linux `ata_id_c_string()` trimming: strip trailing spaces (and NULs)
/// only; leading spaces are significant (" 2GB ATA Flash Disk").
#[must_use]
pub fn trim_trailing(s: &[u8]) -> &[u8] {
    let end = s
        .iter()
        .rposition(|b| *b != b' ' && *b != 0)
        .map_or(0, |e| e + 1);
    &s[..end]
}

/// `ata_dev_quirks()`: the quirks for a device by its IDENTIFY model and
/// firmware strings (padding included or not; trailing padding is
/// stripped here).
#[must_use]
pub fn dev_quirks(model: &[u8], firmware: &[u8]) -> DevQuirks {
    let model = trim_trailing(model);
    let firmware = trim_trailing(firmware);
    DEV_QUIRKS
        .iter()
        .find(|d| {
            glob_match(d.model.as_bytes(), model)
                && d.firmware
                    .is_none_or(|f| glob_match(f.as_bytes(), firmware))
        })
        .map_or(DevQuirks::NONE, |d| d.quirks)
}

/// Linux `glob_match()` (`lib/glob.c`): `*` matches any sequence, `?` any
/// one character, `[set]` a character class with ranges (`a-z`) and
/// negation (`[!set]` or `[^set]`), `\c` a literal `c`; everything else
/// matches itself. The whole string must match. Iterative with one level
/// of backtracking to the last `*`, like the original; linear in
/// `pat.len() * str.len()` worst case, no allocation.
#[must_use]
pub fn glob_match(pat: &[u8], s: &[u8]) -> bool {
    let (mut p, mut n) = (0usize, 0usize);
    // Backtrack points: position in the pattern after the last `*`, and
    // the string position it was matched against.
    let mut back_pat: Option<usize> = None;
    let mut back_str = 0usize;
    loop {
        if p == pat.len() {
            if n == s.len() {
                return true;
            }
        } else {
            let c = pat[p];
            match c {
                b'?' => {
                    if n < s.len() {
                        p += 1;
                        n += 1;
                        continue;
                    }
                }
                b'*' => {
                    // Collapse runs of `*`.
                    while p < pat.len() && pat[p] == b'*' {
                        p += 1;
                    }
                    if p == pat.len() {
                        return true;
                    }
                    back_pat = Some(p);
                    back_str = n;
                    continue;
                }
                b'[' => {
                    if n < s.len() {
                        if let Some((matched, next)) = class_match(pat, p, s[n]) {
                            if matched {
                                p = next;
                                n += 1;
                                continue;
                            }
                        } else if s[n] == b'[' {
                            // Unterminated class: a literal `[`.
                            p += 1;
                            n += 1;
                            continue;
                        }
                    }
                }
                _ => {
                    let lit = if c == b'\\' && p + 1 < pat.len() {
                        p += 1;
                        pat[p]
                    } else {
                        c
                    };
                    if n < s.len() && s[n] == lit {
                        p += 1;
                        n += 1;
                        continue;
                    }
                }
            }
        }
        // Mismatch: retry from the last `*` with one more character eaten.
        match back_pat {
            Some(bp) if back_str < s.len() => {
                back_str += 1;
                n = back_str;
                p = bp;
            }
            _ => return false,
        }
    }
}

/// Match `c` against the class starting at `pat[start] == b'['`. Returns
/// `(matched, index after the closing bracket)`, or `None` if the class is
/// unterminated.
fn class_match(pat: &[u8], start: usize, c: u8) -> Option<(bool, usize)> {
    let mut i = start + 1;
    let negate = i < pat.len() && (pat[i] == b'!' || pat[i] == b'^');
    if negate {
        i += 1;
    }
    let mut matched = false;
    let mut first = true;
    loop {
        if i >= pat.len() {
            return None;
        }
        let a = pat[i];
        if a == b']' && !first {
            return Some((matched != negate, i + 1));
        }
        first = false;
        let a = if a == b'\\' && i + 1 < pat.len() {
            i += 1;
            pat[i]
        } else {
            a
        };
        // Range `a-b` (a `-` before `]` is literal).
        if i + 2 < pat.len() && pat[i + 1] == b'-' && pat[i + 2] != b']' {
            let b = pat[i + 2];
            if a <= c && c <= b {
                matched = true;
            }
            i += 3;
        } else {
            if a == c {
                matched = true;
            }
            i += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn table_has_the_known_boards() {
        assert_eq!(pci_row(QEMU_ICH9).unwrap().board, board::AHCI_PCS_QUIRK);
        assert_eq!(pci_row(QEMU_ICH9).unwrap().product, "ICH9");
        assert_eq!(
            pci_row(PciId::new(vendor::INTEL, 0x2822)).unwrap().board,
            board::AHCI_PCS_QUIRK_NO_SNTF
        );
        assert_eq!(
            pci_row(PciId::new(vendor::INTEL, 0x0f23)).unwrap().board,
            board::AHCI_PCS_QUIRK_NO_DEVSLP
        );
        assert_eq!(
            pci_row(PciId::new(vendor::MARVELL, 0x6121))
                .unwrap()
                .board
                .quirks,
            Quirks::NO_NCQ | Quirks::NO_MSI | Quirks::MV_PATA | Quirks::NO_PMP
        );
        assert_eq!(
            pci_row(PciId::new(vendor::ATI, 0x4380))
                .unwrap()
                .board
                .quirks,
            Quirks::IGN_SERR_INTERNAL | Quirks::NO_MSI | Quirks::SECT255 | Quirks::BIT32_ONLY
        );
        assert!(
            pci_row(PciId::new(vendor::ATI, 0x4380))
                .unwrap()
                .board
                .pmp_retry_srst
        );
        assert_eq!(
            pci_row(PciId::new(vendor::VIA, 0x3349))
                .unwrap()
                .board
                .hardreset,
            HardresetVariant::Vt8251
        );
        assert_eq!(
            pci_row(PciId::new(vendor::INTEL, 0x1f32))
                .unwrap()
                .board
                .hardreset,
            HardresetVariant::Avoton
        );
        assert!(
            pci_row(PciId::new(vendor::AMD, 0x7801))
                .unwrap()
                .board
                .no_debounce_delay
        );
        assert!(
            pci_row(PciId::new(vendor::NVIDIA, 0x044c))
                .unwrap()
                .board
                .no_dipm
        );
        assert!(pci_row(PciId::new(0x1234, 0x5678)).is_none());
        // Bit numbers are Linux's.
        assert_eq!(Quirks::INTEL_PCS_QUIRK.0, 1 << 28);
        assert_eq!(Quirks::BIT32_ONLY.0, 1 << 3);
        assert_eq!(Quirks::NO_DEVSLP.0, 1 << 17);
        // 311 rows in ahci_pci_tbl[] minus the 5 class/subsystem rows in board_for().
        assert_eq!(PCI_ID_TABLE.len(), 306);
    }

    #[test]
    fn class_rows_and_fixups() {
        let jm = PciKey {
            id: PciId::new(vendor::JMICRON, 0x2360),
            class: class::SATA_AHCI,
            ..PciKey::new(PciId::new(0, 0))
        };
        assert_eq!(board_for(jm), Some(board::AHCI_IGN_IFERR));
        let jm_ide = PciKey {
            id: PciId::new(vendor::JMICRON, 0x2360),
            class: 0x01_018a,
            ..PciKey::new(PciId::new(0, 0))
        };
        assert_eq!(board_for(jm_ide), None);
        let amd_raid = PciKey {
            id: PciId::new(vendor::AMD, 0x43eb),
            class: class::RAID,
            ..PciKey::new(PciId::new(0, 0))
        };
        assert_eq!(board_for(amd_raid), Some(board::AHCI));
        let dell = PciKey {
            id: PciId::new(vendor::INTEL, 0xbeef),
            class: class::RAID,
            subsystem: PciId::new(vendor::DELL, 0),
            ..PciKey::new(PciId::new(0, 0))
        };
        assert_eq!(board_for(dell), Some(board::AHCI_PCS_QUIRK));
        let mv9170 = PciKey {
            id: PciId::new(vendor::MARVELL_EXT, 0x9178),
            subsystem: PciId::new(vendor::MARVELL_EXT, 0x9170),
            ..PciKey::new(PciId::new(0, 0))
        };
        assert_eq!(board_for(mv9170), Some(board::AHCI_YES_FBS));
        let generic = PciKey {
            id: PciId::new(0x1af4, 0x1234),
            class: class::SATA_AHCI,
            ..PciKey::new(PciId::new(0, 0))
        };
        assert_eq!(board_for(generic), Some(board::AHCI));
        assert_eq!(board_for(PciKey::new(PciId::new(0x1af4, 0x1234))), None);
        // MCP65 A1/A2 cannot do MSI.
        let mcp = PciKey {
            id: PciId::new(vendor::NVIDIA, 0x044c),
            revision: 0xa2,
            ..PciKey::new(PciId::new(0, 0))
        };
        assert!(board_for(mcp).unwrap().quirks.contains(Quirks::NO_MSI));
        let mcp_b = PciKey {
            revision: 0xb0,
            ..mcp
        };
        assert!(!board_for(mcp_b).unwrap().quirks.contains(Quirks::NO_MSI));
        // SB800 (rev >= 0x40) does not need IGN_SERR_INTERNAL.
        let sb800 = PciKey {
            id: PciId::new(vendor::ATI, 0x4391),
            revision: 0x40,
            ..PciKey::new(PciId::new(0, 0))
        };
        assert!(
            !board_for(sb800)
                .unwrap()
                .quirks
                .contains(Quirks::IGN_SERR_INTERNAL)
        );
        let sb700 = PciKey {
            revision: 0x3f,
            ..sb800
        };
        assert!(
            board_for(sb700)
                .unwrap()
                .quirks
                .contains(Quirks::IGN_SERR_INTERNAL)
        );
        // QEMU
        let q = board_for(PciKey::new(QEMU_ICH9)).unwrap();
        assert_eq!(q.quirks, Quirks::INTEL_PCS_QUIRK);
        assert_eq!(intel_pcs::fixup(0x0000, 0x3f), Some(0x3f));
        assert_eq!(intel_pcs::fixup(0x003f, 0x3f), None);
        assert_eq!(intel_pcs::fixup(0x0f00, 0x03), Some(0x0f03));
    }

    #[test]
    fn glob_semantics() {
        assert!(glob_match(b"", b""));
        assert!(!glob_match(b"", b"a"));
        assert!(glob_match(b"*", b""));
        assert!(glob_match(b"*", b"anything"));
        assert!(glob_match(b"Maxtor *", b"Maxtor 6L080L4"));
        assert!(!glob_match(b"Maxtor *", b"Maxtor"));
        assert!(glob_match(b"Micron_M5[15]0_*", b"Micron_M510_MTFDDAK"));
        assert!(!glob_match(b"Micron_M5[15]0_*", b"Micron_M500_MTFDDAK"));
        assert!(glob_match(b"ST[1248][0248]0[FH]*", b"ST480FN0021"));
        assert!(glob_match(b"SD1[5-9]", b"SD17"));
        assert!(!glob_match(b"SD1[5-9]", b"SD14"));
        assert!(glob_match(b"[!a-c]x", b"dx"));
        assert!(!glob_match(b"[!a-c]x", b"bx"));
        assert!(glob_match(b"a?c", b"abc"));
        assert!(!glob_match(b"a?c", b"ac"));
        assert!(glob_match(b"a\\*c", b"a*c"));
        assert!(!glob_match(b"a\\*c", b"abc"));
        assert!(glob_match(b"*SSD*", b"Samsung SSD 850 PRO"));
        assert!(glob_match(b"a*b*c", b"aXXbYYc"));
        assert!(!glob_match(b"a*b*c", b"aXXbYY"));
        assert!(glob_match(b"a**b", b"ab"));
        assert!(glob_match(b"[]]", b"]"));
        assert!(glob_match(b"[a-]", b"-"));
        assert!(!glob_match(b"[abc", b"a")); // unterminated class is literal
        assert!(glob_match(b"[abc", b"[abc"));
    }

    #[test]
    fn dev_quirks_lookup() {
        assert_eq!(
            dev_quirks(b"QEMU HARDDISK   ", b"2.5+    "),
            DevQuirks::BRIDGE_OK
        );
        assert_eq!(dev_quirks(b"QEMU HARDDISK", b"2.4"), DevQuirks::NONE);
        assert_eq!(
            dev_quirks(b"Samsung SSD 860 EVO 500GB", b"RVT01B6Q"),
            DevQuirks::NO_NCQ_TRIM
                | DevQuirks::ZERO_AFTER_TRIM
                | DevQuirks::NO_NCQ_ON_ATI
                | DevQuirks::NO_LPM_ON_ATI_AND_AMD
        );
        // INTEL 510 is excluded before the Intel whitelist (first match wins)
        assert_eq!(dev_quirks(b"INTEL SSDSC2MH120A2", b"PPG4"), DevQuirks::NONE);
        assert_eq!(
            dev_quirks(b"INTEL SSDSC2BW240A4", b"DC32"),
            DevQuirks::ZERO_AFTER_TRIM
        );
        assert_eq!(
            dev_quirks(b"ST31500341AS", b"SD17"),
            DevQuirks::NONCQ | DevQuirks::FIRMWARE_WARN
        );
        assert_eq!(dev_quirks(b"ST31500341AS", b"CC1H"), DevQuirks::NONE);
        assert_eq!(
            dev_quirks(b" 2GB ATA Flash Disk", b"ADMA428M"),
            DevQuirks::NODMA
        );
        assert_eq!(
            dev_quirks(b"WDC WD2500JD-00HBB0", b"WD-WMAL71490727"),
            DevQuirks::BROKEN_HPA
        );
        assert_eq!(
            dev_quirks(b"WDC WD2500JD-00HBB0", b"other"),
            DevQuirks::WD_BROKEN_LPM | DevQuirks::NO_FUA
        );
        assert_eq!(DevQuirks::NO_FUA.0, 1 << 29);
        assert_eq!(DEV_QUIRKS.len(), 140);
        assert_eq!(trim_trailing(b"ab  \0"), b"ab");
        assert_eq!(trim_trailing(b"  ab  "), b"  ab");
    }

    fn simple_glob(pat: &[u8], s: &[u8]) -> bool {
        // Reference: recursive matcher for `*`, `?` and literals only.
        match (pat.first(), s.first()) {
            (None, None) => true,
            (Some(b'*'), _) => {
                simple_glob(&pat[1..], s) || (!s.is_empty() && simple_glob(pat, &s[1..]))
            }
            (Some(b'?'), Some(_)) => simple_glob(&pat[1..], &s[1..]),
            (Some(p), Some(c)) if p == c => simple_glob(&pat[1..], &s[1..]),
            _ => false,
        }
    }

    proptest! {
        #[test]
        fn glob_matches_reference(pat in "[ab*?]{0,8}", s in "[ab]{0,8}") {
            prop_assert_eq!(glob_match(pat.as_bytes(), s.as_bytes()), simple_glob(pat.as_bytes(), s.as_bytes()));
        }

        #[test]
        fn literal_matches_only_itself(s in "[a-zA-Z0-9 _-]{0,12}", t in "[a-zA-Z0-9 _-]{0,12}") {
            prop_assert_eq!(glob_match(s.as_bytes(), t.as_bytes()), s == t);
        }

        #[test]
        fn star_prefix(s in "[a-z]{0,8}", t in "[a-z]{0,8}") {
            let mut pat = s.clone().into_bytes();
            pat.push(b'*');
            let mut full = s.clone().into_bytes();
            full.extend_from_slice(t.as_bytes());
            prop_assert!(glob_match(&pat, &full));
        }
    }

    /// `ahci_save_initial_config()`'s if-chain as Linux writes it: the model
    /// [`mask_caps`] is checked against.
    pub(crate) fn linux_cap_fixups(cap: Cap, cap2: Cap2, q: Quirks) -> (Cap, Cap2) {
        let (mut cap, mut cap2) = (cap, cap2);
        if cap.is_set(Cap::S64A) && q.contains(Quirks::BIT32_ONLY) {
            cap = cap.without(Cap::S64A);
        }
        if cap.is_set(Cap::SNCQ) && q.contains(Quirks::NO_NCQ) {
            cap = cap.without(Cap::SNCQ);
        }
        if !cap.is_set(Cap::SNCQ) && q.contains(Quirks::YES_NCQ) {
            cap = cap.with(Cap::SNCQ, 1);
        }
        if cap.is_set(Cap::SPM) && q.contains(Quirks::NO_PMP) {
            cap = cap.without(Cap::SPM);
        }
        if cap.is_set(Cap::SSNTF) && q.contains(Quirks::NO_SNTF) {
            cap = cap.without(Cap::SSNTF);
        }
        if cap2.is_set(Cap2::SDS) && q.contains(Quirks::NO_DEVSLP) {
            cap2 = cap2.without(Cap2::SDS).without(Cap2::SADM);
        }
        if !cap.is_set(Cap::FBSS) && q.contains(Quirks::YES_FBS) {
            cap = cap.with(Cap::FBSS, 1);
        }
        if cap.is_set(Cap::FBSS) && q.contains(Quirks::NO_FBS) {
            cap = cap.without(Cap::FBSS);
        }
        if !cap.is_set(Cap::SALP) && q.contains(Quirks::YES_ALPM) {
            cap = cap.with(Cap::SALP, 1);
        }
        if cap.is_set(Cap::SXS) && q.contains(Quirks::NO_SXS) {
            cap = cap.without(Cap::SXS);
        }
        (cap, cap2)
    }

    proptest! {
        /// The table equals Linux's if-chain, except that `NO_DEVSLP`
        /// clears `SADM` even when `SDS` is already clear (Linux leaves
        /// it; aggressive DevSlp needs both, so nothing reads the difference).
        #[test]
        fn cap_masks_are_linux(cap: u32, cap2: u32, q: u32) {
            let q = Quirks(q);
            let (c, c2) = mask_caps(Cap(cap), Cap2(cap2), q);
            let (lc, lc2) = linux_cap_fixups(Cap(cap), Cap2(cap2), q);
            prop_assert_eq!(c, lc);
            if Cap2(cap2).is_set(Cap2::SDS) || !q.contains(Quirks::NO_DEVSLP) {
                prop_assert_eq!(c2, lc2);
            } else {
                prop_assert_eq!(c2, lc2.without(Cap2::SADM));
            }
        }
    }
}
