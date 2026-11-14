//! Device identity and quirk tables: Linux `e1000_pci_tbl` (`netdev.c`),
//! `enum e1000_boards` / `struct e1000_info` (`e1000.h`, `82571.c`,
//! `ich8lan.c`, `80003es2lan.c`), `enum e1000_mac_type` (`hw.h`) and the
//! `FLAG_*`/`FLAG2_*` bits (`e1000.h`), as data.
//!
//! A PCI id selects a [`Board`]; a board selects a [`BoardInfo`]: the MAC
//! type, the flag set, the default packet buffer allocation and the largest
//! frame the hardware takes. The adjustments Linux's `get_variants`
//! callbacks make from registers (`STATUS.FUNC_1`, `CTRL_EXT.LSECCK`,
//! `FWSM.FW_VALID`) are applied by [`BoardInfo::refine`] once the controller
//! can read them.

use pure_hw::{PciId, flags};

flags! {
    /// Capability, feature and workaround flags, bit-compatible with Linux
    /// `adapter->flags` (`FLAG_*`, bits 0..32) and `adapter->flags2`
    /// (`FLAG2_*`, stored here at bit `32 + n`). One set instead of two so
    /// a quirk check is one expression; the Linux name of each member
    /// records which word it came from.
    pub struct Quirks(u64) {
        /// Has Active Management Technology (take/release hardware control).
        HAS_AMT = 0, "FLAG_HAS_AMT";
        /// NVM is a flash behind the ICH flash interface.
        HAS_FLASH = 1, "FLAG_HAS_FLASH";
        /// Hardware VLAN filter table (`VFTA`) is usable.
        HAS_HW_VLAN_FILTER = 2, "FLAG_HAS_HW_VLAN_FILTER";
        /// Wake on LAN.
        HAS_WOL = 3, "FLAG_HAS_WOL";
        /// `CTRL_EXT.DRV_LOAD` tells firmware the driver is loaded.
        HAS_CTRLEXT_ON_LOAD = 5, "FLAG_HAS_CTRLEXT_ON_LOAD";
        /// `SWSM.DRV_LOAD` tells firmware the driver is loaded (82573).
        HAS_SWSM_ON_LOAD = 6, "FLAG_HAS_SWSM_ON_LOAD";
        /// Jumbo frames supported.
        HAS_JUMBO_FRAMES = 7, "FLAG_HAS_JUMBO_FRAMES";
        /// NVM must not be written.
        READ_ONLY_NVM = 8, "FLAG_READ_ONLY_NVM";
        /// ICH/PCH family.
        IS_ICH = 9, "FLAG_IS_ICH";
        /// MSI-X with the 82574 IVAR scheme.
        HAS_MSIX = 10, "FLAG_HAS_MSIX";
        /// PHY smart power down bit exists.
        HAS_SMART_POWER_DOWN = 11, "FLAG_HAS_SMART_POWER_DOWN";
        /// First port of a quad-port adapter.
        IS_QUAD_PORT_A = 12, "FLAG_IS_QUAD_PORT_A";
        /// Quad-port adapter.
        IS_QUAD_PORT = 13, "FLAG_IS_QUAD_PORT";
        /// IEEE 1588 hardware timestamps.
        HAS_HW_TIMESTAMP = 14, "FLAG_HAS_HW_TIMESTAMP";
        /// APM enable bit lives in `WUC`.
        APME_IN_WUC = 15, "FLAG_APME_IN_WUC";
        /// APM enable bit lives in NVM init control word 3.
        APME_IN_CTRL3 = 16, "FLAG_APME_IN_CTRL3";
        /// Check port B's init control word for APM.
        APME_CHECK_PORT_B = 17, "FLAG_APME_CHECK_PORT_B";
        /// Flow-control pause time must be 0xFFFF (errata).
        DISABLE_FC_PAUSE_TIME = 18, "FLAG_DISABLE_FC_PAUSE_TIME";
        /// No unicast wake filters.
        NO_WAKE_UCAST = 19, "FLAG_NO_WAKE_UCAST";
        /// Manageability pass-through enabled (set at run time).
        MNG_PT_ENABLED = 20, "FLAG_MNG_PT_ENABLED";
        /// A reset of the other port overwrites our locally administered
        /// address (82571 errata): keep a copy in `RAR[14]`.
        RESET_OVERWRITES_LAA = 21, "FLAG_RESET_OVERWRITES_LAA";
        /// `TARC(0)` bit 21 (speed mode) must be set at gigabit and cleared
        /// below (82571/82572 errata).
        TARC_SPEED_MODE_BIT = 22, "FLAG_TARC_SPEED_MODE_BIT";
        /// `TARC(0..2)` bit 0 must be set (80003ES2LAN errata).
        TARC_SET_BIT_ZERO = 23, "FLAG_TARC_SET_BIT_ZERO";
        /// Receiver must be restarted after a link-down (80003ES2LAN).
        RX_NEEDS_RESTART = 24, "FLAG_RX_NEEDS_RESTART";
        /// Run the gig-speed-drop workaround on LSC with link down (ICH8).
        LSC_GIG_SPEED_DROP = 25, "FLAG_LSC_GIG_SPEED_DROP";
        /// Smart power down is enabled (module parameter).
        SMART_POWER_DOWN = 26, "FLAG_SMART_POWER_DOWN";
        /// MSI is in use (run time).
        MSI_ENABLED = 27, "FLAG_MSI_ENABLED";
        /// Force TSO on.
        TSO_FORCE = 29, "FLAG_TSO_FORCE";
        /// A reset is pending (run time).
        RESTART_NOW = 30, "FLAG_RESTART_NOW";
        /// The MSI self-test failed (run time).
        MSI_TEST_FAILED = 31, "FLAG_MSI_TEST_FAILED";

        /// Hardware strips the Ethernet CRC (`RCTL.SECRC`).
        CRC_STRIPPING = 32, "FLAG2_CRC_STRIPPING";
        /// Wakeup is implemented in the PHY (BM/HV wakeup page).
        HAS_PHY_WAKEUP = 33, "FLAG2_HAS_PHY_WAKEUP";
        /// Discarding a multi-descriptor frame (run time).
        IS_DISCARDING = 34, "FLAG2_IS_DISCARDING";
        /// Disable PCIe ASPM L1 (errata).
        DISABLE_ASPM_L1 = 35, "FLAG2_DISABLE_ASPM_L1";
        /// Collision statistics live in the PHY (PCH).
        HAS_PHY_STATS = 36, "FLAG2_HAS_PHY_STATS";
        /// Energy Efficient Ethernet.
        HAS_EEE = 37, "FLAG2_HAS_EEE";
        /// Program `TXDCTL`/`RXDCTL` for DMA bursting.
        DMA_BURST = 38, "FLAG2_DMA_BURST";
        /// Disable PCIe ASPM L0s (errata).
        DISABLE_ASPM_L0S = 39, "FLAG2_DISABLE_ASPM_L0S";
        /// Adaptive interrupt moderation off (run time).
        DISABLE_AIM = 40, "FLAG2_DISABLE_AIM";
        /// Poll the 82574 PHY for a hung state every watchdog tick.
        CHECK_PHY_HANG = 41, "FLAG2_CHECK_PHY_HANG";
        /// Never clear `RCTL.EN` (82574/82583 errata).
        NO_DISABLE_RX = 42, "FLAG2_NO_DISABLE_RX";
        /// Read the tail back after writing it (82579 with ME).
        PCIM2PCI_ARBITER_WA = 43, "FLAG2_PCIM2PCI_ARBITER_WA";
        /// Default CRC stripping on.
        DFLT_CRC_STRIPPING = 44, "FLAG2_DFLT_CRC_STRIPPING";
        /// Check for a stuck Rx timestamp (run time).
        CHECK_RX_HWTSTAMP = 45, "FLAG2_CHECK_RX_HWTSTAMP";
        /// `SYSTIM` overflows quickly on this part.
        CHECK_SYSTIM_OVERFLOW = 46, "FLAG2_CHECK_SYSTIM_OVERFLOW";
        /// S0ix entry/exit flows.
        ENABLE_S0IX_FLOWS = 47, "FLAG2_ENABLE_S0IX_FLOWS";
        /// Disable Kumeran K1.
        DISABLE_K1 = 48, "FLAG2_DISABLE_K1";
    }
}

/// `enum e1000_mac_type`, with Linux's ordering (the code compares with
/// `>=` in many places).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
#[allow(missing_docs)]
pub enum MacType {
    I82571 = 0,
    I82572,
    I82573,
    I82574,
    I82583,
    I80003es2lan,
    Ich8lan,
    Ich9lan,
    Ich10lan,
    Pchlan,
    Pch2lan,
    PchLpt,
    PchSpt,
    PchCnp,
    PchTgp,
    PchAdp,
    PchMtp,
    PchLnp,
    PchPtp,
    PchNvp,
}

impl MacType {
    /// Which source file in Linux owns this MAC.
    #[must_use]
    pub const fn family(self) -> Family {
        match self {
            Self::I82571 | Self::I82572 | Self::I82573 | Self::I82574 | Self::I82583 => {
                Family::I82571
            }
            Self::I80003es2lan => Family::Es2lan,
            _ => Family::Ich8lan,
        }
    }
    /// 82573/82574/82583: the three that share the `EXTCNF_CTRL` MDIO
    /// ownership semaphore and the flash-hw NVM option.
    #[must_use]
    pub const fn is_82573_class(self) -> bool {
        matches!(self, Self::I82573 | Self::I82574 | Self::I82583)
    }
    /// 82574/82583: BM PHY, `EXTCNF_CTRL` semaphore for PHY and NVM.
    #[must_use]
    pub const fn is_82574_class(self) -> bool {
        matches!(self, Self::I82574 | Self::I82583)
    }
    /// PCH and later (82577+ PHYs, HV register access).
    #[must_use]
    pub const fn is_pch(self) -> bool {
        matches!(self.family(), Family::Ich8lan) && (self as u8) >= (Self::Pchlan as u8)
    }
}

/// The three Linux source files a MAC type dispatches to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Family {
    /// `82571.c`: 82571/82572/82573/82574/82583.
    I82571,
    /// `80003es2lan.c`.
    Es2lan,
    /// `ich8lan.c`: ICH8/9/10, PCH and later.
    Ich8lan,
}

/// `enum e1000_media_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MediaType {
    /// Copper (a PHY on MDIO).
    Copper,
    /// Fiber (TXCW/RXCW).
    Fiber,
    /// Internal SerDes.
    InternalSerdes,
}

/// `enum e1000_phy_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
#[allow(missing_docs)]
pub enum PhyType {
    #[default]
    Unknown,
    None,
    M88,
    Igp,
    Igp2,
    Gg82563,
    Igp3,
    Ife,
    Bm,
    I82578,
    I82577,
    I82579,
    I217,
}

/// `enum e1000_boards`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum Board {
    I82571,
    I82572,
    I82573,
    I82574,
    I82583,
    I80003es2lan,
    Ich8lan,
    Ich9lan,
    Ich10lan,
    Pchlan,
    Pch2lan,
    PchLpt,
    PchSpt,
    PchCnp,
    PchTgp,
    PchAdp,
    PchMtp,
    PchPtp,
}

/// `struct e1000_info`: what a board starts with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoardInfo {
    /// MAC type.
    pub mac: MacType,
    /// Flags (`.flags` and `.flags2`).
    pub quirks: Quirks,
    /// Default packet buffer allocation in KiB (`.pba`).
    pub pba: u32,
    /// Largest frame the hardware takes, in bytes (`.max_hw_frame_size`).
    pub max_hw_frame_size: u32,
}

/// `VLAN_ETH_FRAME_LEN + ETH_FCS_LEN`: the largest standard frame.
pub const VLAN_ETH_FRAME_LEN_FCS: u32 = 1518 + 4;
/// `DEFAULT_JUMBO`.
pub const DEFAULT_JUMBO: u32 = 9234;

use Quirks as Q;

impl Board {
    /// The `e1000_<board>_info` table entry.
    #[must_use]
    pub const fn info(self) -> BoardInfo {
        let ich_common = Q::IS_ICH
            .with(Q::HAS_WOL)
            .with(Q::HAS_CTRLEXT_ON_LOAD)
            .with(Q::HAS_AMT)
            .with(Q::HAS_FLASH)
            .with(Q::APME_IN_WUC);
        let pch_lpt_common = ich_common
            .with(Q::HAS_HW_TIMESTAMP)
            .with(Q::HAS_JUMBO_FRAMES)
            .with(Q::HAS_PHY_STATS)
            .with(Q::HAS_EEE);
        match self {
            // 82571.c
            Board::I82571 => BoardInfo {
                mac: MacType::I82571,
                quirks: Q::HAS_HW_VLAN_FILTER
                    .with(Q::HAS_JUMBO_FRAMES)
                    .with(Q::HAS_WOL)
                    .with(Q::APME_IN_CTRL3)
                    .with(Q::HAS_CTRLEXT_ON_LOAD)
                    .with(Q::HAS_SMART_POWER_DOWN)
                    .with(Q::RESET_OVERWRITES_LAA)
                    .with(Q::TARC_SPEED_MODE_BIT)
                    .with(Q::APME_CHECK_PORT_B)
                    .with(Q::DISABLE_ASPM_L1)
                    .with(Q::DMA_BURST),
                pba: 38,
                max_hw_frame_size: DEFAULT_JUMBO,
            },
            Board::I82572 => BoardInfo {
                mac: MacType::I82572,
                quirks: Q::HAS_HW_VLAN_FILTER
                    .with(Q::HAS_JUMBO_FRAMES)
                    .with(Q::HAS_WOL)
                    .with(Q::APME_IN_CTRL3)
                    .with(Q::HAS_CTRLEXT_ON_LOAD)
                    .with(Q::TARC_SPEED_MODE_BIT)
                    .with(Q::DISABLE_ASPM_L1)
                    .with(Q::DMA_BURST),
                pba: 38,
                max_hw_frame_size: DEFAULT_JUMBO,
            },
            Board::I82573 => BoardInfo {
                mac: MacType::I82573,
                quirks: Q::HAS_HW_VLAN_FILTER
                    .with(Q::HAS_WOL)
                    .with(Q::APME_IN_CTRL3)
                    .with(Q::HAS_SMART_POWER_DOWN)
                    .with(Q::HAS_AMT)
                    .with(Q::HAS_SWSM_ON_LOAD)
                    .with(Q::DISABLE_ASPM_L1)
                    .with(Q::DISABLE_ASPM_L0S),
                pba: 20,
                max_hw_frame_size: VLAN_ETH_FRAME_LEN_FCS,
            },
            Board::I82574 => BoardInfo {
                mac: MacType::I82574,
                quirks: Q::HAS_HW_VLAN_FILTER
                    .with(Q::HAS_MSIX)
                    .with(Q::HAS_JUMBO_FRAMES)
                    .with(Q::HAS_WOL)
                    .with(Q::HAS_HW_TIMESTAMP)
                    .with(Q::APME_IN_CTRL3)
                    .with(Q::HAS_SMART_POWER_DOWN)
                    .with(Q::HAS_AMT)
                    .with(Q::HAS_CTRLEXT_ON_LOAD)
                    .with(Q::CHECK_PHY_HANG)
                    .with(Q::DISABLE_ASPM_L0S)
                    .with(Q::DISABLE_ASPM_L1)
                    .with(Q::NO_DISABLE_RX)
                    .with(Q::DMA_BURST)
                    .with(Q::CHECK_SYSTIM_OVERFLOW),
                pba: 32,
                max_hw_frame_size: DEFAULT_JUMBO,
            },
            Board::I82583 => BoardInfo {
                mac: MacType::I82583,
                quirks: Q::HAS_HW_VLAN_FILTER
                    .with(Q::HAS_WOL)
                    .with(Q::HAS_HW_TIMESTAMP)
                    .with(Q::APME_IN_CTRL3)
                    .with(Q::HAS_SMART_POWER_DOWN)
                    .with(Q::HAS_AMT)
                    .with(Q::HAS_JUMBO_FRAMES)
                    .with(Q::HAS_CTRLEXT_ON_LOAD)
                    .with(Q::DISABLE_ASPM_L0S)
                    .with(Q::DISABLE_ASPM_L1)
                    .with(Q::NO_DISABLE_RX)
                    .with(Q::CHECK_SYSTIM_OVERFLOW),
                pba: 32,
                max_hw_frame_size: DEFAULT_JUMBO,
            },
            // 80003es2lan.c
            Board::I80003es2lan => BoardInfo {
                mac: MacType::I80003es2lan,
                quirks: Q::HAS_HW_VLAN_FILTER
                    .with(Q::HAS_JUMBO_FRAMES)
                    .with(Q::HAS_WOL)
                    .with(Q::APME_IN_CTRL3)
                    .with(Q::HAS_CTRLEXT_ON_LOAD)
                    .with(Q::RX_NEEDS_RESTART)
                    .with(Q::TARC_SET_BIT_ZERO)
                    .with(Q::APME_CHECK_PORT_B)
                    .with(Q::DISABLE_FC_PAUSE_TIME)
                    .with(Q::DMA_BURST),
                pba: 38,
                max_hw_frame_size: DEFAULT_JUMBO,
            },
            // ich8lan.c
            Board::Ich8lan => BoardInfo {
                mac: MacType::Ich8lan,
                quirks: ich_common,
                pba: 8,
                max_hw_frame_size: VLAN_ETH_FRAME_LEN_FCS,
            },
            Board::Ich9lan => BoardInfo {
                mac: MacType::Ich9lan,
                quirks: ich_common.with(Q::HAS_JUMBO_FRAMES),
                pba: 18,
                max_hw_frame_size: DEFAULT_JUMBO,
            },
            Board::Ich10lan => BoardInfo {
                mac: MacType::Ich10lan,
                quirks: ich_common.with(Q::HAS_JUMBO_FRAMES),
                pba: 18,
                max_hw_frame_size: DEFAULT_JUMBO,
            },
            Board::Pchlan => BoardInfo {
                mac: MacType::Pchlan,
                quirks: ich_common
                    .with(Q::HAS_JUMBO_FRAMES)
                    .with(Q::DISABLE_FC_PAUSE_TIME)
                    .with(Q::HAS_PHY_STATS),
                pba: 26,
                max_hw_frame_size: 4096,
            },
            Board::Pch2lan => BoardInfo {
                mac: MacType::Pch2lan,
                quirks: pch_lpt_common.with(Q::CHECK_SYSTIM_OVERFLOW),
                pba: 26,
                max_hw_frame_size: 9022,
            },
            Board::PchLpt => BoardInfo {
                mac: MacType::PchLpt,
                quirks: pch_lpt_common.with(Q::CHECK_SYSTIM_OVERFLOW),
                pba: 26,
                max_hw_frame_size: 9022,
            },
            Board::PchSpt => BoardInfo {
                mac: MacType::PchSpt,
                quirks: pch_lpt_common,
                pba: 26,
                max_hw_frame_size: 9022,
            },
            Board::PchCnp => BoardInfo {
                mac: MacType::PchCnp,
                quirks: pch_lpt_common,
                pba: 26,
                max_hw_frame_size: 9022,
            },
            Board::PchTgp => BoardInfo {
                mac: MacType::PchTgp,
                quirks: pch_lpt_common,
                pba: 26,
                max_hw_frame_size: 9022,
            },
            Board::PchAdp => BoardInfo {
                mac: MacType::PchAdp,
                quirks: pch_lpt_common,
                pba: 26,
                max_hw_frame_size: 9022,
            },
            Board::PchMtp => BoardInfo {
                mac: MacType::PchMtp,
                quirks: pch_lpt_common,
                pba: 26,
                max_hw_frame_size: 9022,
            },
            Board::PchPtp => BoardInfo {
                mac: MacType::PchPtp,
                quirks: pch_lpt_common,
                pba: 26,
                max_hw_frame_size: 9022,
            },
        }
    }
}

/// Intel's PCI vendor id.
pub const VENDOR_INTEL: u16 = 0x8086;

/// Device ids (`E1000_DEV_ID_*`, `hw.h`).
pub mod dev_id {
    #![allow(missing_docs)]
    pub const I82571EB_COPPER: u16 = 0x105E;
    pub const I82571EB_FIBER: u16 = 0x105F;
    pub const I82571EB_SERDES: u16 = 0x1060;
    pub const I82571EB_QUAD_COPPER: u16 = 0x10A4;
    pub const I82571PT_QUAD_COPPER: u16 = 0x10D5;
    pub const I82571EB_QUAD_FIBER: u16 = 0x10A5;
    pub const I82571EB_QUAD_COPPER_LP: u16 = 0x10BC;
    pub const I82571EB_SERDES_DUAL: u16 = 0x10D9;
    pub const I82571EB_SERDES_QUAD: u16 = 0x10DA;
    pub const I82572EI_COPPER: u16 = 0x107D;
    pub const I82572EI_FIBER: u16 = 0x107E;
    pub const I82572EI_SERDES: u16 = 0x107F;
    pub const I82572EI: u16 = 0x10B9;
    pub const I82573E: u16 = 0x108B;
    pub const I82573E_IAMT: u16 = 0x108C;
    pub const I82573L: u16 = 0x109A;
    pub const I82574L: u16 = 0x10D3;
    pub const I82574LA: u16 = 0x10F6;
    pub const I82583V: u16 = 0x150C;
    pub const I80003ES2LAN_COPPER_DPT: u16 = 0x1096;
    pub const I80003ES2LAN_SERDES_DPT: u16 = 0x1098;
    pub const I80003ES2LAN_COPPER_SPT: u16 = 0x10BA;
    pub const I80003ES2LAN_SERDES_SPT: u16 = 0x10BB;
    pub const ICH8_82567V_3: u16 = 0x1501;
    pub const ICH8_IGP_M_AMT: u16 = 0x1049;
    pub const ICH8_IGP_AMT: u16 = 0x104A;
    pub const ICH8_IGP_C: u16 = 0x104B;
    pub const ICH8_IFE: u16 = 0x104C;
    pub const ICH8_IFE_GT: u16 = 0x10C4;
    pub const ICH8_IFE_G: u16 = 0x10C5;
    pub const ICH8_IGP_M: u16 = 0x104D;
    pub const ICH9_IGP_AMT: u16 = 0x10BD;
    pub const ICH9_BM: u16 = 0x10E5;
    pub const ICH9_IGP_M_AMT: u16 = 0x10F5;
    pub const ICH9_IGP_M: u16 = 0x10BF;
    pub const ICH9_IGP_M_V: u16 = 0x10CB;
    pub const ICH9_IGP_C: u16 = 0x294C;
    pub const ICH9_IFE: u16 = 0x10C0;
    pub const ICH9_IFE_GT: u16 = 0x10C3;
    pub const ICH9_IFE_G: u16 = 0x10C2;
    pub const ICH10_R_BM_LM: u16 = 0x10CC;
    pub const ICH10_R_BM_LF: u16 = 0x10CD;
    pub const ICH10_R_BM_V: u16 = 0x10CE;
    pub const ICH10_D_BM_LM: u16 = 0x10DE;
    pub const ICH10_D_BM_LF: u16 = 0x10DF;
    pub const ICH10_D_BM_V: u16 = 0x1525;
    pub const PCH_M_HV_LM: u16 = 0x10EA;
    pub const PCH_M_HV_LC: u16 = 0x10EB;
    pub const PCH_D_HV_DM: u16 = 0x10EF;
    pub const PCH_D_HV_DC: u16 = 0x10F0;
    pub const PCH2_LV_LM: u16 = 0x1502;
    pub const PCH2_LV_V: u16 = 0x1503;
    pub const PCH_LPT_I217_LM: u16 = 0x153A;
    pub const PCH_LPT_I217_V: u16 = 0x153B;
    pub const PCH_LPTLP_I218_LM: u16 = 0x155A;
    pub const PCH_LPTLP_I218_V: u16 = 0x1559;
    pub const PCH_I218_LM2: u16 = 0x15A0;
    pub const PCH_I218_V2: u16 = 0x15A1;
    pub const PCH_I218_LM3: u16 = 0x15A2;
    pub const PCH_I218_V3: u16 = 0x15A3;
    pub const PCH_SPT_I219_LM: u16 = 0x156F;
    pub const PCH_SPT_I219_V: u16 = 0x1570;
    pub const PCH_SPT_I219_LM2: u16 = 0x15B7;
    pub const PCH_SPT_I219_V2: u16 = 0x15B8;
    pub const PCH_LBG_I219_LM3: u16 = 0x15B9;
    pub const PCH_SPT_I219_LM4: u16 = 0x15D7;
    pub const PCH_SPT_I219_V4: u16 = 0x15D8;
    pub const PCH_SPT_I219_LM5: u16 = 0x15E3;
    pub const PCH_SPT_I219_V5: u16 = 0x15D6;
    pub const PCH_CNP_I219_LM6: u16 = 0x15BD;
    pub const PCH_CNP_I219_V6: u16 = 0x15BE;
    pub const PCH_CNP_I219_LM7: u16 = 0x15BB;
    pub const PCH_CNP_I219_V7: u16 = 0x15BC;
    pub const PCH_ICP_I219_LM8: u16 = 0x15DF;
    pub const PCH_ICP_I219_V8: u16 = 0x15E0;
    pub const PCH_ICP_I219_LM9: u16 = 0x15E1;
    pub const PCH_ICP_I219_V9: u16 = 0x15E2;
    pub const PCH_CMP_I219_LM10: u16 = 0x0D4E;
    pub const PCH_CMP_I219_V10: u16 = 0x0D4F;
    pub const PCH_CMP_I219_LM11: u16 = 0x0D4C;
    pub const PCH_CMP_I219_V11: u16 = 0x0D4D;
    pub const PCH_CMP_I219_LM12: u16 = 0x0D53;
    pub const PCH_CMP_I219_V12: u16 = 0x0D55;
    pub const PCH_TGP_I219_LM13: u16 = 0x15FB;
    pub const PCH_TGP_I219_V13: u16 = 0x15FC;
    pub const PCH_TGP_I219_LM14: u16 = 0x15F9;
    pub const PCH_TGP_I219_V14: u16 = 0x15FA;
    pub const PCH_TGP_I219_LM15: u16 = 0x15F4;
    pub const PCH_TGP_I219_V15: u16 = 0x15F5;
    pub const PCH_RPL_I219_LM23: u16 = 0x0DC5;
    pub const PCH_RPL_I219_V23: u16 = 0x0DC6;
    pub const PCH_ADP_I219_LM16: u16 = 0x1A1E;
    pub const PCH_ADP_I219_V16: u16 = 0x1A1F;
    pub const PCH_ADP_I219_LM17: u16 = 0x1A1C;
    pub const PCH_ADP_I219_V17: u16 = 0x1A1D;
    pub const PCH_RPL_I219_LM22: u16 = 0x0DC7;
    pub const PCH_RPL_I219_V22: u16 = 0x0DC8;
    pub const PCH_MTP_I219_LM18: u16 = 0x550A;
    pub const PCH_MTP_I219_V18: u16 = 0x550B;
    pub const PCH_ADP_I219_LM19: u16 = 0x550C;
    pub const PCH_ADP_I219_V19: u16 = 0x550D;
    pub const PCH_LNP_I219_LM20: u16 = 0x550E;
    pub const PCH_LNP_I219_V20: u16 = 0x550F;
    pub const PCH_LNP_I219_LM21: u16 = 0x5510;
    pub const PCH_LNP_I219_V21: u16 = 0x5511;
    pub const PCH_ARL_I219_LM24: u16 = 0x57A0;
    pub const PCH_ARL_I219_V24: u16 = 0x57A1;
    pub const PCH_PTP_I219_LM25: u16 = 0x57B3;
    pub const PCH_PTP_I219_V25: u16 = 0x57B4;
    pub const PCH_PTP_I219_LM27: u16 = 0x57B7;
    pub const PCH_PTP_I219_V27: u16 = 0x57B8;
    pub const PCH_NVL_I219_LM29: u16 = 0x57B9;
    pub const PCH_NVL_I219_V29: u16 = 0x57BA;
}

use dev_id as d;

/// `e1000_pci_tbl` (`netdev.c`), in Linux's order.
pub const PCI_ID_TABLE: &[(u16, Board)] = &[
    (d::I82571EB_COPPER, Board::I82571),
    (d::I82571EB_FIBER, Board::I82571),
    (d::I82571EB_QUAD_COPPER, Board::I82571),
    (d::I82571EB_QUAD_COPPER_LP, Board::I82571),
    (d::I82571EB_QUAD_FIBER, Board::I82571),
    (d::I82571EB_SERDES, Board::I82571),
    (d::I82571EB_SERDES_DUAL, Board::I82571),
    (d::I82571EB_SERDES_QUAD, Board::I82571),
    (d::I82571PT_QUAD_COPPER, Board::I82571),
    (d::I82572EI, Board::I82572),
    (d::I82572EI_COPPER, Board::I82572),
    (d::I82572EI_FIBER, Board::I82572),
    (d::I82572EI_SERDES, Board::I82572),
    (d::I82573E, Board::I82573),
    (d::I82573E_IAMT, Board::I82573),
    (d::I82573L, Board::I82573),
    (d::I82574L, Board::I82574),
    (d::I82574LA, Board::I82574),
    (d::I82583V, Board::I82583),
    (d::I80003ES2LAN_COPPER_DPT, Board::I80003es2lan),
    (d::I80003ES2LAN_COPPER_SPT, Board::I80003es2lan),
    (d::I80003ES2LAN_SERDES_DPT, Board::I80003es2lan),
    (d::I80003ES2LAN_SERDES_SPT, Board::I80003es2lan),
    (d::ICH8_IFE, Board::Ich8lan),
    (d::ICH8_IFE_G, Board::Ich8lan),
    (d::ICH8_IFE_GT, Board::Ich8lan),
    (d::ICH8_IGP_AMT, Board::Ich8lan),
    (d::ICH8_IGP_C, Board::Ich8lan),
    (d::ICH8_IGP_M, Board::Ich8lan),
    (d::ICH8_IGP_M_AMT, Board::Ich8lan),
    (d::ICH8_82567V_3, Board::Ich8lan),
    (d::ICH9_IFE, Board::Ich9lan),
    (d::ICH9_IFE_G, Board::Ich9lan),
    (d::ICH9_IFE_GT, Board::Ich9lan),
    (d::ICH9_IGP_AMT, Board::Ich9lan),
    (d::ICH9_IGP_C, Board::Ich9lan),
    (d::ICH9_BM, Board::Ich9lan),
    (d::ICH9_IGP_M, Board::Ich9lan),
    (d::ICH9_IGP_M_AMT, Board::Ich9lan),
    (d::ICH9_IGP_M_V, Board::Ich9lan),
    (d::ICH10_R_BM_LM, Board::Ich9lan),
    (d::ICH10_R_BM_LF, Board::Ich9lan),
    (d::ICH10_R_BM_V, Board::Ich9lan),
    (d::ICH10_D_BM_LM, Board::Ich10lan),
    (d::ICH10_D_BM_LF, Board::Ich10lan),
    (d::ICH10_D_BM_V, Board::Ich10lan),
    (d::PCH_M_HV_LM, Board::Pchlan),
    (d::PCH_M_HV_LC, Board::Pchlan),
    (d::PCH_D_HV_DM, Board::Pchlan),
    (d::PCH_D_HV_DC, Board::Pchlan),
    (d::PCH2_LV_LM, Board::Pch2lan),
    (d::PCH2_LV_V, Board::Pch2lan),
    (d::PCH_LPT_I217_LM, Board::PchLpt),
    (d::PCH_LPT_I217_V, Board::PchLpt),
    (d::PCH_LPTLP_I218_LM, Board::PchLpt),
    (d::PCH_LPTLP_I218_V, Board::PchLpt),
    (d::PCH_I218_LM2, Board::PchLpt),
    (d::PCH_I218_V2, Board::PchLpt),
    (d::PCH_I218_LM3, Board::PchLpt),
    (d::PCH_I218_V3, Board::PchLpt),
    (d::PCH_SPT_I219_LM, Board::PchSpt),
    (d::PCH_SPT_I219_V, Board::PchSpt),
    (d::PCH_SPT_I219_LM2, Board::PchSpt),
    (d::PCH_SPT_I219_V2, Board::PchSpt),
    (d::PCH_LBG_I219_LM3, Board::PchSpt),
    (d::PCH_SPT_I219_LM4, Board::PchSpt),
    (d::PCH_SPT_I219_V4, Board::PchSpt),
    (d::PCH_SPT_I219_LM5, Board::PchSpt),
    (d::PCH_SPT_I219_V5, Board::PchSpt),
    (d::PCH_CNP_I219_LM6, Board::PchCnp),
    (d::PCH_CNP_I219_V6, Board::PchCnp),
    (d::PCH_CNP_I219_LM7, Board::PchCnp),
    (d::PCH_CNP_I219_V7, Board::PchCnp),
    (d::PCH_ICP_I219_LM8, Board::PchCnp),
    (d::PCH_ICP_I219_V8, Board::PchCnp),
    (d::PCH_ICP_I219_LM9, Board::PchCnp),
    (d::PCH_ICP_I219_V9, Board::PchCnp),
    (d::PCH_CMP_I219_LM10, Board::PchCnp),
    (d::PCH_CMP_I219_V10, Board::PchCnp),
    (d::PCH_CMP_I219_LM11, Board::PchCnp),
    (d::PCH_CMP_I219_V11, Board::PchCnp),
    (d::PCH_CMP_I219_LM12, Board::PchSpt),
    (d::PCH_CMP_I219_V12, Board::PchSpt),
    (d::PCH_TGP_I219_LM13, Board::PchTgp),
    (d::PCH_TGP_I219_V13, Board::PchTgp),
    (d::PCH_TGP_I219_LM14, Board::PchTgp),
    (d::PCH_TGP_I219_V14, Board::PchTgp),
    (d::PCH_TGP_I219_LM15, Board::PchTgp),
    (d::PCH_TGP_I219_V15, Board::PchTgp),
    (d::PCH_RPL_I219_LM23, Board::PchAdp),
    (d::PCH_RPL_I219_V23, Board::PchAdp),
    (d::PCH_ADP_I219_LM16, Board::PchAdp),
    (d::PCH_ADP_I219_V16, Board::PchAdp),
    (d::PCH_ADP_I219_LM17, Board::PchAdp),
    (d::PCH_ADP_I219_V17, Board::PchAdp),
    (d::PCH_RPL_I219_LM22, Board::PchAdp),
    (d::PCH_RPL_I219_V22, Board::PchAdp),
    (d::PCH_ADP_I219_LM19, Board::PchAdp),
    (d::PCH_ADP_I219_V19, Board::PchAdp),
    (d::PCH_MTP_I219_LM18, Board::PchMtp),
    (d::PCH_MTP_I219_V18, Board::PchMtp),
    (d::PCH_LNP_I219_LM20, Board::PchMtp),
    (d::PCH_LNP_I219_V20, Board::PchMtp),
    (d::PCH_LNP_I219_LM21, Board::PchMtp),
    (d::PCH_LNP_I219_V21, Board::PchMtp),
    (d::PCH_ARL_I219_LM24, Board::PchMtp),
    (d::PCH_ARL_I219_V24, Board::PchMtp),
    (d::PCH_PTP_I219_LM25, Board::PchPtp),
    (d::PCH_PTP_I219_V25, Board::PchPtp),
    (d::PCH_PTP_I219_LM27, Board::PchPtp),
    (d::PCH_PTP_I219_V27, Board::PchPtp),
    (d::PCH_NVL_I219_LM29, Board::PchPtp),
    (d::PCH_NVL_I219_V29, Board::PchPtp),
];

/// Which board a PCI id binds to (`pci_match_id()` over `e1000_pci_tbl`).
#[must_use]
pub fn board_for(id: PciId) -> Option<Board> {
    if id.vendor != VENDOR_INTEL {
        return None;
    }
    PCI_ID_TABLE
        .iter()
        .find(|(dev, _)| *dev == id.device)
        .map(|(_, b)| *b)
}

/// The media type a device id implies (`e1000_init_mac_params_82571()`,
/// `e1000_init_mac_params_80003es2lan()`; ICH parts are all copper).
#[must_use]
pub const fn media_for(device: u16) -> MediaType {
    match device {
        d::I82571EB_FIBER | d::I82572EI_FIBER | d::I82571EB_QUAD_FIBER => MediaType::Fiber,
        d::I82571EB_SERDES
        | d::I82571EB_SERDES_DUAL
        | d::I82571EB_SERDES_QUAD
        | d::I82572EI_SERDES
        | d::I80003ES2LAN_SERDES_DPT
        | d::I80003ES2LAN_SERDES_SPT => MediaType::InternalSerdes,
        _ => MediaType::Copper,
    }
}

/// Is this a quad-port 82571 (`e1000_get_variants_82571()`)?
#[must_use]
pub const fn is_quad_port_82571(device: u16) -> bool {
    matches!(
        device,
        d::I82571EB_QUAD_COPPER
            | d::I82571EB_QUAD_FIBER
            | d::I82571EB_QUAD_COPPER_LP
            | d::I82571PT_QUAD_COPPER
    )
}

/// What `Controller::new` has read from the device that the `get_variants`
/// callbacks key on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Probe {
    /// `STATUS.FUNC_1`: this is port B.
    pub is_port_b: bool,
    /// `CTRL_EXT.LSECCK`: MACsec enabled in NVM (needed for jumbo frames
    /// on 82579+).
    pub lseccck: bool,
    /// `FWSM.FW_VALID`: firmware established a valid mode (ME present).
    pub fw_valid: bool,
    /// The PHY type, once known (`Unknown` before PHY probing).
    pub phy: PhyType,
    /// Is this the first quad port seen (Linux `global_quad_port_a`)? The
    /// caller tracks this across ports; `false` is the conservative value.
    pub quad_port_a: bool,
}

impl BoardInfo {
    /// Apply the register-driven adjustments of Linux's `get_variants`
    /// callbacks (`e1000_get_variants_82571()`, `e1000_get_variants_ich8lan()`).
    #[must_use]
    pub fn refine(mut self, device: u16, probe: Probe) -> Self {
        match self.mac.family() {
            Family::I82571 => {
                if is_quad_port_82571(device) {
                    self.quirks |= Q::IS_QUAD_PORT;
                    if probe.quad_port_a {
                        self.quirks |= Q::IS_QUAD_PORT_A;
                    }
                }
                match self.mac {
                    MacType::I82571 => {
                        // these dual ports don't have WoL on port B at all
                        if matches!(
                            device,
                            d::I82571EB_FIBER | d::I82571EB_SERDES | d::I82571EB_COPPER
                        ) && probe.is_port_b
                        {
                            self.quirks = self.quirks.without(Q::HAS_WOL);
                        }
                        // quad ports only support WoL on port A
                        if self.quirks.contains(Q::IS_QUAD_PORT)
                            && !self.quirks.contains(Q::IS_QUAD_PORT_A)
                        {
                            self.quirks = self.quirks.without(Q::HAS_WOL);
                        }
                        if device == d::I82571EB_SERDES_QUAD {
                            self.quirks = self.quirks.without(Q::HAS_WOL);
                        }
                    }
                    MacType::I82573 if device == d::I82573L => {
                        self.quirks |= Q::HAS_JUMBO_FRAMES;
                        self.max_hw_frame_size = DEFAULT_JUMBO;
                    }
                    _ => {}
                }
            }
            Family::Ich8lan => {
                // Disable Jumbo Frame support on parts with Intel 10/100 PHY
                // or on parts with MACsec enabled in NVM.
                if probe.phy == PhyType::Ife || (self.mac >= MacType::Pch2lan && !probe.lseccck) {
                    self.quirks = self.quirks.without(Q::HAS_JUMBO_FRAMES);
                    self.max_hw_frame_size = VLAN_ETH_FRAME_LEN_FCS;
                }
                if self.mac == MacType::Ich8lan && probe.phy != PhyType::Ife {
                    self.quirks |= Q::LSC_GIG_SPEED_DROP;
                }
                // Enable workaround for 82579 w/ ME enabled
                if self.mac == MacType::Pch2lan && probe.fw_valid {
                    self.quirks |= Q::PCIM2PCI_ARBITER_WA;
                }
            }
            Family::Es2lan => {}
        }
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn qemu_82574l_binds_to_board_82574() {
        let id = PciId::new(VENDOR_INTEL, d::I82574L);
        let b = board_for(id).unwrap();
        assert_eq!(b, Board::I82574);
        let info = b.info();
        assert_eq!(info.mac, MacType::I82574);
        assert!(
            info.quirks
                .contains(Q::HAS_MSIX | Q::DMA_BURST | Q::NO_DISABLE_RX)
        );
        assert!(!info.quirks.contains(Q::IS_ICH));
        assert_eq!(info.pba, 32);
        assert_eq!(media_for(d::I82574L), MediaType::Copper);
        assert!(board_for(PciId::new(0x1b36, 0x0010)).is_none());
        assert!(board_for(PciId::new(VENDOR_INTEL, 0x1234)).is_none());
    }

    #[test]
    fn table_has_every_linux_row_once() {
        assert_eq!(PCI_ID_TABLE.len(), 113);
        for (i, (dev, _)) in PCI_ID_TABLE.iter().enumerate() {
            assert!(
                !PCI_ID_TABLE[..i].iter().any(|(d, _)| d == dev),
                "{dev:#x} duplicated"
            );
        }
    }

    #[test]
    fn flag_bits_match_linux() {
        assert_eq!(Q::HAS_AMT.0, 1);
        assert_eq!(Q::MSI_TEST_FAILED.0, 1 << 31);
        assert_eq!(Q::CRC_STRIPPING.0, 1 << 32);
        assert_eq!(Q::DISABLE_K1.0, 1 << 48);
        assert_eq!(Q::ALL.len(), 47);
        assert_eq!(Q::ALL[0].2, "FLAG_HAS_AMT");
        assert_eq!(Q::ALL[30].2, "FLAG2_CRC_STRIPPING");
    }

    #[test]
    fn refine_follows_get_variants() {
        let probe = Probe {
            is_port_b: true,
            ..Probe::default()
        };
        let i = Board::I82571.info().refine(d::I82571EB_COPPER, probe);
        assert!(!i.quirks.contains(Q::HAS_WOL));
        let i = Board::I82571
            .info()
            .refine(d::I82571EB_COPPER, Probe::default());
        assert!(i.quirks.contains(Q::HAS_WOL));
        let i = Board::I82571
            .info()
            .refine(d::I82571EB_QUAD_COPPER, Probe::default());
        assert!(i.quirks.contains(Q::IS_QUAD_PORT) && !i.quirks.contains(Q::HAS_WOL));
        let i = Board::I82573.info().refine(d::I82573L, Probe::default());
        assert!(i.quirks.contains(Q::HAS_JUMBO_FRAMES));
        assert_eq!(i.max_hw_frame_size, DEFAULT_JUMBO);
        let i = Board::Pch2lan.info().refine(
            d::PCH2_LV_LM,
            Probe {
                fw_valid: true,
                lseccck: false,
                phy: PhyType::I82579,
                ..Probe::default()
            },
        );
        assert!(i.quirks.contains(Q::PCIM2PCI_ARBITER_WA));
        assert!(!i.quirks.contains(Q::HAS_JUMBO_FRAMES));
        let i = Board::Ich8lan.info().refine(
            d::ICH8_IGP_C,
            Probe {
                phy: PhyType::Igp3,
                ..Probe::default()
            },
        );
        assert!(i.quirks.contains(Q::LSC_GIG_SPEED_DROP));
        assert!(MacType::PchLpt.is_pch() && !MacType::Ich10lan.is_pch());
        assert!(MacType::PchLpt >= MacType::Pchlan);
    }
}
