//! Device identity and per-generation data: Linux `ixgbe_pci_tbl`
//! (`ixgbe_main.c`), `enum ixgbe_mac_type` and the `ixgbe_info` /
//! `mvals` tables (`ixgbe_82599.c`, `ixgbe_x540.c`, `ixgbe_x550.c`), the
//! `*_get_media_type_*()` switches on the device id, and the capability
//! bits `ixgbe_sw_init()` sets.
//!
//! Linux keeps one `struct ixgbe_info` of function pointers per MAC and a
//! `mvals` array of register offsets and bit positions per MAC. Here both
//! are one [`MacInfo`] row per [`MacType`] ([`MacType::info`]): which
//! reset variant, which semaphore protocol, how the NVM is reached, which
//! checksum, where `EEC`/`SWSM`/`SW_FW_SYNC`/`I2CCTL` live, the table
//! sizes. A PCI id selects the MAC and the medium ([`board_for`]); the
//! controller never asks "which MAC am I" in an `if` again.

use core::time::Duration;

use hw::pci::vendor::INTEL;
use hw::time::ms;
use hw::{PciKey, Reg, flags};

use crate::regs::{self, Eec, Swsm};

/// `PCI_VENDOR_ID_INTEL`.
pub const VENDOR_INTEL: u16 = INTEL;

/// `IXGBE_DEV_ID_*` (`ixgbe_type.h`) for the MACs this crate drives.
#[allow(missing_docs)]
pub mod dev_id {
    pub const I82599_KX4: u16 = 0x10F7;
    pub const I82599_KX4_MEZZ: u16 = 0x1514;
    pub const I82599_KR: u16 = 0x1517;
    pub const I82599_T3_LOM: u16 = 0x151C;
    pub const I82599_CX4: u16 = 0x10F9;
    pub const I82599_SFP: u16 = 0x10FB;
    pub const I82599_BACKPLANE_FCOE: u16 = 0x152A;
    pub const I82599_SFP_FCOE: u16 = 0x1529;
    pub const I82599_SFP_EM: u16 = 0x1507;
    pub const I82599_SFP_SF2: u16 = 0x154D;
    pub const I82599EN_SFP: u16 = 0x1557;
    pub const I82599_XAUI_LOM: u16 = 0x10FC;
    pub const I82599_COMBO_BACKPLANE: u16 = 0x10F8;
    pub const I82599_LS: u16 = 0x154F;
    pub const I82599_SFP_SF_QP: u16 = 0x154A;
    pub const I82599_QSFP_SF_QP: u16 = 0x1558;
    pub const X540T: u16 = 0x1528;
    pub const X540T1: u16 = 0x1560;
    pub const X550T: u16 = 0x1563;
    pub const X550T1: u16 = 0x15D1;
    pub const X550EM_X_KX4: u16 = 0x15AA;
    pub const X550EM_X_KR: u16 = 0x15AB;
    pub const X550EM_X_SFP: u16 = 0x15AC;
    pub const X550EM_X_10G_T: u16 = 0x15AD;
    pub const X550EM_X_1G_T: u16 = 0x15AE;
    pub const X550EM_X_XFI: u16 = 0x15B0;
    pub const X550EM_A_KR: u16 = 0x15C2;
    pub const X550EM_A_KR_L: u16 = 0x15C3;
    pub const X550EM_A_SFP_N: u16 = 0x15C4;
    pub const X550EM_A_SGMII: u16 = 0x15C6;
    pub const X550EM_A_SGMII_L: u16 = 0x15C7;
    pub const X550EM_A_10G_T: u16 = 0x15C8;
    pub const X550EM_A_SFP: u16 = 0x15CE;
    pub const X550EM_A_1G_T: u16 = 0x15E4;
    pub const X550EM_A_1G_T_L: u16 = 0x15E5;
    /// The 82598 ids Linux binds to `board_82598` (not driven here).
    pub const I82598: [u16; 12] = [
        0x10B6, 0x10C6, 0x10C7, 0x10C8, 0x150B, 0x10DD, 0x10EC, 0x10F1, 0x10E1, 0x10F4, 0x10DB,
        0x1508,
    ];
}

/// `enum ixgbe_mac_type`, the members this crate drives, in Linux order
/// (Linux compares `mac.type >= ixgbe_mac_X550`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum MacType {
    /// 82599 (`ixgbe_mac_82599EB`).
    I82599,
    /// X540 (`ixgbe_mac_X540`).
    X540,
    /// X550 (`ixgbe_mac_X550`).
    X550,
    /// X550EM_x, the Xeon D SoC MAC (`ixgbe_mac_X550EM_x`).
    X550EmX,
    /// X550EM_a, the Atom C3000 SoC MAC (`ixgbe_mac_x550em_a`).
    X550EmA,
}

/// Physical medium (`enum ixgbe_media_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MediaType {
    /// An SFP+ cage (`ixgbe_media_type_fiber`).
    Fiber,
    /// A QSFP+ cage (`ixgbe_media_type_fiber_qsfp`).
    FiberQsfp,
    /// Fixed optics, no module (`ixgbe_media_type_fiber_lco`).
    FiberLco,
    /// KX/KX4/KR backplane or XAUI (`ixgbe_media_type_backplane`).
    Backplane,
    /// CX4 (`ixgbe_media_type_cx4`).
    Cx4,
    /// Twisted pair through a clause-45 PHY (`ixgbe_media_type_copper`).
    Copper,
    /// Not identified.
    Unknown,
}

/// How link is brought up on a board: the branches of
/// `ixgbe_init_mac_link_ops_82599()` / `ixgbe_setup_mac_link_X540()` /
/// `ixgbe_init_mac_link_ops_X550em()` this crate implements.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkKind {
    /// 82599 with an SFP+ cage: identify the module over I2C, run its
    /// init sequence from the NVM into `CORECTL`, then the `AUTOC` link
    /// (`ixgbe_setup_sfp_modules_82599()`, `ixgbe_setup_mac_link_82599()`).
    Sfp82599,
    /// 82599 backplane, XAUI or CX4: the `AUTOC` link alone.
    Autoc82599,
    /// X540/X550 internal 10GBASE-T PHY over clause-45 MDIO
    /// (`ixgbe_setup_phy_link_generic()`).
    CopperPhy,
    /// X550EM: module identification only; the IOSF-sideband link
    /// programming is a gap ([`Unsupported::X550emLink`](crate::Unsupported::X550emLink)).
    X550em,
}

/// How NVM words are read (`eeprom.ops.read`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NvmAccess {
    /// `EERD` with no semaphore (`ixgbe_read_eeprom_82599()` →
    /// `ixgbe_read_eerd_generic()`).
    Eerd,
    /// `EERD` under `SW_FW_SYNC.EEP_SM` (`ixgbe_read_eerd_X540()`).
    EerdLocked,
    /// Firmware shadow-RAM reads through the host interface
    /// (`ixgbe_read_ee_hostif_X550()`).
    HostIf,
}

/// Which words the NVM checksum covers (`eeprom.ops.calc_checksum`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChecksumKind {
    /// Words `0..0x3F` plus every pointer section `0x03..0x0F`
    /// (`ixgbe_calc_eeprom_checksum_generic()`).
    Generic,
    /// As generic, skipping the PHY and option-ROM pointers and sections
    /// past the NVM (`ixgbe_calc_eeprom_checksum_X540()`).
    X540,
    /// Words `0..=0x41` but the checksum, sections from pointer `0x02`,
    /// with fixed sizes for the PCIe sections (`ixgbe_calc_checksum_X550()`).
    X550,
}

/// The `SW_FW_SYNC` protocol (`mac.ops.acquire_swfw_sync`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SemKind {
    /// `GSSR` under `SWSM.SMBI`/`SWESMBI`, firmware bits `<< 5`
    /// (`ixgbe_acquire_swfw_sync()`).
    Gssr,
    /// `SW_FW_SYNC` under `SWSM.SMBI` and `SW_FW_SYNC.REGSMP`, with the
    /// `FLASH_SM` hardware bit and forced acquisition after the bound
    /// (`ixgbe_acquire_swfw_sync_X540()`).
    X540,
}

/// The bit-banged I2C pins of `I2CCTL` (`IXGBE_I2C_*_<mac>`, the `mvals`
/// I2C columns).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct I2cLayout {
    /// The register (`IXGBE_I2CCTL(hw)`).
    pub reg: Reg<u32>,
    /// `SCL` as the pin reads (`IXGBE_I2C_CLK_IN`).
    pub clk_in: u32,
    /// `SCL` driven (`IXGBE_I2C_CLK_OUT`).
    pub clk_out: u32,
    /// `SDA` as the pin reads (`IXGBE_I2C_DATA_IN`).
    pub data_in: u32,
    /// `SDA` driven (`IXGBE_I2C_DATA_OUT`).
    pub data_out: u32,
    /// `SDA` output enable, active low (`IXGBE_I2C_DATA_OE_N_EN`; 0 when
    /// the MAC has none).
    pub data_oe_n: u32,
    /// `SCL` output enable, active low (`IXGBE_I2C_CLK_OE_N_EN`).
    pub clk_oe_n: u32,
    /// Bit-bang enable (`IXGBE_I2C_BB_EN`).
    pub bb_en: u32,
}

impl I2cLayout {
    /// 82599 and X540 (`IXGBE_I2CCTL_8259X`, bits 0..3).
    pub const I8259X: Self = Self {
        reg: regs::I2CCTL,
        clk_in: 0x1,
        clk_out: 0x2,
        data_in: 0x4,
        data_out: 0x8,
        data_oe_n: 0,
        clk_oe_n: 0,
        bb_en: 0,
    };
    /// X550 and the X550EM SoCs (`IXGBE_I2CCTL_X550`).
    pub const X550: Self = Self {
        reg: regs::I2CCTL_X550,
        clk_in: 0x4000,
        clk_out: 0x200,
        data_in: 0x1000,
        data_out: 0x400,
        data_oe_n: 0x800,
        clk_oe_n: 0x2000,
        bb_en: 0x100,
    };
}

/// The MAC reset variant (`ixgbe_reset_hw_82599()`, `_X540()`, `_X550em()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ResetInfo {
    /// Hold the PHY's `SW_FW_SYNC` bit around the `CTRL` write (X540+).
    pub under_phy_semaphore: bool,
    /// Use `CTRL.LNK_RST` when link is down (`RST` when up); `false`:
    /// always `RST` (X540, X550).
    pub link_reset_when_down: bool,
    /// The settle after the reset bit clears: `msleep(50)` or `msleep(100)`.
    pub settle: Duration,
    /// `RXPBSIZE(0)` to write after reset (X540: 384 KiB).
    pub rxpbsize0: Option<u32>,
    /// Restore `AUTOC`/`AUTOC2` to their first-reset values (82599).
    pub restore_autoc: bool,
}

/// Per-MAC registers Linux reaches through `IXGBE_BY_MAC()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MacRegs {
    /// `IXGBE_EEC(hw)`.
    pub eec: Reg<Eec>,
    /// `IXGBE_SWSM(hw)`.
    pub swsm: Reg<Swsm>,
    /// `IXGBE_SWFW_SYNC(hw)` (`GSSR` on 82599).
    pub swfw_sync: Reg<u32>,
    /// `IXGBE_FWSM(hw)`.
    pub fwsm: Reg<u32>,
    /// `IXGBE_FACTPS(hw)`.
    pub factps: Reg<u32>,
}

impl MacRegs {
    /// 82599, X540, X550 and X550EM_x (`*_8259X`).
    pub const I8259X: Self = Self {
        eec: regs::EEC,
        swsm: regs::SWSM,
        swfw_sync: regs::GSSR,
        fwsm: regs::FWSM,
        factps: regs::FACTPS,
    };
    /// X550EM_a (`*_X550EM_a`).
    pub const X550EM_A: Self = Self {
        eec: regs::EEC_X550EM_A,
        swsm: regs::SWSM_X550EM_A,
        swfw_sync: regs::SWFW_SYNC_X550EM_A,
        fwsm: regs::FWSM_X550EM_A,
        factps: regs::FACTPS_X550EM_A,
    };
}

/// One MAC generation: what Linux's `ixgbe_info`, `mvals` and
/// `*_get_invariants_*()` say about it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MacInfo {
    /// The MAC.
    pub mac: MacType,
    /// `mac.num_rar_entries`.
    pub rar_entries: usize,
    /// `mac.mcft_size`: `MTA` words.
    pub mcft_size: usize,
    /// `mac.vft_size`: `VFTA` words.
    pub vft_size: usize,
    /// `mac.max_tx_queues` / `max_rx_queues`.
    pub max_queues: u16,
    /// MSI-X vectors with an `EITR` (`IXGBE_MAX_MSIX_VECTORS_82599`).
    pub msix_vectors: u16,
    /// `mac.rx_pb_size` in KiB.
    pub rx_pb_size_kb: u32,
    /// `IXGBE_MAX_TXD_*`/`IXGBE_MAX_RXD_*`.
    pub max_ring: u32,
    /// `ixgbe_rss_indir_tbl_entries()` without SR-IOV.
    pub reta_entries: usize,
    /// Queue bits a `RETA` entry holds (4 on 82599/X540, 6 on X550).
    pub reta_queue_mask: u8,
    /// The reset variant.
    pub reset: ResetInfo,
    /// NVM word access.
    pub nvm: NvmAccess,
    /// NVM checksum coverage.
    pub checksum: ChecksumKind,
    /// `SW_FW_SYNC` protocol.
    pub sem: SemKind,
    /// The `IXGBE_BY_MAC()` registers.
    pub regs: MacRegs,
    /// The `I2CCTL` pin layout.
    pub i2c: I2cLayout,
    /// I2C byte read attempts (`max_retry`: 10, 3 on X550+).
    pub i2c_retries: u32,
    /// `RXDCTL.RLPML` works ("RXDCTL.RLPML does not work on 82599").
    pub rlpml: bool,
    /// `__IXGBE_RX_CSUM_UDP_ZERO_ERR`: UDP frames with a zero checksum
    /// are flagged `TCPE` (82599 errata).
    pub udp_zero_csum_err: bool,
    /// The OS2BMC counters exist (X540 and later).
    pub os2bmc_stats: bool,
    /// `ixgbe_start_hw_gen2()` clears the Tx rate limiters (82599, X540).
    pub gen2_start: bool,
    /// The `GPIE` SDP enables `ixgbe_setup_gpie()` sets.
    pub gpie_sdp: u32,
    /// The `EIMS` bits `ixgbe_irq_enable()` adds beyond the default mask.
    pub eims_extra: u32,
}

impl MacType {
    /// This MAC's row.
    #[must_use]
    pub const fn info(self) -> MacInfo {
        use crate::regs::eicr;
        const GEN: ResetInfo = ResetInfo {
            under_phy_semaphore: true,
            link_reset_when_down: false,
            settle: ms(100),
            rxpbsize0: None,
            restore_autoc: false,
        };
        let base = MacInfo {
            mac: self,
            rar_entries: 128,
            mcft_size: 128,
            vft_size: 128,
            max_queues: 128,
            msix_vectors: 64,
            rx_pb_size_kb: 384,
            max_ring: 8192,
            reta_entries: 128,
            reta_queue_mask: 0x0F,
            reset: GEN,
            nvm: NvmAccess::EerdLocked,
            checksum: ChecksumKind::X540,
            sem: SemKind::X540,
            regs: MacRegs::I8259X,
            i2c: I2cLayout::I8259X,
            i2c_retries: 10,
            rlpml: true,
            udp_zero_csum_err: false,
            os2bmc_stats: true,
            gen2_start: true,
            gpie_sdp: 0,
            eims_extra: eicr::FW_EVENT | eicr::ECC | eicr::MAILBOX,
        };
        match self {
            // linux: ixgbe_82599_info, ixgbe_get_invariants_82599()
            Self::I82599 => MacInfo {
                rx_pb_size_kb: 512,
                reset: ResetInfo {
                    under_phy_semaphore: false,
                    link_reset_when_down: true,
                    settle: ms(50),
                    rxpbsize0: None,
                    restore_autoc: true,
                },
                nvm: NvmAccess::Eerd,
                checksum: ChecksumKind::Generic,
                sem: SemKind::Gssr,
                rlpml: false,
                udp_zero_csum_err: true,
                os2bmc_stats: false,
                // SDP1 (module present) and SDP2 (multispeed fibre).
                gpie_sdp: 0b110,
                eims_extra: eicr::GPI_SDP1_8259X
                    | eicr::GPI_SDP2_8259X
                    | eicr::FW_EVENT
                    | eicr::ECC
                    | eicr::MAILBOX,
                ..base
            },
            // linux: ixgbe_X540_info, ixgbe_reset_hw_X540()
            Self::X540 => MacInfo {
                reset: ResetInfo {
                    rxpbsize0: Some(384 << regs::val::RXPBSIZE_SHIFT),
                    ..GEN
                },
                ..base
            },
            // linux: ixgbe_X550_info (reset_hw = ixgbe_reset_hw_X540)
            Self::X550 => MacInfo {
                max_ring: 32768,
                reta_entries: 512,
                reta_queue_mask: 0x3F,
                nvm: NvmAccess::HostIf,
                checksum: ChecksumKind::X550,
                i2c: I2cLayout::X550,
                i2c_retries: 3,
                ..base
            },
            // linux: ixgbe_X550EM_x_info, ixgbe_reset_hw_X550em()
            Self::X550EmX | Self::X550EmA => MacInfo {
                max_ring: 32768,
                reta_entries: 512,
                reta_queue_mask: 0x3F,
                reset: ResetInfo {
                    under_phy_semaphore: true,
                    link_reset_when_down: true,
                    settle: ms(50),
                    rxpbsize0: None,
                    restore_autoc: false,
                },
                nvm: NvmAccess::HostIf,
                checksum: ChecksumKind::X550,
                regs: if matches!(self, Self::X550EmA) {
                    MacRegs::X550EM_A
                } else {
                    MacRegs::I8259X
                },
                i2c: I2cLayout::X550,
                i2c_retries: 3,
                // SDP0_GPIEN_X540: the module-present pin.
                gpie_sdp: 0b010,
                eims_extra: if matches!(self, Self::X550EmA) {
                    eicr::ECC | eicr::MAILBOX
                } else {
                    eicr::FW_EVENT | eicr::ECC | eicr::MAILBOX
                },
                ..base
            },
        }
    }

    /// Linux compares `mac.type >= other`; the enum order is Linux's.
    #[must_use]
    pub const fn at_least(self, other: Self) -> bool {
        self as u8 >= other as u8
    }
}

flags! {
    /// Capability and per-device flags. Bits below 28 are Linux's
    /// `adapter->flags` (`IXGBE_FLAG_*`) bit for bit; bits 28.. are this
    /// crate's names for `adapter->flags2` bits and per-id behaviour (the
    /// "linux name" says where).
    pub struct Quirks(u32) {
        /// Direct cache access capable.
        DCA_CAPABLE = 9, "IXGBE_FLAG_DCA_CAPABLE";
        /// Multiple queues capable.
        MQ_CAPABLE = 11, "IXGBE_FLAG_MQ_CAPABLE";
        /// Flow director hash filters capable.
        FDIR_HASH_CAPABLE = 18, "IXGBE_FLAG_FDIR_HASH_CAPABLE";
        /// FCoE offload capable.
        FCOE_CAPABLE = 20, "IXGBE_FLAG_FCOE_CAPABLE";
        /// SR-IOV capable.
        SRIOV_CAPABLE = 22, "IXGBE_FLAG_SRIOV_CAPABLE";
        /// DCB capable.
        DCB_CAPABLE = 27, "IXGBE_FLAG_DCB_CAPABLE";
        /// Receive segment coalescing capable.
        RSC_CAPABLE = 28, "IXGBE_FLAG2_RSC_CAPABLE";
        /// A thermal sensor interrupt exists.
        TEMP_SENSOR_CAPABLE = 29, "IXGBE_FLAG2_TEMP_SENSOR_CAPABLE";
        /// The port has a pluggable module cage.
        SFP_CAGE = 30, "ixgbe_is_sfp()";
    }
}

/// What `ixgbe_probe()` knows about a device before reading a register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoardInfo {
    /// The device id.
    pub device: u16,
    /// The MAC.
    pub mac: MacType,
    /// The medium the id implies.
    pub media: MediaType,
    /// How link is set up.
    pub link: LinkKind,
    /// Flags.
    pub quirks: Quirks,
}

impl BoardInfo {
    /// The MAC's row.
    #[must_use]
    pub const fn info(&self) -> MacInfo {
        self.mac.info()
    }
}

/// `ixgbe_pci_tbl` for the MACs this crate drives, with the MAC each id
/// selects.
pub const PCI_ID_TABLE: [(u16, MacType); 35] = {
    #[allow(clippy::wildcard_imports)]
    use dev_id::*;
    [
        (I82599_KX4, MacType::I82599),
        (I82599_XAUI_LOM, MacType::I82599),
        (I82599_KR, MacType::I82599),
        (I82599_SFP, MacType::I82599),
        (I82599_SFP_EM, MacType::I82599),
        (I82599_KX4_MEZZ, MacType::I82599),
        (I82599_CX4, MacType::I82599),
        (I82599_BACKPLANE_FCOE, MacType::I82599),
        (I82599_SFP_FCOE, MacType::I82599),
        (I82599_T3_LOM, MacType::I82599),
        (I82599_COMBO_BACKPLANE, MacType::I82599),
        (X540T, MacType::X540),
        (I82599_SFP_SF2, MacType::I82599),
        (I82599_LS, MacType::I82599),
        (I82599_QSFP_SF_QP, MacType::I82599),
        (I82599EN_SFP, MacType::I82599),
        (I82599_SFP_SF_QP, MacType::I82599),
        (X540T1, MacType::X540),
        (X550T, MacType::X550),
        (X550T1, MacType::X550),
        (X550EM_X_KX4, MacType::X550EmX),
        (X550EM_X_XFI, MacType::X550EmX),
        (X550EM_X_KR, MacType::X550EmX),
        (X550EM_X_10G_T, MacType::X550EmX),
        (X550EM_X_SFP, MacType::X550EmX),
        (X550EM_X_1G_T, MacType::X550EmX),
        (X550EM_A_KR, MacType::X550EmA),
        (X550EM_A_KR_L, MacType::X550EmA),
        (X550EM_A_SFP_N, MacType::X550EmA),
        (X550EM_A_SGMII, MacType::X550EmA),
        (X550EM_A_SGMII_L, MacType::X550EmA),
        (X550EM_A_10G_T, MacType::X550EmA),
        (X550EM_A_SFP, MacType::X550EmA),
        (X550EM_A_1G_T, MacType::X550EmA),
        (X550EM_A_1G_T_L, MacType::X550EmA),
    ]
};

/// The medium an id implies (`ixgbe_get_media_type_82599()`,
/// `ixgbe_get_media_type_X540()`, `ixgbe_get_media_type_X550em()`).
#[must_use]
pub const fn media_for(mac: MacType, device: u16) -> MediaType {
    #[allow(clippy::wildcard_imports)]
    use dev_id::*;
    match mac {
        MacType::I82599 => match device {
            I82599_KX4
            | I82599_KX4_MEZZ
            | I82599_COMBO_BACKPLANE
            | I82599_KR
            | I82599_BACKPLANE_FCOE
            | I82599_XAUI_LOM => MediaType::Backplane,
            I82599_SFP | I82599_SFP_FCOE | I82599_SFP_EM | I82599_SFP_SF2 | I82599_SFP_SF_QP
            | I82599EN_SFP => MediaType::Fiber,
            I82599_CX4 => MediaType::Cx4,
            I82599_T3_LOM => MediaType::Copper,
            I82599_LS => MediaType::FiberLco,
            I82599_QSFP_SF_QP => MediaType::FiberQsfp,
            _ => MediaType::Unknown,
        },
        MacType::X540 | MacType::X550 => MediaType::Copper,
        MacType::X550EmX | MacType::X550EmA => match device {
            X550EM_X_SFP | X550EM_A_SFP | X550EM_A_SFP_N => MediaType::Fiber,
            X550EM_X_10G_T | X550EM_X_1G_T | X550EM_A_10G_T | X550EM_A_1G_T | X550EM_A_1G_T_L => {
                MediaType::Copper
            }
            X550EM_X_KR | X550EM_X_KX4 | X550EM_X_XFI | X550EM_A_KR | X550EM_A_KR_L
            | X550EM_A_SGMII | X550EM_A_SGMII_L => MediaType::Backplane,
            _ => MediaType::Unknown,
        },
    }
}

/// `ixgbe_pci_tbl` → board, with the capability bits `ixgbe_sw_init()`
/// sets for the MAC. `None` for an id Linux does not bind, and for the
/// 82598 (see [`Unsupported::Mac82598`](crate::Unsupported::Mac82598)).
#[must_use]
pub fn board_for(key: PciKey) -> Option<BoardInfo> {
    let id = key.id;
    if id.vendor != INTEL {
        return None;
    }
    let (_, mac) = PCI_ID_TABLE.iter().find(|(d, _)| *d == id.device)?;
    let mac = *mac;
    let media = media_for(mac, id.device);
    let link = match (mac, media) {
        (MacType::I82599, MediaType::Fiber | MediaType::FiberQsfp) => LinkKind::Sfp82599,
        (MacType::I82599, _) => LinkKind::Autoc82599,
        (MacType::X540 | MacType::X550, _) => LinkKind::CopperPhy,
        (MacType::X550EmX | MacType::X550EmA, _) => LinkKind::X550em,
    };
    // linux: ixgbe_sw_init(): the common flags, then the per-MAC
    // exceptions.
    let mut q = Quirks::MQ_CAPABLE
        | Quirks::FDIR_HASH_CAPABLE
        | Quirks::RSC_CAPABLE
        | Quirks::DCA_CAPABLE
        | Quirks::DCB_CAPABLE
        | Quirks::FCOE_CAPABLE
        | Quirks::SRIOV_CAPABLE;
    match mac {
        MacType::I82599 | MacType::X540 => {}
        MacType::X550 => {
            q = q
                .without(Quirks::DCA_CAPABLE)
                .with(Quirks::TEMP_SENSOR_CAPABLE);
        }
        MacType::X550EmX | MacType::X550EmA => {
            q = q
                .without(Quirks::DCA_CAPABLE)
                .without(Quirks::DCB_CAPABLE)
                .without(Quirks::FCOE_CAPABLE);
            if matches!(id.device, dev_id::X550EM_A_1G_T | dev_id::X550EM_A_1G_T_L) {
                q = q.with(Quirks::TEMP_SENSOR_CAPABLE);
            }
        }
    }
    if matches!(media, MediaType::Fiber | MediaType::FiberQsfp) {
        q = q.with(Quirks::SFP_CAGE);
    }
    Some(BoardInfo {
        device: id.device,
        mac,
        media,
        link,
        quirks: q,
    })
}

/// The flags for a device in the table (`None` otherwise).
#[must_use]
pub fn quirks_for(key: PciKey) -> Option<Quirks> {
    board_for(key).map(|b| b.quirks)
}

/// Is this one of the 82598 ids Linux binds to `board_82598`?
#[must_use]
pub fn is_82598(key: PciKey) -> bool {
    key.id.vendor == INTEL && dev_id::I82598.contains(&key.id.device)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::PciId;

    fn key(d: u16) -> PciKey {
        PciKey::new(PciId::new(INTEL, d))
    }

    #[test]
    fn table_matches_ixgbe_pci_tbl() {
        let n = |m| PCI_ID_TABLE.iter().filter(|(_, x)| *x == m).count();
        assert_eq!(
            (
                n(MacType::I82599),
                n(MacType::X540),
                n(MacType::X550),
                n(MacType::X550EmX),
                n(MacType::X550EmA)
            ),
            (16, 2, 2, 6, 9)
        );
        let sfp = board_for(key(dev_id::I82599_SFP)).unwrap();
        assert_eq!(
            (sfp.mac, sfp.media, sfp.link),
            (MacType::I82599, MediaType::Fiber, LinkKind::Sfp82599)
        );
        assert!(sfp.quirks.contains(Quirks::SFP_CAGE | Quirks::DCA_CAPABLE));
        let kr = board_for(key(dev_id::I82599_KR)).unwrap();
        assert_eq!(
            (kr.media, kr.link),
            (MediaType::Backplane, LinkKind::Autoc82599)
        );
        let t = board_for(key(dev_id::X540T)).unwrap();
        assert_eq!((t.media, t.link), (MediaType::Copper, LinkKind::CopperPhy));
        let x = board_for(key(dev_id::X550T)).unwrap();
        assert!(x.quirks.contains(Quirks::TEMP_SENSOR_CAPABLE));
        assert!(!x.quirks.contains(Quirks::DCA_CAPABLE));
        let a = board_for(key(dev_id::X550EM_A_SFP)).unwrap();
        assert_eq!(
            (a.mac, a.media, a.link),
            (MacType::X550EmA, MediaType::Fiber, LinkKind::X550em)
        );
        assert_eq!(a.info().regs, MacRegs::X550EM_A);
        assert!(board_for(key(0x10B6)).is_none());
        assert!(is_82598(key(0x10B6)));
        assert!(board_for(PciKey::new(PciId::new(0x1234, dev_id::X540T))).is_none());
    }

    #[test]
    fn rows_follow_linux() {
        let r = MacType::I82599.info();
        assert_eq!(
            (r.rx_pb_size_kb, r.reset.settle, r.nvm),
            (512, ms(50), NvmAccess::Eerd)
        );
        assert!(r.reset.link_reset_when_down && !r.reset.under_phy_semaphore);
        let r = MacType::X540.info();
        assert_eq!(r.reset.rxpbsize0, Some(384 << 10));
        assert_eq!((r.reset.settle, r.sem), (ms(100), SemKind::X540));
        let r = MacType::X550.info();
        assert_eq!(
            (r.reta_entries, r.nvm, r.i2c.reg),
            (512, NvmAccess::HostIf, regs::I2CCTL_X550)
        );
        assert!(MacType::X550EmA.at_least(MacType::X550));
        assert!(!MacType::X540.at_least(MacType::X550));
    }
}
