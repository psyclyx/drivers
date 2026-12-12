//! Device families as data: Linux's `struct iwl_mac_cfg` rows (and the
//! `struct iwl_family_base_params` they point to), plus one
//! [`FamilyInfo`] row per family that names, as values, every place the
//! transport branches on `device_family` (`trans.c`, `trans-gen2.c`,
//! `rx.c`, `tx-gen2.c`, `ctxt-info*.c`, `iwl-trans.c`).
//!
//! Code reads `self.info.nic_access` or `self.mac.base.max_tfd_queue_size`,
//! never a comparison on the family: the comparisons live here, once, as
//! the rows of [`Family::info`].

use core::fmt;

hw::flags! {
    /// The single-bit members of `struct iwl_mac_cfg` and `struct
    /// iwl_family_base_params` (names as in Linux).
    pub struct CfgFlags(u32) {
        /// `gen2`: 22000-and-later transport (TFH TFDs, context info).
        GEN2 = 0, "gen2";
        /// `mq_rx_supported`: multi-queue RX (RFH).
        MQ_RX = 1, "mq_rx_supported";
        /// `integrated`: a CNVi part (integrated in the PCH).
        INTEGRATED = 2, "integrated";
        /// `low_latency_xtal`.
        LOW_LATENCY_XTAL = 3, "low_latency_xtal";
        /// `bisr_workaround`: wait for the TOP FSM / BISR shift around
        /// `iwl_pcie_activate_nic()` (22260).
        BISR_WORKAROUND = 4, "bisr_workaround";
        /// `imr_enabled`.
        IMR_ENABLED = 5, "imr_enabled";
        /// `base->shadow_reg_enable`.
        SHADOW_REG = 6, "shadow_reg_enable";
        /// `base->pcie_l1_allowed`.
        PCIE_L1_ALLOWED = 7, "pcie_l1_allowed";
        /// `base->apmg_wake_up_wa`: assert MAC access while a command is in
        /// flight (7260, 3160, 7265).
        APMG_WAKE_UP_WA = 8, "apmg_wake_up_wa";
        /// `base->apmg_not_supported`: no APMG power block.
        APMG_NOT_SUPPORTED = 9, "apmg_not_supported";
    }
}

/// `enum iwl_device_family`, for the families this transport binds
/// (7000 and later; older parts are Linux's `iwldvm`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Family {
    /// `IWL_DEVICE_FAMILY_7000` (7260, 3160, 7265, 3165, 3168).
    F7000,
    /// `IWL_DEVICE_FAMILY_8000` (8260, 8265, 4165).
    F8000,
    /// `IWL_DEVICE_FAMILY_9000` (9260, 9560, 9461/9462).
    F9000,
    /// `IWL_DEVICE_FAMILY_22000` (Qu/QuZ/Cc: AX200, AX201).
    F22000,
    /// `IWL_DEVICE_FAMILY_AX210` (Ty/So/Ma: AX210, AX211, AX411).
    Ax210,
    /// `IWL_DEVICE_FAMILY_BZ` (Bz/Gl: BE200, BE201, BE202).
    Bz,
    /// `IWL_DEVICE_FAMILY_SC`.
    Sc,
    /// `IWL_DEVICE_FAMILY_DR`.
    Dr,
}

impl fmt::Display for Family {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Family::F7000 => "7000",
            Family::F8000 => "8000",
            Family::F9000 => "9000",
            Family::F22000 => "22000",
            Family::Ax210 => "AX210",
            Family::Bz => "BZ",
            Family::Sc => "SC",
            Family::Dr => "DR",
        })
    }
}

/// `enum iwl_mac_cfg_ltr_delay`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LtrDelay {
    /// `IWL_CFG_TRANS_LTR_DELAY_NONE`.
    None,
    /// `IWL_CFG_TRANS_LTR_DELAY_200US`.
    Us200,
    /// `IWL_CFG_TRANS_LTR_DELAY_2500US`.
    Us2500,
    /// `IWL_CFG_TRANS_LTR_DELAY_1820US`.
    Us1820,
}

/// `struct iwl_family_base_params`: the parameters every device of a
/// family shares (`cfg/<family>.c`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BaseParams {
    /// The Linux name of the row (`iwl_22000_base`).
    pub name: &'static str,
    /// `num_of_queues`: hardware TX queues.
    pub num_of_queues: u16,
    /// `max_tfd_queue_size`: the TX write/read pointers wrap here (a power
    /// of two).
    pub max_tfd_queue_size: u32,
    /// `wd_timeout`: the TX queue watchdog, ms.
    pub wd_timeout_ms: u32,
    /// `min_txq_size`: the smallest TX (and command) queue (0: none).
    pub min_txq_size: u32,
    /// `min_ba_txq_size`.
    pub min_ba_txq_size: u32,
    /// `mac_addr_from_csr`: the CSR offset of the OTP/strap MAC address (0:
    /// read it from the NVM).
    pub mac_addr_from_csr: u16,
    /// `ucode_api_min` (0: per-RF, not per-family).
    pub ucode_api_min: u16,
    /// `ucode_api_max`.
    pub ucode_api_max: u16,
    /// The boolean members (`shadow_reg_enable`, `pcie_l1_allowed`,
    /// `apmg_wake_up_wa`, `apmg_not_supported`).
    pub flags: CfgFlags,
}

/// `struct iwl_mac_cfg`: what the PCI id table resolves to, enough to boot
/// the NIC and read its revision (`cfg/<family>.c`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MacCfg {
    /// The Linux name of the row (`iwl_qu_long_latency_mac_cfg`).
    pub name: &'static str,
    /// `device_family`.
    pub family: Family,
    /// `base`.
    pub base: &'static BaseParams,
    /// `umac_prph_offset`: added to UMAC periphery addresses.
    pub umac_prph_offset: u32,
    /// `xtal_latency`: power-up latency of the crystal, µs.
    pub xtal_latency_us: u32,
    /// `ltr_delay`.
    pub ltr_delay: LtrDelay,
    /// `gen2`, `mq_rx_supported`, `integrated`, `low_latency_xtal`,
    /// `bisr_workaround`, `imr_enabled` (and the base row's flags).
    pub flags: CfgFlags,
}

impl MacCfg {
    /// `iwl_pcie_set_ltr()`: which boot-time LTR workaround this NIC takes.
    #[must_use]
    pub const fn ltr(&self) -> Ltr {
        let integrated = self.has(CfgFlags::INTEGRATED);
        match self.family {
            Family::F22000 | Family::Ax210 if !integrated => Ltr::Csr,
            Family::F22000 => Ltr::Prph,
            Family::Ax210 => Ltr::SpinForIml,
            _ => Ltr::None,
        }
    }

    /// `iwl_trans_is_top_reset_supported()`: Sc and later, not the first Sc
    /// MAC (`IWL_CFG_MAC_TYPE_SC`), with a PE-or-later RF.
    #[must_use]
    pub const fn top_reset_supported(&self, hw_rev_type: u32, rf_type: u32) -> bool {
        const IWL_CFG_MAC_TYPE_SC: u32 = 0x48;
        const IWL_CFG_RF_TYPE_PE: u32 = 0x114;
        match self.family {
            Family::Sc => hw_rev_type != IWL_CFG_MAC_TYPE_SC && rf_type >= IWL_CFG_RF_TYPE_PE,
            Family::Dr => rf_type >= IWL_CFG_RF_TYPE_PE,
            _ => false,
        }
    }

    /// Is a [`CfgFlags`] member set (here or in the base row)?
    #[must_use]
    pub const fn has(&self, f: CfgFlags) -> bool {
        self.flags.contains(f) || self.base.flags.contains(f)
    }
    /// This family's behaviour row.
    #[must_use]
    pub const fn info(&self) -> &'static FamilyInfo {
        self.family.info()
    }
    /// The command queue's size: `max(IWL_CMD_QUEUE_SIZE, min_txq_size)`
    /// (`iwl_pcie_gen2_nic_init()`, `iwl_pcie_ctxt_info_v2_alloc()`).
    #[must_use]
    pub const fn cmd_queue_size(&self) -> u32 {
        if self.base.min_txq_size > crate::wire::tfd::IWL_CMD_QUEUE_SIZE {
            self.base.min_txq_size
        } else {
            crate::wire::tfd::IWL_CMD_QUEUE_SIZE
        }
    }
}

/// How firmware is handed to the NIC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Boot {
    /// 7000: the driver pushes each section through the FH service DMA
    /// channel into device memory, then releases the CPU through
    /// `CSR_RESET` (`iwl_pcie_load_given_ucode()`).
    SectionLoad,
    /// 8000 and 9000: as [`SectionLoad`](Self::SectionLoad) with the
    /// secure-boot handshake: `RELEASE_CPU_RESET` first, one
    /// `FH_UCODE_LOAD_STATUS` bit per section, `0xFFFF` / `0xFFFFFFFF` when
    /// CPU1 / CPU2 are loaded (`iwl_pcie_load_given_ucode_8000()`).
    SecureSectionLoad,
    /// 22000: one `struct iwl_context_info` whose address goes in
    /// `CSR_CTXT_INFO_BA`; the ROM self-loads (`iwl_pcie_ctxt_info_init()`).
    ContextInfo,
    /// AX210 and later: `struct iwl_context_info_v2` + periphery scratch +
    /// the image loader (`iwl_pcie_ctxt_info_v2_alloc()`/`_kick()`).
    ContextInfoV2,
}

impl Boot {
    /// Does the host load the sections and configure the RX/TX DMA and the
    /// scheduler itself (`!trans->mac_cfg->gen2`)?
    #[must_use]
    pub const fn host_loads(self) -> bool {
        matches!(self, Boot::SectionLoad | Boot::SecureSectionLoad)
    }
}

/// The RX ring formats (`iwl_pcie_free_bd_size()`, `iwl_pcie_used_bd_size()`,
/// `iwl_pcie_rb_stts_size()`, `iwl_pcie_restock_bd()`, `iwl_pcie_get_rxb()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxFormat {
    /// Single-queue RX of 7000/8000: 32-bit `addr >> 8` free descriptors,
    /// no used ring (the host remembers which RB each slot holds), the
    /// FH RX DMA channel configured by the host (`iwl_pcie_rx_hw_init()`).
    Legacy,
    /// 9000/22000 multi-queue: 64-bit `addr | vid` free descriptors,
    /// 32-bit used descriptors (12-bit vid), `struct iwl_rb_status`.
    Mq,
    /// AX210: 16-byte `struct iwl_rx_transfer_desc`, 32-byte
    /// `struct iwl_rx_completion_desc`, a 16-bit status.
    Td,
    /// Bz and later: as [`Td`](Self::Td) with 4-byte
    /// `struct iwl_rx_completion_desc_bz`.
    TdBz,
}

/// Which bits wake the NIC and say it is awake (`_iwl_trans_pcie_grab_nic_access()`,
/// `iwl_pcie_activate_nic()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NicAccess {
    /// `MAC_ACCESS_REQ`, then poll `MAC_ACCESS_EN` under `MAC_CLOCK_READY |
    /// GOING_TO_SLEEP`; activation sets `INIT_DONE` and polls
    /// `MAC_CLOCK_READY`.
    Classic,
    /// `BZ_MAC_ACCESS_REQ`, then poll `MAC_STATUS`; activation sets
    /// `BZ_MAC_ACCESS_REQ | MAC_INIT` and polls `MAC_STATUS`.
    Bz,
}

/// How a software reset is requested (`iwl_trans_pcie_sw_reset()`) and the
/// bus master stopped (`iwl_pcie_apm_stop_master()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResetReg {
    /// `CSR_RESET`: `SW_RESET` (then 5 ms), `STOP_MASTER` / poll
    /// `MASTER_DISABLED`.
    CsrReset,
    /// `CSR_GP_CNTRL`: `SW_RESET` (then 10 ms), `BUS_MASTER_DISABLE_REQ` /
    /// poll `BUS_MASTER_DISABLE_STATUS`.
    GpCntrl,
}

/// Where an NMI (and a firmware reset handshake) is requested
/// (`iwl_trans_force_nmi()`, `_iwl_trans_pcie_fw_reset_handshake()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Doorbell {
    /// `DEVICE_SET_NMI_REG` (periphery, pre-9000); no reset handshake.
    DeviceNmi,
    /// `UREG_NIC_SET_NMI_DRIVER` (UMAC periphery, 9000/22000).
    UregNmiDriver,
    /// `UREG_DOORBELL_TO_ISR6` (UMAC periphery, AX210).
    Isr6,
    /// `CSR_DOORBELL_VECTOR` (Bz and later).
    Csr,
}

/// How the firmware's CPUs are released after the self-load is set up
/// (`iwl_trans_pcie_gen2_start_fw()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CpuStart {
    /// `UREG_CPU_INIT_RUN = 1` in the periphery (22000).
    Prph,
    /// `UREG_CPU_INIT_RUN = 1` in the UMAC periphery (AX210).
    UmacPrph,
    /// `CSR_FUNC_SCRATCH = CSR_FUNC_SCRATCH_INIT_VALUE`, then
    /// `CSR_GP_CNTRL.ROM_START` (Bz and later).
    RomStart,
}

/// The boot-time LTR workaround (`iwl_pcie_set_ltr()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ltr {
    /// Nothing to do.
    None,
    /// Discrete 22000/AX210: `CSR_LTR_LONG_VAL_AD` = 250 µs.
    Csr,
    /// Integrated 22000: `HPM_MAC_LTR_CSR` / `HPM_UMAC_LTR` in the periphery.
    Prph,
    /// Integrated AX210: the host cannot set it; clear the IML cause and
    /// keep the device busy until the image loader finishes
    /// (`iwl_pcie_spin_for_iml()`).
    SpinForIml,
}

/// One row per family: every behaviour the transport selects by family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FamilyInfo {
    /// The family.
    pub family: Family,
    /// Firmware hand-off.
    pub boot: Boot,
    /// RX ring layout.
    pub rx: RxFormat,
    /// TFD layout, ring indexing and write-pointer encoding.
    pub tfd: TfdFormat,
    /// `iwl_pcie_tx_start()` re-enables L1-Active (`APMG_PCIDEV_STT_REG`,
    /// before 8000).
    pub tx_start_l1_active: bool,
    /// NIC wake / access bits.
    pub nic_access: NicAccess,
    /// Reset and stop-master register.
    pub reset: ResetReg,
    /// NMI and reset-handshake doorbell.
    pub doorbell: Doorbell,
    /// Firmware CPU start.
    pub cpu_start: CpuStart,
    /// `iwl_trans_pcie_prph_msk()`: 24-bit periphery addresses from
    /// AX210, 20-bit before.
    pub prph_mask: u32,
    /// `iwl_trans_pcie_clear_persistence_bit()`'s write-protect register
    /// (9000: `PREG_PRPH_WPROT_9000`, 22000: `_22000`).
    pub persistence_wprot: Option<u32>,
    /// `MSIX_HW_INT_CAUSES_REG_SW_ERR_BZ` instead of `_SW_ERR`.
    pub sw_err_bz: bool,
    /// The family sets `CSR_GIO_CHICKEN_BITS_REG_BIT_DIS_L0S_EXIT_TIMER`
    /// (before 8000).
    pub dis_l0s_exit_timer: bool,
    /// `udelay(2)` after waking the NIC (8000 and later).
    pub wake_delay: bool,
    /// `udelay(2)` after setting `INIT_DONE` in `iwl_pcie_activate_nic()`
    /// (8000 only).
    pub activate_delay: bool,
    /// `iwl_enable_rfkill_int()` sets `RFKILL_WAKE_L1A_EN` (9000 and later).
    pub rfkill_wake_l1a: bool,
    /// The error log and debug pointers in the firmware file's
    /// `UMAC/LMAC_DEBUG_ADDRS` TLVs are honoured (22000 and later).
    pub tlv_debug_addrs: bool,
    /// The CRF id register (`get_crf_id()`).
    pub sd_reg_ver: u32,
    /// The ROM/IML status registers dumped on error
    /// (`iwl_fwrt_dump_iml_error_log()`): (error/state, data1).
    pub iml_status: Option<(u32, u32)>,
}

use crate::regs::prph;
use crate::wire::tfd::TfdFormat;

const fn row(family: Family) -> FamilyInfo {
    let gen2 = matches!(
        family,
        Family::F22000 | Family::Ax210 | Family::Bz | Family::Sc | Family::Dr
    );
    let ax210_plus = matches!(family, Family::Ax210 | Family::Bz | Family::Sc | Family::Dr);
    let bz_plus = matches!(family, Family::Bz | Family::Sc | Family::Dr);
    FamilyInfo {
        family,
        boot: if ax210_plus {
            Boot::ContextInfoV2
        } else if gen2 {
            Boot::ContextInfo
        } else if matches!(family, Family::F7000) {
            Boot::SectionLoad
        } else {
            Boot::SecureSectionLoad
        },
        tfd: if gen2 {
            TfdFormat::Tfh
        } else {
            TfdFormat::Gen1
        },
        tx_start_l1_active: matches!(family, Family::F7000),
        rx: if bz_plus {
            RxFormat::TdBz
        } else if ax210_plus {
            RxFormat::Td
        } else if matches!(family, Family::F9000 | Family::F22000) {
            RxFormat::Mq
        } else {
            RxFormat::Legacy
        },
        nic_access: if bz_plus {
            NicAccess::Bz
        } else {
            NicAccess::Classic
        },
        reset: if bz_plus {
            ResetReg::GpCntrl
        } else {
            ResetReg::CsrReset
        },
        doorbell: if bz_plus {
            Doorbell::Csr
        } else if ax210_plus {
            Doorbell::Isr6
        } else if matches!(family, Family::F9000 | Family::F22000) {
            Doorbell::UregNmiDriver
        } else {
            Doorbell::DeviceNmi
        },
        cpu_start: if bz_plus {
            CpuStart::RomStart
        } else if ax210_plus {
            CpuStart::UmacPrph
        } else {
            CpuStart::Prph
        },
        prph_mask: if ax210_plus { 0x00FF_FFFF } else { 0x000F_FFFF },
        persistence_wprot: match family {
            Family::F9000 => Some(prph::PREG_PRPH_WPROT_9000),
            Family::F22000 => Some(prph::PREG_PRPH_WPROT_22000),
            _ => None,
        },
        sw_err_bz: bz_plus,
        dis_l0s_exit_timer: matches!(family, Family::F7000),
        wake_delay: !matches!(family, Family::F7000),
        activate_delay: matches!(family, Family::F8000),
        rfkill_wake_l1a: !matches!(family, Family::F7000 | Family::F8000),
        tlv_debug_addrs: gen2,
        sd_reg_ver: if ax210_plus {
            prph::SD_REG_VER_GEN2
        } else {
            prph::SD_REG_VER
        },
        iml_status: if gen2 {
            Some((prph::UMAG_SB_CPU_2_STATUS, prph::UMAG_SB_CPU_1_STATUS))
        } else if matches!(family, Family::F7000) {
            None
        } else {
            Some((prph::SB_CPU_2_STATUS, prph::SB_CPU_1_STATUS))
        },
    }
}

/// [`FamilyInfo`] for every family, in [`Family`] order.
pub static FAMILIES: [FamilyInfo; 8] = [
    row(Family::F7000),
    row(Family::F8000),
    row(Family::F9000),
    row(Family::F22000),
    row(Family::Ax210),
    row(Family::Bz),
    row(Family::Sc),
    row(Family::Dr),
];

impl Family {
    /// This family's behaviour row.
    #[must_use]
    pub const fn info(self) -> &'static FamilyInfo {
        &FAMILIES[self as usize]
    }
}

/// `IWL_LONG_WD_TIMEOUT`, ms.
pub const IWL_LONG_WD_TIMEOUT: u32 = 10_000;
/// `IWL_DEFAULT_QUEUE_SIZE_HE`.
pub const IWL_DEFAULT_QUEUE_SIZE_HE: u32 = 1024;
/// `IWL_DEFAULT_QUEUE_SIZE_EHT`.
pub const IWL_DEFAULT_QUEUE_SIZE_EHT: u32 = 512 * 4;
/// `API_IS_CORE_START`: an API version of 1000 + *n* is "core *n*".
pub const API_IS_CORE_START: u16 = 1000;

const SHADOW_L1: CfgFlags = CfgFlags(CfgFlags::SHADOW_REG.0 | CfgFlags::PCIE_L1_ALLOWED.0);
const SHADOW_L1_NO_APMG: CfgFlags = CfgFlags(SHADOW_L1.0 | CfgFlags::APMG_NOT_SUPPORTED.0);

/// `iwl7000_base` (`cfg/7000.c`).
pub const BASE_7000: BaseParams = BaseParams {
    name: "iwl7000_base",
    num_of_queues: 31,
    max_tfd_queue_size: 256,
    wd_timeout_ms: IWL_LONG_WD_TIMEOUT,
    min_txq_size: 0,
    min_ba_txq_size: 0,
    mac_addr_from_csr: 0,
    ucode_api_min: 17,
    ucode_api_max: 29,
    flags: CfgFlags(SHADOW_L1.0 | CfgFlags::APMG_WAKE_UP_WA.0),
};
/// `iwl8000_base` (`cfg/8000.c`).
pub const BASE_8000: BaseParams = BaseParams {
    name: "iwl8000_base",
    num_of_queues: 31,
    max_tfd_queue_size: 256,
    wd_timeout_ms: IWL_LONG_WD_TIMEOUT,
    min_txq_size: 0,
    min_ba_txq_size: 0,
    mac_addr_from_csr: 0,
    ucode_api_min: 22,
    ucode_api_max: 36,
    flags: SHADOW_L1_NO_APMG,
};
/// `iwl9000_base` (`cfg/9000.c`).
pub const BASE_9000: BaseParams = BaseParams {
    name: "iwl9000_base",
    num_of_queues: 31,
    max_tfd_queue_size: 256,
    wd_timeout_ms: IWL_LONG_WD_TIMEOUT,
    min_txq_size: 0,
    min_ba_txq_size: 0,
    mac_addr_from_csr: 0x380,
    ucode_api_min: 30,
    ucode_api_max: 46,
    flags: SHADOW_L1_NO_APMG,
};
/// `iwl_22000_base` (`cfg/22000.c`).
pub const BASE_22000: BaseParams = BaseParams {
    name: "iwl_22000_base",
    num_of_queues: 512,
    max_tfd_queue_size: 256,
    wd_timeout_ms: IWL_LONG_WD_TIMEOUT,
    min_txq_size: 0,
    min_ba_txq_size: 0,
    mac_addr_from_csr: 0x380,
    ucode_api_min: 77,
    ucode_api_max: 77,
    flags: SHADOW_L1_NO_APMG,
};
/// `iwl_ax210_base` (`cfg/ax210.c`).
pub const BASE_AX210: BaseParams = BaseParams {
    name: "iwl_ax210_base",
    num_of_queues: 512,
    max_tfd_queue_size: 65536,
    wd_timeout_ms: IWL_LONG_WD_TIMEOUT,
    min_txq_size: 128,
    min_ba_txq_size: IWL_DEFAULT_QUEUE_SIZE_HE,
    mac_addr_from_csr: 0x380,
    ucode_api_min: 89,
    ucode_api_max: 89,
    flags: SHADOW_L1_NO_APMG,
};
/// `iwl_bz_base` (`cfg/bz.c`).
pub const BASE_BZ: BaseParams = BaseParams {
    name: "iwl_bz_base",
    num_of_queues: 512,
    max_tfd_queue_size: 65536,
    wd_timeout_ms: IWL_LONG_WD_TIMEOUT,
    min_txq_size: 128,
    min_ba_txq_size: IWL_DEFAULT_QUEUE_SIZE_EHT,
    mac_addr_from_csr: 0x30,
    ucode_api_min: API_IS_CORE_START + 102,
    ucode_api_max: API_IS_CORE_START + 109,
    flags: SHADOW_L1_NO_APMG,
};
/// `iwl_sc_base` (`cfg/sc.c`).
pub const BASE_SC: BaseParams = BaseParams {
    name: "iwl_sc_base",
    ..BASE_BZ
};
/// `iwl_dr_base` (`cfg/dr.c`).
pub const BASE_DR: BaseParams = BaseParams {
    name: "iwl_dr_base",
    ..BASE_BZ
};

const fn mac(
    name: &'static str,
    family: Family,
    base: &'static BaseParams,
    flags: CfgFlags,
) -> MacCfg {
    MacCfg {
        name,
        family,
        base,
        umac_prph_offset: 0,
        xtal_latency_us: 0,
        ltr_delay: LtrDelay::None,
        flags,
    }
}

const G2: CfgFlags = CfgFlags(CfgFlags::GEN2.0 | CfgFlags::MQ_RX.0);
const G2I: CfgFlags = CfgFlags(G2.0 | CfgFlags::INTEGRATED.0);
const G2I_LLX: CfgFlags = CfgFlags(G2I.0 | CfgFlags::LOW_LATENCY_XTAL.0);
const MQI: CfgFlags = CfgFlags(CfgFlags::MQ_RX.0 | CfgFlags::INTEGRATED.0);

/// `iwl7000_mac_cfg`.
pub const MAC_7000: MacCfg = mac("iwl7000_mac_cfg", Family::F7000, &BASE_7000, CfgFlags::NONE);
/// `iwl8000_mac_cfg`.
pub const MAC_8000: MacCfg = mac("iwl8000_mac_cfg", Family::F8000, &BASE_8000, CfgFlags::NONE);
/// `iwl9000_mac_cfg`.
pub const MAC_9000: MacCfg = mac(
    "iwl9000_mac_cfg",
    Family::F9000,
    &BASE_9000,
    CfgFlags::MQ_RX,
);
/// `iwl9560_mac_cfg`.
pub const MAC_9560: MacCfg = MacCfg {
    xtal_latency_us: 650,
    ..mac("iwl9560_mac_cfg", Family::F9000, &BASE_9000, MQI)
};
/// `iwl9560_long_latency_mac_cfg`.
pub const MAC_9560_LONG_LATENCY: MacCfg = MacCfg {
    xtal_latency_us: 2820,
    ..mac(
        "iwl9560_long_latency_mac_cfg",
        Family::F9000,
        &BASE_9000,
        MQI,
    )
};
/// `iwl9560_shared_clk_mac_cfg` (`extra_phy_cfg_flags =
/// FW_PHY_CFG_SHARED_CLK`, an op-mode matter).
pub const MAC_9560_SHARED_CLK: MacCfg = MacCfg {
    xtal_latency_us: 670,
    ..mac("iwl9560_shared_clk_mac_cfg", Family::F9000, &BASE_9000, MQI)
};
/// `iwl_qu_mac_cfg`.
pub const MAC_QU: MacCfg = MacCfg {
    xtal_latency_us: 500,
    ltr_delay: LtrDelay::Us200,
    ..mac("iwl_qu_mac_cfg", Family::F22000, &BASE_22000, G2I)
};
/// `iwl_qu_medium_latency_mac_cfg`.
pub const MAC_QU_MEDIUM_LATENCY: MacCfg = MacCfg {
    xtal_latency_us: 1820,
    ltr_delay: LtrDelay::Us1820,
    ..mac(
        "iwl_qu_medium_latency_mac_cfg",
        Family::F22000,
        &BASE_22000,
        G2I,
    )
};
/// `iwl_qu_long_latency_mac_cfg`.
pub const MAC_QU_LONG_LATENCY: MacCfg = MacCfg {
    xtal_latency_us: 12000,
    ltr_delay: LtrDelay::Us2500,
    ..mac(
        "iwl_qu_long_latency_mac_cfg",
        Family::F22000,
        &BASE_22000,
        G2I_LLX,
    )
};
/// `iwl_ax200_mac_cfg`.
pub const MAC_AX200: MacCfg = mac(
    "iwl_ax200_mac_cfg",
    Family::F22000,
    &BASE_22000,
    CfgFlags(G2.0 | CfgFlags::BISR_WORKAROUND.0),
);
/// `iwl_ty_mac_cfg`.
pub const MAC_TY: MacCfg = MacCfg {
    umac_prph_offset: 0x30_0000,
    xtal_latency_us: 500,
    ..mac("iwl_ty_mac_cfg", Family::Ax210, &BASE_AX210, G2)
};
/// `iwl_so_mac_cfg`.
pub const MAC_SO: MacCfg = MacCfg {
    umac_prph_offset: 0x30_0000,
    xtal_latency_us: 500,
    ltr_delay: LtrDelay::Us200,
    ..mac("iwl_so_mac_cfg", Family::Ax210, &BASE_AX210, G2I)
};
/// `iwl_so_long_latency_mac_cfg`.
pub const MAC_SO_LONG_LATENCY: MacCfg = MacCfg {
    umac_prph_offset: 0x30_0000,
    xtal_latency_us: 12000,
    ltr_delay: LtrDelay::Us2500,
    ..mac(
        "iwl_so_long_latency_mac_cfg",
        Family::Ax210,
        &BASE_AX210,
        G2I_LLX,
    )
};
/// `iwl_so_long_latency_imr_mac_cfg`.
pub const MAC_SO_LONG_LATENCY_IMR: MacCfg = MacCfg {
    umac_prph_offset: 0x30_0000,
    xtal_latency_us: 12000,
    ltr_delay: LtrDelay::Us2500,
    ..mac(
        "iwl_so_long_latency_imr_mac_cfg",
        Family::Ax210,
        &BASE_AX210,
        CfgFlags(G2I_LLX.0 | CfgFlags::IMR_ENABLED.0),
    )
};
/// `iwl_ma_mac_cfg`.
pub const MAC_MA: MacCfg = MacCfg {
    umac_prph_offset: 0x30_0000,
    ..mac("iwl_ma_mac_cfg", Family::Ax210, &BASE_AX210, G2I)
};
/// `iwl_bz_mac_cfg`.
pub const MAC_BZ: MacCfg = MacCfg {
    umac_prph_offset: 0x30_0000,
    xtal_latency_us: 12000,
    ltr_delay: LtrDelay::Us2500,
    ..mac("iwl_bz_mac_cfg", Family::Bz, &BASE_BZ, G2I_LLX)
};
/// `iwl_gl_mac_cfg` (discrete Bz).
pub const MAC_GL: MacCfg = MacCfg {
    umac_prph_offset: 0x30_0000,
    xtal_latency_us: 12000,
    ..mac(
        "iwl_gl_mac_cfg",
        Family::Bz,
        &BASE_BZ,
        CfgFlags(G2.0 | CfgFlags::LOW_LATENCY_XTAL.0),
    )
};
/// `iwl_sc_mac_cfg`.
pub const MAC_SC: MacCfg = MacCfg {
    umac_prph_offset: 0x30_0000,
    xtal_latency_us: 12000,
    ltr_delay: LtrDelay::Us2500,
    ..mac("iwl_sc_mac_cfg", Family::Sc, &BASE_SC, G2I_LLX)
};
/// `iwl_dr_mac_cfg` (no PCI id binds it yet).
pub const MAC_DR: MacCfg = MacCfg {
    umac_prph_offset: 0x30_0000,
    xtal_latency_us: 12000,
    ltr_delay: LtrDelay::Us2500,
    ..mac("iwl_dr_mac_cfg", Family::Dr, &BASE_DR, G2I_LLX)
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows_are_in_family_order() {
        for (i, r) in FAMILIES.iter().enumerate() {
            assert_eq!(r.family as usize, i);
        }
    }

    /// The comparisons Linux makes against `device_family`, row by row.
    #[test]
    fn rows_match_linux_family_ladders() {
        use Family::*;
        assert_eq!(F22000.info().boot, Boot::ContextInfo);
        assert_eq!(Ax210.info().boot, Boot::ContextInfoV2);
        assert_eq!(F9000.info().boot, Boot::SecureSectionLoad);
        assert_eq!(F8000.info().boot, Boot::SecureSectionLoad);
        assert_eq!(F7000.info().boot, Boot::SectionLoad);
        assert_eq!(F9000.info().tfd, TfdFormat::Gen1);
        assert_eq!(F22000.info().tfd, TfdFormat::Tfh);
        assert!(F7000.info().tx_start_l1_active && !F8000.info().tx_start_l1_active);
        assert_eq!(F9000.info().rx, RxFormat::Mq);
        assert_eq!(F22000.info().rx, RxFormat::Mq);
        assert_eq!(Ax210.info().rx, RxFormat::Td);
        assert_eq!(Bz.info().rx, RxFormat::TdBz);
        assert_eq!(Sc.info().rx, RxFormat::TdBz);
        assert_eq!(F8000.info().rx, RxFormat::Legacy);
        assert_eq!(Ax210.info().nic_access, NicAccess::Classic);
        assert_eq!(Bz.info().nic_access, NicAccess::Bz);
        assert_eq!(F22000.info().doorbell, Doorbell::UregNmiDriver);
        assert_eq!(Ax210.info().doorbell, Doorbell::Isr6);
        assert_eq!(Dr.info().doorbell, Doorbell::Csr);
        assert_eq!(F22000.info().prph_mask, 0x000F_FFFF);
        assert_eq!(Ax210.info().prph_mask, 0x00FF_FFFF);
        assert!(F7000.info().dis_l0s_exit_timer && !F8000.info().dis_l0s_exit_timer);
        assert!(!F8000.info().rfkill_wake_l1a && F9000.info().rfkill_wake_l1a);
    }

    #[test]
    fn command_queue_sizes() {
        assert_eq!(MAC_QU.cmd_queue_size(), 32);
        assert_eq!(MAC_TY.cmd_queue_size(), 128);
        assert_eq!(MAC_BZ.cmd_queue_size(), 128);
        assert!(MAC_AX200.has(CfgFlags::BISR_WORKAROUND));
        assert!(MAC_BZ.has(CfgFlags::APMG_NOT_SUPPORTED));
        assert!(!MAC_7000.has(CfgFlags::APMG_NOT_SUPPORTED));
    }
}
