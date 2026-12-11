//! The UFSHCI register map (JESD223, Linux `include/ufs/ufshci.h`).
//!
//! Every name here is the Linux `#define`/`enum` name so a reader can
//! cross-reference `ufshcd.c`; field names inside the `bitfield!` types are
//! the spec's mnemonics (`NUTRS`, `UCRDY`, `UTRCS`, ...).
//!
//! The register space is one BAR (memory BAR 0 on PCI). The standard block
//! is `0x00..0xA0`; the crypto block starts at `0x100`; the MCQ global
//! configuration at `0x300`; the MCQ per-queue configuration block at
//! `MCQCAP.QCFGPTR * 0x200`; the MCQ operation and runtime registers
//! wherever `SQDAO`/`SQISAO`/`CQDAO`/`CQISAO` (or a vendor table) put them.

use hw::bitfield;

hw::bitfield! {
    /// `CAP` (00h): Controller Capabilities.
    pub struct Cap(u32) {
        /// Number of UTP Transfer Request Slots, 0's based. Legacy
        /// single-doorbell mode uses the low 5 bits
        /// (`MASK_TRANSFER_REQUESTS_SLOTS_SDB`), MCQ all 8
        /// (`MASK_TRANSFER_REQUESTS_SLOTS_MCQ`: the MAC).
        NUTRS: [0..8],
        /// Number of outstanding READY TO TRANSFER requests, 0's based
        /// (`MASK_NUMBER_OUTSTANDING_RTT`).
        NORTT: [8..16],
        /// Number of UTP Task Management Request Slots, 0's based
        /// (`MASK_TASK_MANAGEMENT_REQUEST_SLOTS`).
        NUTMRS: [16..19],
        /// Extra header segment supported in UTRD (`MASK_EHSLUTRD_SUPPORTED`).
        EHSLUTRDS: [22],
        /// Auto-Hibernation supported (`MASK_AUTO_HIBERN8_SUPPORT`).
        AUTOH8: [23],
        /// 64-bit addressing supported (`MASK_64_ADDRESSING_SUPPORT`).
        S64AS: [24],
        /// Out-of-order data delivery supported.
        OODDS: [25],
        /// UIC DME_TEST_MODE command supported.
        UICDMETMS: [26],
        /// Crypto supported (`MASK_CRYPTO_SUPPORT`).
        CS: [28],
        /// Legacy single doorbell support *removed* (`MASK_LSDB_SUPPORT`;
        /// 0 means legacy mode is available).
        LSDBS: [29],
        /// Multi-circular queue supported (`MASK_MCQ_SUPPORT`).
        MCQS: [30],
    }
}

impl Cap {
    /// Transfer request slots in legacy single-doorbell mode
    /// (`hba->nutrs` in `ufshcd_hba_capabilities()`).
    #[inline]
    #[must_use]
    pub const fn nutrs_sdb(self) -> u32 {
        (self.0 & 0x1f) + 1
    }
    /// Maximum active commands in MCQ mode (`ufshcd_get_hba_mac()`).
    #[inline]
    #[must_use]
    pub const fn mac(self) -> u32 {
        (self.0 & 0xff) + 1
    }
    /// Task management slots (`hba->nutmrs`).
    #[inline]
    #[must_use]
    pub const fn nutmrs(self) -> u32 {
        self.get(Self::NUTMRS) + 1
    }
    /// Outstanding RTTs the host supports (`hba->nortt`).
    #[inline]
    #[must_use]
    pub const fn nortt(self) -> u32 {
        self.get(Self::NORTT) + 1
    }
    /// Is legacy single-doorbell mode available (`hba->lsdb_sup`)? The
    /// `BROKEN_LSDBS_CAP` quirk forces yes.
    #[inline]
    #[must_use]
    pub const fn lsdb_supported(self) -> bool {
        !self.is_set(Self::LSDBS)
    }
}

hw::bitfield! {
    /// `MCQCAP` (04h): MCQ Capability.
    pub struct McqCap(u32) {
        /// Maximum number of queues, 0's based (`MAX_QUEUE_SUP`).
        MAXQ: [0..8],
        /// Queue entry size fixed at 32 bytes (SP).
        SP: [8],
        /// Round-robin priority arbitration supported.
        RRP: [9],
        /// Event-specific interrupt supported.
        EIS: [10],
        /// Queue configuration pointer, in 0x200 units (`QCFGPTR`).
        QCFGPTR: [16..24],
        /// Maximum interrupt aggregation count, 0's based.
        MIAG: [24..32],
    }
}

impl McqCap {
    /// Hardware queues the controller offers (`hba_maxq`).
    #[inline]
    #[must_use]
    pub const fn max_queues(self) -> u32 {
        self.get(Self::MAXQ) + 1
    }
    /// Byte offset of the per-queue configuration block
    /// (`ufshcd_mcq_queue_cfg_addr()`).
    #[inline]
    #[must_use]
    pub const fn queue_cfg_addr(self) -> usize {
        self.get(Self::QCFGPTR) as usize * 0x200
    }
}

hw::bitfield! {
    /// `IS` (20h) and `IE` (24h): interrupt status / enable. The bit
    /// positions are the Linux `#define`s of the same names.
    pub struct Intr(u32) {
        /// UTP Transfer Request Completion (`UTP_TRANSFER_REQ_COMPL`).
        UTRCS: [0],
        /// UIC DME_ENDPOINTRESET indication (`UIC_DME_END_PT_RESET`).
        UDEPRI: [1],
        /// UIC error (`UIC_ERROR`).
        UE: [2],
        /// UIC test mode (`UIC_TEST_MODE`).
        UTMS: [3],
        /// UIC power mode status (`UIC_POWER_MODE`).
        UPMS: [4],
        /// UIC hibernate exit (`UIC_HIBERNATE_EXIT`).
        UHXS: [5],
        /// UIC hibernate enter (`UIC_HIBERNATE_ENTER`).
        UHES: [6],
        /// UIC link lost (`UIC_LINK_LOST`).
        ULLS: [7],
        /// UIC link startup (`UIC_LINK_STARTUP`).
        ULSS: [8],
        /// UTP Task Management Request Completion (`UTP_TASK_REQ_COMPL`).
        UTMRCS: [9],
        /// UIC command completion (`UIC_COMMAND_COMPL`).
        UCCS: [10],
        /// Device fatal error (`DEVICE_FATAL_ERROR`).
        DFES: [11],
        /// UTP error (`UTP_ERROR`).
        UTPES: [12],
        /// Host controller fatal error (`CONTROLLER_FATAL_ERROR`).
        HCFES: [16],
        /// System bus fatal error (`SYSTEM_BUS_FATAL_ERROR`).
        SBFES: [17],
        /// Crypto engine fatal error (`CRYPTO_ENGINE_FATAL_ERROR`).
        CEFES: [18],
        /// MCQ completion queue event (`MCQ_CQ_EVENT_STATUS`).
        CQES: [20],
        /// MCQ interrupt aggregation event (`MCQ_IAG_EVENT_STATUS`).
        IAGES: [21],
    }
}

/// `UTP_TRANSFER_REQ_COMPL`.
pub const UTP_TRANSFER_REQ_COMPL: u32 = 0x1;
/// `UIC_DME_END_PT_RESET`.
pub const UIC_DME_END_PT_RESET: u32 = 0x2;
/// `UIC_ERROR`.
pub const UIC_ERROR: u32 = 0x4;
/// `UIC_TEST_MODE`.
pub const UIC_TEST_MODE: u32 = 0x8;
/// `UIC_POWER_MODE`.
pub const UIC_POWER_MODE: u32 = 0x10;
/// `UIC_HIBERNATE_EXIT`.
pub const UIC_HIBERNATE_EXIT: u32 = 0x20;
/// `UIC_HIBERNATE_ENTER`.
pub const UIC_HIBERNATE_ENTER: u32 = 0x40;
/// `UIC_LINK_LOST`.
pub const UIC_LINK_LOST: u32 = 0x80;
/// `UIC_LINK_STARTUP`.
pub const UIC_LINK_STARTUP: u32 = 0x100;
/// `UTP_TASK_REQ_COMPL`.
pub const UTP_TASK_REQ_COMPL: u32 = 0x200;
/// `UIC_COMMAND_COMPL`.
pub const UIC_COMMAND_COMPL: u32 = 0x400;
/// `DEVICE_FATAL_ERROR`.
pub const DEVICE_FATAL_ERROR: u32 = 0x800;
/// `UTP_ERROR`.
pub const UTP_ERROR: u32 = 0x1000;
/// `CONTROLLER_FATAL_ERROR`.
pub const CONTROLLER_FATAL_ERROR: u32 = 0x10000;
/// `SYSTEM_BUS_FATAL_ERROR`.
pub const SYSTEM_BUS_FATAL_ERROR: u32 = 0x20000;
/// `CRYPTO_ENGINE_FATAL_ERROR`.
pub const CRYPTO_ENGINE_FATAL_ERROR: u32 = 0x40000;
/// `MCQ_CQ_EVENT_STATUS`.
pub const MCQ_CQ_EVENT_STATUS: u32 = 0x10_0000;
/// `MCQ_IAG_EVENT_STATUS`.
pub const MCQ_IAG_EVENT_STATUS: u32 = 0x20_0000;

/// `UFSHCD_UIC_HIBERN8_MASK`.
pub const UFSHCD_UIC_HIBERN8_MASK: u32 = UIC_HIBERNATE_ENTER | UIC_HIBERNATE_EXIT;
/// `UFSHCD_UIC_PWR_MASK`.
pub const UFSHCD_UIC_PWR_MASK: u32 = UFSHCD_UIC_HIBERN8_MASK | UIC_POWER_MODE;
/// `UFSHCD_UIC_MASK`: what `ufshcd_hba_execute_hce()` enables.
pub const UFSHCD_UIC_MASK: u32 = UIC_COMMAND_COMPL | UFSHCD_UIC_PWR_MASK;
/// `INT_FATAL_ERRORS`.
pub const INT_FATAL_ERRORS: u32 = DEVICE_FATAL_ERROR
    | CONTROLLER_FATAL_ERROR
    | SYSTEM_BUS_FATAL_ERROR
    | CRYPTO_ENGINE_FATAL_ERROR
    | UIC_LINK_LOST
    | UTP_ERROR;
/// `UFSHCD_ERROR_MASK`.
pub const UFSHCD_ERROR_MASK: u32 = UIC_ERROR | INT_FATAL_ERRORS;
/// `UFSHCD_ENABLE_INTRS`: what `ufshcd_make_hba_operational()` enables.
pub const UFSHCD_ENABLE_INTRS: u32 =
    UTP_TRANSFER_REQ_COMPL | UTP_TASK_REQ_COMPL | UFSHCD_ERROR_MASK;
/// `UFSHCD_ENABLE_MCQ_INTRS` (`ufs-mcq.c`).
pub const UFSHCD_ENABLE_MCQ_INTRS: u32 =
    UTP_TASK_REQ_COMPL | UFSHCD_ERROR_MASK | MCQ_CQ_EVENT_STATUS | MCQ_IAG_EVENT_STATUS;
/// `INTERRUPT_MASK_ALL_VER_11`.
pub const INTERRUPT_MASK_ALL_VER_11: u32 = 0x31FFF;
/// `INTERRUPT_MASK_ALL_VER_21`.
pub const INTERRUPT_MASK_ALL_VER_21: u32 = 0x71FFF;

/// Every interrupt the controller of `version` defines
/// (`ufshcd_get_intr_mask()`).
#[inline]
#[must_use]
pub const fn intr_mask_all(version: u32) -> u32 {
    if version <= ufshci_version(2, 0) {
        INTERRUPT_MASK_ALL_VER_11
    } else {
        INTERRUPT_MASK_ALL_VER_21
    }
}

bitfield! {
    /// `HCS` (30h): Host Controller Status.
    pub struct Hcs(u32) {
        /// Device present (`DEVICE_PRESENT`).
        DP: [0],
        /// UTP Transfer Request List ready (`UTP_TRANSFER_REQ_LIST_READY`).
        UTRLRDY: [1],
        /// UTP Task Management Request List ready (`UTP_TASK_REQ_LIST_READY`).
        UTMRLRDY: [2],
        /// UIC command ready (`UIC_COMMAND_READY`).
        UCRDY: [3],
        /// Host error indicator.
        HEI: [4],
        /// Device error indicator.
        DEI: [5],
        /// UIC power mode change request status
        /// (`UIC_POWER_MODE_CHANGE_REQ_STATUS_MASK`): one of [`upmcrs`].
        UPMCRS: [8..11],
    }
}

impl Hcs {
    /// `UFSHCD_STATUS_READY`: all three lists/UIC ready
    /// (`ufshcd_get_lists_status()` == 0).
    #[inline]
    #[must_use]
    pub const fn lists_ready(self) -> bool {
        self.0 & UFSHCD_STATUS_READY == UFSHCD_STATUS_READY
    }
}

/// `UFSHCD_STATUS_READY`.
pub const UFSHCD_STATUS_READY: u32 = 0x2 | 0x4 | 0x8;

/// Values of `HCS.UPMCRS` (the `PWR_*` enum).
pub mod upmcrs {
    /// `PWR_OK`.
    pub const PWR_OK: u32 = 0x0;
    /// `PWR_LOCAL`: the request completed locally (the success value
    /// `ufshcd_uic_pwr_ctrl()` wants).
    pub const PWR_LOCAL: u32 = 0x01;
    /// `PWR_REMOTE`.
    pub const PWR_REMOTE: u32 = 0x02;
    /// `PWR_BUSY`.
    pub const PWR_BUSY: u32 = 0x03;
    /// `PWR_ERROR_CAP`.
    pub const PWR_ERROR_CAP: u32 = 0x04;
    /// `PWR_FATAL_ERROR`.
    pub const PWR_FATAL_ERROR: u32 = 0x05;
}

bitfield! {
    /// `HCE` (34h): Host Controller Enable.
    pub struct Hce(u32) {
        /// Host controller enable (`CONTROLLER_ENABLE`).
        HCE: [0],
        /// Crypto general enable (`CRYPTO_GENERAL_ENABLE`).
        CGE: [1],
    }
}

/// `UECPA`/`UECDL`/`UECN`/`UECT`/`UECDME` bit 31: the code is valid
/// (`UIC_PHY_ADAPTER_LAYER_ERROR` and siblings).
pub const UIC_LAYER_ERROR: u32 = 0x8000_0000;
/// `UIC_PHY_ADAPTER_LAYER_ERROR_CODE_MASK`.
pub const UIC_PHY_ADAPTER_LAYER_ERROR_CODE_MASK: u32 = 0x1F;
/// `UIC_PHY_ADAPTER_LAYER_LANE_ERR_MASK`.
pub const UIC_PHY_ADAPTER_LAYER_LANE_ERR_MASK: u32 = 0xF;
/// `UIC_PHY_ADAPTER_LAYER_GENERIC_ERROR`: a LINERESET was seen.
pub const UIC_PHY_ADAPTER_LAYER_GENERIC_ERROR: u32 = 0x10;
/// `UIC_DATA_LINK_LAYER_ERROR_CODE_MASK`.
pub const UIC_DATA_LINK_LAYER_ERROR_CODE_MASK: u32 = 0xFFFF;
/// `UIC_DATA_LINK_LAYER_ERROR_NAC_RECEIVED`.
pub const UIC_DATA_LINK_LAYER_ERROR_NAC_RECEIVED: u32 = 0x0001;
/// `UIC_DATA_LINK_LAYER_ERROR_TCx_REPLAY_TIMEOUT`.
pub const UIC_DATA_LINK_LAYER_ERROR_TCX_REPLAY_TIMEOUT: u32 = 0x0002;
/// `UIC_DATA_LINK_LAYER_ERROR_PA_INIT`.
pub const UIC_DATA_LINK_LAYER_ERROR_PA_INIT: u32 = 0x2000;
/// `UIC_NETWORK_LAYER_ERROR_CODE_MASK`.
pub const UIC_NETWORK_LAYER_ERROR_CODE_MASK: u32 = 0x7;
/// `UIC_TRANSPORT_LAYER_ERROR_CODE_MASK`.
pub const UIC_TRANSPORT_LAYER_ERROR_CODE_MASK: u32 = 0x7F;
/// `UIC_DME_ERROR_CODE_MASK`.
pub const UIC_DME_ERROR_CODE_MASK: u32 = 0x1;
/// `UIC_DME_QOS_MASK`.
pub const UIC_DME_QOS_MASK: u32 = 0xE;

bitfield! {
    /// `UTRIACR` (4Ch): UTP Transfer Request Interrupt Aggregation Control.
    pub struct Utriacr(u32) {
        /// Interrupt aggregation timeout, 40 µs units (`INT_AGGR_TIMEOUT_VAL_MASK`).
        IATOVAL: [0..8],
        /// Interrupt aggregation counter threshold (`INT_AGGR_COUNTER_THRESHOLD_MASK`).
        IACTH: [8..13],
        /// Counter and timer reset (`INT_AGGR_COUNTER_AND_TIMER_RESET`).
        CTR: [16],
        /// Interrupt aggregation status (`INT_AGGR_STATUS_BIT`).
        IASB: [20],
        /// Threshold/timeout write enable (`INT_AGGR_PARAM_WRITE`).
        IAPWEN: [24],
        /// Interrupt aggregation enable (`INT_AGGR_ENABLE`).
        IAEN: [31],
    }
}

impl Utriacr {
    /// `ufshcd_config_intr_aggr(cnt, tmout)`.
    #[inline]
    #[must_use]
    pub const fn config(cnt: u8, tmout: u8) -> Self {
        Self(0)
            .with(Self::IAEN, 1)
            .with(Self::IAPWEN, 1)
            .with(Self::IACTH, cnt as u32)
            .with(Self::IATOVAL, tmout as u32)
    }
    /// `ufshcd_reset_intr_aggr()`.
    pub const RESET: Self = Self(0x8000_0000 | 0x1_0000);
}

/// `INT_AGGR_DEF_TO`: the default aggregation timeout, in 40 µs units.
pub const INT_AGGR_DEF_TO: u8 = 0x02;

hw::regs! {
    /// The UFSHCI standard register block and the MCQ global configuration
    /// (`include/ufs/ufshci.h` `enum { REG_* }`). The per-queue MCQ blocks
    /// ([`mcq_cfg`], [`mcq_opr`]) sit at run-time offsets and are not rows.
    pub map UFS {
        /// `REG_CONTROLLER_CAPABILITIES`.
        REG_CONTROLLER_CAPABILITIES: Cap = 0x00;
        /// `REG_MCQCAP`.
        REG_MCQCAP: McqCap = 0x04;
        /// `REG_UFS_VERSION`.
        REG_UFS_VERSION: u32 = 0x08;
        /// `REG_EXT_CONTROLLER_CAPABILITIES`.
        REG_EXT_CONTROLLER_CAPABILITIES: u32 = 0x0C;
        /// `REG_CONTROLLER_PID`.
        REG_CONTROLLER_PID: u32 = 0x10;
        /// `REG_CONTROLLER_MID`.
        REG_CONTROLLER_MID: u32 = 0x14;
        /// `REG_AUTO_HIBERNATE_IDLE_TIMER`.
        REG_AUTO_HIBERNATE_IDLE_TIMER: u32 = 0x18;
        /// `REG_INTERRUPT_STATUS` (RW1C).
        REG_INTERRUPT_STATUS: Intr = 0x20, unordered;
        /// `REG_INTERRUPT_ENABLE`.
        REG_INTERRUPT_ENABLE: Intr = 0x24, unordered;
        /// `REG_CONTROLLER_STATUS`.
        REG_CONTROLLER_STATUS: Hcs = 0x30;
        /// `REG_CONTROLLER_ENABLE`.
        REG_CONTROLLER_ENABLE: Hce = 0x34;
        /// `REG_UIC_ERROR_CODE_PHY_ADAPTER_LAYER` (UECPA; clears on read).
        REG_UIC_ERROR_CODE_PHY_ADAPTER_LAYER: u32 = 0x38;
        /// `REG_UIC_ERROR_CODE_DATA_LINK_LAYER` (UECDL).
        REG_UIC_ERROR_CODE_DATA_LINK_LAYER: u32 = 0x3C;
        /// `REG_UIC_ERROR_CODE_NETWORK_LAYER` (UECN).
        REG_UIC_ERROR_CODE_NETWORK_LAYER: u32 = 0x40;
        /// `REG_UIC_ERROR_CODE_TRANSPORT_LAYER` (UECT).
        REG_UIC_ERROR_CODE_TRANSPORT_LAYER: u32 = 0x44;
        /// `REG_UIC_ERROR_CODE_DME` (UECDME).
        REG_UIC_ERROR_CODE_DME: u32 = 0x48;
        /// `REG_UTP_TRANSFER_REQ_INT_AGG_CONTROL`.
        REG_UTP_TRANSFER_REQ_INT_AGG_CONTROL: Utriacr = 0x4C, unordered;
        /// `REG_UTP_TRANSFER_REQ_LIST_BASE_L`.
        REG_UTP_TRANSFER_REQ_LIST_BASE_L: u32 = 0x50;
        /// `REG_UTP_TRANSFER_REQ_LIST_BASE_H`.
        REG_UTP_TRANSFER_REQ_LIST_BASE_H: u32 = 0x54;
        /// `REG_UTP_TRANSFER_REQ_DOOR_BELL` (UTRLDBR).
        REG_UTP_TRANSFER_REQ_DOOR_BELL: u32 = 0x58;
        /// `REG_UTP_TRANSFER_REQ_LIST_CLEAR` (UTRLCLR: write 0 to clear a slot).
        REG_UTP_TRANSFER_REQ_LIST_CLEAR: u32 = 0x5C;
        /// `REG_UTP_TRANSFER_REQ_LIST_RUN_STOP` (UTRLRSR).
        REG_UTP_TRANSFER_REQ_LIST_RUN_STOP: u32 = 0x60;
        /// `REG_UTP_TASK_REQ_LIST_BASE_L`.
        REG_UTP_TASK_REQ_LIST_BASE_L: u32 = 0x70;
        /// `REG_UTP_TASK_REQ_LIST_BASE_H`.
        REG_UTP_TASK_REQ_LIST_BASE_H: u32 = 0x74;
        /// `REG_UTP_TASK_REQ_DOOR_BELL` (UTMRLDBR).
        REG_UTP_TASK_REQ_DOOR_BELL: u32 = 0x78;
        /// `REG_UTP_TASK_REQ_LIST_CLEAR` (UTMRLCLR).
        REG_UTP_TASK_REQ_LIST_CLEAR: u32 = 0x7C;
        /// `REG_UTP_TASK_REQ_LIST_RUN_STOP` (UTMRLRSR).
        REG_UTP_TASK_REQ_LIST_RUN_STOP: u32 = 0x80;
        /// `REG_UIC_COMMAND` (UICCMD).
        REG_UIC_COMMAND: u32 = 0x90;
        /// `REG_UIC_COMMAND_ARG_1`.
        REG_UIC_COMMAND_ARG_1: u32 = 0x94;
        /// `REG_UIC_COMMAND_ARG_2`.
        REG_UIC_COMMAND_ARG_2: u32 = 0x98;
        /// `REG_UIC_COMMAND_ARG_3`.
        REG_UIC_COMMAND_ARG_3: u32 = 0x9C;
        /// `REG_UFS_CCAP`.
        REG_UFS_CCAP: u32 = 0x100;
        /// `REG_UFS_MEM_CFG`: MCQ global configuration.
        REG_UFS_MEM_CFG: u32 = 0x300;
        /// `REG_UFS_MCQ_CFG`.
        REG_UFS_MCQ_CFG: u32 = 0x380;
        /// `REG_UFS_ESILBA`.
        REG_UFS_ESILBA: u32 = 0x384;
        /// `REG_UFS_ESIUBA`.
        REG_UFS_ESIUBA: u32 = 0x388;
    }
}

/// `UFSHCI_REG_SPACE_SIZE`.
pub const UFSHCI_REG_SPACE_SIZE: usize = 0xA0;

/// `UTP_TRANSFER_REQ_LIST_RUN_STOP_BIT`.
pub const UTP_TRANSFER_REQ_LIST_RUN_STOP_BIT: u32 = 0x1;
/// `UTP_TASK_REQ_LIST_RUN_STOP_BIT`.
pub const UTP_TASK_REQ_LIST_RUN_STOP_BIT: u32 = 0x1;
/// `MCQ_MODE_SELECT` in `REG_UFS_MEM_CFG`.
pub const MCQ_MODE_SELECT: u32 = 1 << 0;
/// `ESI_ENABLE` in `REG_UFS_MEM_CFG`.
pub const ESI_ENABLE: u32 = 1 << 1;
/// `MCQ_CFG_MAC_MASK` (bits 16:8 of `REG_UFS_MCQ_CFG`): max active
/// commands, 0's based.
pub const MCQ_CFG_MAC_MASK: u32 = 0x1_FF00;

/// Size of one queue's block in the MCQ configuration space
/// (`MCQ_QCFG_SIZE`).
pub const MCQ_QCFG_SIZE: usize = 0x40;

/// Per-queue MCQ configuration registers, relative to the queue's block
/// (`ufshcd_mcq_cfg_offset(reg, i) = reg + MCQ_QCFG_SIZE * i` past
/// [`McqCap::queue_cfg_addr`]).
pub mod mcq_cfg {
    use hw::mmio::Reg;
    /// `REG_SQATTR`: enable, size, CQ id.
    pub const REG_SQATTR: Reg<u32> = Reg::new(0x0);
    /// `REG_SQLBA`.
    pub const REG_SQLBA: Reg<u32> = Reg::new(0x4);
    /// `REG_SQUBA`.
    pub const REG_SQUBA: Reg<u32> = Reg::new(0x8);
    /// `REG_SQDAO`: SQ doorbell address offset.
    pub const REG_SQDAO: Reg<u32> = Reg::new(0xC);
    /// `REG_SQISAO`: SQ interrupt status address offset.
    pub const REG_SQISAO: Reg<u32> = Reg::new(0x10);
    /// `REG_CQATTR`: enable, size.
    pub const REG_CQATTR: Reg<u32> = Reg::new(0x20);
    /// `REG_CQLBA`.
    pub const REG_CQLBA: Reg<u32> = Reg::new(0x24);
    /// `REG_CQUBA`.
    pub const REG_CQUBA: Reg<u32> = Reg::new(0x28);
    /// `REG_CQDAO`: CQ doorbell address offset.
    pub const REG_CQDAO: Reg<u32> = Reg::new(0x2C);
    /// `REG_CQISAO`: CQ interrupt status address offset.
    pub const REG_CQISAO: Reg<u32> = Reg::new(0x30);
    /// `QUEUE_EN_OFFSET`.
    pub const QUEUE_EN: u32 = 1 << 31;
    /// `QUEUE_ID_OFFSET`: the CQ id in `SQATTR`.
    pub const QUEUE_ID_OFFSET: u32 = 16;
    /// `MCQ_ENTRY_SIZE_IN_DWORD`.
    pub const MCQ_ENTRY_SIZE_IN_DWORD: u32 = 8;

    /// `SQATTR`/`CQATTR` value for an enabled queue of `entries` 32-byte
    /// entries (`ufshcd_mcq_make_queues_operational()`: `qsize =
    /// max_entries * MCQ_ENTRY_SIZE_IN_DWORD - 1`), bound to CQ `cqid`
    /// (ignored for `CQATTR`).
    #[inline]
    #[must_use]
    pub const fn attr(entries: u32, cqid: u32, sq: bool) -> u32 {
        let qsize = (entries * MCQ_ENTRY_SIZE_IN_DWORD - 1) & 0xffff;
        let id = if sq { cqid << QUEUE_ID_OFFSET } else { 0 };
        QUEUE_EN | qsize | id
    }
}

/// MCQ operation and runtime registers, relative to each queue's
/// doorbell / interrupt-status block (`enum ufshcd_mcq_opr`).
pub mod mcq_opr {
    use hw::mmio::Reg;
    /// `REG_SQHP`: SQ head pointer, in bytes.
    pub const REG_SQHP: Reg<u32> = Reg::new(0x0);
    /// `REG_SQTP`: SQ tail pointer (the SQ doorbell), in bytes.
    pub const REG_SQTP: Reg<u32> = Reg::new(0x4);
    /// `REG_SQRTC`: SQ run-time command.
    pub const REG_SQRTC: Reg<u32> = Reg::new(0x8);
    /// `REG_SQCTI`: SQ cleanup task identifier.
    pub const REG_SQCTI: Reg<u32> = Reg::new(0xC);
    /// `REG_SQRTS`: SQ run-time status.
    pub const REG_SQRTS: Reg<u32> = Reg::new(0x10);
    /// `REG_CQHP`: CQ head pointer (the CQ doorbell), in bytes.
    pub const REG_CQHP: Reg<u32> = Reg::new(0x0);
    /// `REG_CQTP`: CQ tail pointer, in bytes.
    pub const REG_CQTP: Reg<u32> = Reg::new(0x4);
    /// `REG_CQIS`: CQ interrupt status (RW1C).
    pub const REG_CQIS: Reg<u32> = Reg::new(0x0);
    /// `REG_CQIE`: CQ interrupt enable.
    pub const REG_CQIE: Reg<u32> = Reg::new(0x4);
    /// `REG_MCQIACR`: per-CQ interrupt aggregation control.
    pub const REG_MCQIACR: Reg<u32> = Reg::new(0x8);
    /// `SQ_START`.
    pub const SQ_START: u32 = 0x0;
    /// `SQ_STOP`.
    pub const SQ_STOP: u32 = 0x1;
    /// `SQ_ICU`: initiate cleanup.
    pub const SQ_ICU: u32 = 0x2;
    /// `SQ_STS`: the SQ is stopped.
    pub const SQ_STS: u32 = 0x1;
    /// `SQ_CUS`: cleanup done.
    pub const SQ_CUS: u32 = 0x2;
    /// `SQ_ICU_ERR_CODE_MASK`: the cleanup return code in `SQRTS`.
    pub const SQ_ICU_ERR_CODE_MASK: u32 = 0xF0;
    /// `UFSHCD_MCQ_CQIS_TAIL_ENT_PUSH_STS`.
    pub const CQIS_TAIL_ENT_PUSH_STS: u32 = 0x1;
}

/// Linux's comparable UFSHCI version number: `major << 8 | minor << 4`
/// (`ufshci_version()`).
#[inline]
#[must_use]
pub const fn ufshci_version(major: u32, minor: u32) -> u32 {
    (major << 8) + (minor << 4)
}

/// `REG_UFS_VERSION` as Linux compares it (`ufshcd_get_ufs_version()`):
/// 2.x and later already read `major << 8 | minor << 4`; 1.x controllers
/// (bit 16 set) are converted with Linux's exact expression, which passes
/// `ver & 0x100` as the minor number.
#[inline]
#[must_use]
pub const fn normalize_version(raw: u32) -> u32 {
    if raw & 0x0001_0000 != 0 {
        ufshci_version(1, raw & 0x0000_0100)
    } else {
        raw
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn masks_match_linux() {
        assert_eq!(UFSHCD_UIC_MASK, 0x470);
        assert_eq!(INT_FATAL_ERRORS, 0x71880);
        assert_eq!(UFSHCD_ERROR_MASK, 0x71884);
        assert_eq!(UFSHCD_ENABLE_INTRS, 0x71A85);
        assert!(Intr(UTP_TASK_REQ_COMPL).is_set(Intr::UTMRCS));
        assert!(Intr(MCQ_IAG_EVENT_STATUS).is_set(Intr::IAGES));
        assert_eq!(Utriacr::config(31, INT_AGGR_DEF_TO).0, 0x8100_1F02);
        assert_eq!(mcq_cfg::attr(65, 1, true), 0x8001_0207);
    }

    #[test]
    fn map_names_registers() {
        let hit = hw::regmap::lookup(UFS, 0x58).expect("UTRLDBR");
        assert_eq!(hit.reg.name, "REG_UTP_TRANSFER_REQ_DOOR_BELL");
        assert!(!hw::regmap::lookup(UFS, 0x20).unwrap().reg.ordered);
        assert_eq!(REG_CONTROLLER_ENABLE.offset, 0x34);
    }

    #[test]
    fn cap_fields() {
        let cap = Cap(0x4387_1F1F);
        assert_eq!(cap.nutrs_sdb(), 32);
        assert_eq!(cap.mac(), 32);
        assert_eq!(cap.nutmrs(), 8);
        assert!(cap.is_set(Cap::MCQS));
        assert!(cap.lsdb_supported());
        assert_eq!(McqCap(0x0002_0101).queue_cfg_addr(), 0x400);
    }

    #[test]
    fn versions() {
        assert_eq!(normalize_version(0x0000_0310), ufshci_version(3, 1));
        assert_eq!(normalize_version(0x0001_0100), 0x1100);
        assert_eq!(normalize_version(0x0001_0000), 0x100);
        assert_eq!(
            intr_mask_all(ufshci_version(2, 0)),
            INTERRUPT_MASK_ALL_VER_11
        );
        assert_eq!(
            intr_mask_all(ufshci_version(2, 1)),
            INTERRUPT_MASK_ALL_VER_21
        );
    }
}
