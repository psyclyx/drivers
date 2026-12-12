//! What each chip version *does*, as one table: Linux's `mac_version`
//! ladders (`switch (tp->mac_version)`, `case VER_a ... VER_b`,
//! `rtl_is_8125()`, `rtl_is_8168evl_up()`, ...) spread over
//! `r8169_main.c`, collected into one row per [`MacVersion`] whose columns
//! name a behaviour.
//!
//! Code reads `chip.quiesce`, `chip.jumbo`, `chip.rxcfg`; a sequence that
//! genuinely differs between versions stays code, one function per variant
//! of the column's enum, never a `match` on the version. The per-version
//! register programs ([`Chip::program`], [`Chip::phy_config`]) are columns
//! too: the `hw_configs[]`/`phy_configs[]` arrays of Linux.
//!
//! Rows are written as one per version with struct update from a few
//! templates, so a row reads as "like the 8168g, except ...".

use crate::hw_start::{self as hs, MacOp};
use crate::phy_config::{self as pc, PhyOp};
use crate::quirks::{
    DashType, JUMBO_4K, JUMBO_6K, JUMBO_7K, JUMBO_9K, JUMBO_16K, MacVersion, PhyAccess,
};
use crate::regs::rxcfg::{
    RX_DMA_BURST, RX_EARLY_OFF, RX_FETCH_DFLT_8125, RX_FIFO_THRESH, RX_MULTI_EN, RX_PAUSE_SLOT_ON,
    RX128_INT_EN,
};
use crate::regs::{COALESCE_8125_END, COALESCE_8125B_END};

use MacVersion as V;

/// Which `rtl_hw_start_*()` family the chip belongs to, and with it the
/// interrupt register width, the doorbell and the `CPlusCmd` layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Family {
    /// The PCI RTL8169/8110 (`VER_02`..`VER_06`): `rtl_hw_start_8169()`,
    /// `SYSErr`, 16-bit interrupt registers.
    R8169,
    /// The PCIe RTL8168/8101 parts (`VER_07`..`VER_52`): `rtl_hw_start_8168()`.
    R8168,
    /// RTL8125/8126/8127 (`rtl_is_8125()`): `rtl_hw_start_8125()`, 32-bit
    /// interrupt registers, `TxPoll_8125`, VLAN stripping in `RxConfig`.
    R8125,
}

/// How `rtl8169_cleanup()` quiesces the engines before the reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Quiesce {
    /// `StopReq`, then `fsleep(100)`.
    StopReq,
    /// Wait for `TxPoll.NPQ` to clear (8168dp, `VER_28`/`VER_31`).
    Npq,
    /// `StopReq`, then wait for `TXCFG_EMPTY` (8168e-vl..8411, `VER_34`..`VER_38`).
    StopReqTxcfgEmpty,
    /// `rtl_enable_rxdvgate()` (8168g and later).
    RxDvGate,
}

/// What `rtl_wait_txrx_fifo_empty()` waits for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FifoEmpty {
    /// Nothing (before the 8168g).
    None,
    /// `TXCFG_EMPTY`, then `MCU.RXTX_EMPTY` (8168g..8117).
    TxcfgRxtx,
    /// `MCU.RXTX_EMPTY` (8125A).
    Rxtx,
    /// `StopReq`, `RXTX_EMPTY`, then `IntrMitigate & 0x0103` (8125B and later).
    StopReqRxtx2,
}

/// Which `rtl_hw_initialize()` runs at probe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HwInit {
    /// Nothing (before the 8168g).
    None,
    /// `rtl_hw_init_8168g()`.
    R8168g,
    /// `rtl8168ep_stop_cmac()` then `rtl_hw_init_8168g()` (8168ep, 8117).
    R8168ep,
    /// `rtl_hw_init_8125()`.
    R8125,
}

/// What `rtl_jumbo_config()` toggles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Jumbo {
    /// Nothing.
    None,
    /// `Config4` bit 0 (8168b, `VER_17`).
    Config4Bit0,
    /// `Config3.Jumbo_En0` and `Config4.Jumbo_En1` (8168c/cp/d, `VER_18`..`VER_26`).
    Config3And4,
    /// `Config3.Jumbo_En0` (8168dp, `VER_28`).
    Config3,
    /// `MaxTxPacketSize`, `Config3.Jumbo_En0`, `Config4` bit 0 (`VER_31`..`VER_33`).
    TxSizeConfig3Config4,
}

/// Which events trigger ASPM L1 exit (`rtl_enable_exit_l1()`/`rtl_disable_exit_l1()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExitL1 {
    /// Not configured.
    None,
    /// ERI `0xd4`: set `set` on enable, clear `0x1f00` on disable (`VER_34`..`VER_38`).
    Eri {
        /// Bits set by `rtl_enable_exit_l1()`.
        set: u32,
    },
    /// MAC OCP `0xc0ac` bits `0x1f80` (8168g and later).
    MacOcp,
}

/// `rtl_set_d3_pll_down()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum D3Pll {
    /// Not configurable.
    None,
    /// `PMCH` bits 6 and 7.
    Pmch,
    /// `PMCH.D3_NO_PLL_DOWN` (RTL8127A).
    Pmch8127,
}

/// Where the EEE Tx idle timer lives (`rtl_set_eee_txidle_timer()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EeeTxIdle {
    /// Nowhere.
    None,
    /// MAC OCP `0xe048` (8168h).
    MacOcp,
    /// `EEE_TXIDLE_TIMER_8125`.
    Reg8125,
}

/// Where `CLKREQ` is enabled (`rtl_hw_aspm_clkreq_enable()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClkReq {
    /// `Config2.ClkReqEn`.
    Config2,
    /// `INT_CFG0_8125.CLKREQEN` (RTL8126A, RTL8127A).
    IntCfg0,
}

/// The ASPM policy of `rtl_hw_aspm_clkreq_enable()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Aspm {
    /// Before `VER_32`: the chip has no ASPM switches.
    None,
    /// "On these chip versions ASPM can even harm bus communication of
    /// other PCI devices" (`VER_42`, `VER_43`): only ever disabled.
    Harmful,
    /// Enabled when the OS lets the driver manage ASPM.
    Managed,
}

/// The LTR table `rtl_enable_ltr()` writes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ltr {
    /// None.
    None,
    /// 8168h (`VER_46`, `VER_48`): also `ALDPS_LTR` and `COMBO_LTR_EXTEND`.
    R8168h,
    /// 8168ep (`VER_51`).
    R8168ep,
    /// 8117 (`VER_52`).
    R8117,
    /// 8125 (`VER_61`..`VER_66`).
    R8125,
    /// 8126A (`VER_70`).
    R8126,
    /// 8127A (`VER_80`).
    R8127,
}

/// `rtl_link_chg_patch()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkChg {
    /// Nothing.
    None,
    /// 8168e-vl/8411 (`VER_34`, `VER_38`): three speeds, then reset the packet filter.
    Evl,
    /// 8168f (`VER_35`, `VER_36`): gigabit or not.
    F,
    /// 8402 (`VER_37`): 10 Mb/s or not.
    R8402,
}

/// Where the station address is read from (`rtl_init_mac_address()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MacSource {
    /// `MAC0..5`.
    Mac0,
    /// ERI `0xe0`/`0xe4` first (8168e-vl and later, except `VER_34`).
    Eri,
    /// `MAC0_BKP` first (8125).
    Backup,
}

/// One chip version's behaviour: every place Linux branches on
/// `tp->mac_version`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chip {
    /// The version this row describes.
    pub ver: MacVersion,
    /// The start family.
    pub family: Family,
    /// `rtl_is_8168evl_up()`: `EarlySize`, `TXCFG_AUTO_FIFO`, the new
    /// `PktCntrDisable` meaning.
    pub evl: bool,
    /// `rtl_supports_eee()`.
    pub eee: bool,
    /// `rtl_chip_supports_csum_v2()`.
    pub csum_v2: bool,
    /// The MDIO protocol.
    pub phy_access: PhyAccess,
    /// `rtl_jumbo_max()` on a gigabit part.
    pub jumbo_max: u32,
    /// `rtl_get_dash_type()`, before the revision check.
    pub dash: DashType,
    /// `Some(rev)`: DASH only on `PCI_REVISION_ID == rev` (8127A).
    pub dash_revision: Option<u8>,
    /// `get_max_irq_nvecs()`.
    pub irq_vectors: u32,
    /// `get_min_irq_nvecs()`: the vectors below which Linux falls back to
    /// one (`R8127_MIN_NUM_IRQVEC` on RTL8127A).
    pub min_irq_vectors: u32,
    /// `tp->hw_supp_num_rx_queues` (`rtl_setup_rx_params()`):
    /// `R8169_MAX_RX_QUEUES` on RTL8127A, `R8169_DEFAULT_RX_QUEUES` else.
    pub rx_queues: u32,
    /// `rtl_hw_support_rss()`.
    pub rss: bool,
    /// `rtl_init_rxcfg()`'s `RxConfig`.
    pub rxcfg: u32,
    /// `rtl8169_cleanup()`'s quiesce.
    pub quiesce: Quiesce,
    /// `rtl_wait_txrx_fifo_empty()`.
    pub fifo_empty: FifoEmpty,
    /// `rtl_hw_initialize()`.
    pub hw_init: HwInit,
    /// `rtl_jumbo_config()`.
    pub jumbo: Jumbo,
    /// `pcie_set_readrq()` with jumbo frames on (512 on 8168b..d, else 4096).
    pub jumbo_readrq: u32,
    /// `rtl_enable_exit_l1()`.
    pub exit_l1: ExitL1,
    /// `rtl_set_d3_pll_down()`.
    pub d3_pll: D3Pll,
    /// `rtl_set_eee_txidle_timer()`.
    pub eee_txidle: EeeTxIdle,
    /// `rtl_hw_aspm_clkreq_enable()`.
    pub aspm: Aspm,
    /// Where `CLKREQ` is switched.
    pub clkreq: ClkReq,
    /// The chip can trigger L1.2 (MAC OCP `0xe092`/`0xe094`).
    pub l12: bool,
    /// `rtl_enable_ltr()`.
    pub ltr: Ltr,
    /// `rtl_link_chg_patch()`.
    pub link_chg: LinkChg,
    /// `rtl_init_mac_address()`.
    pub mac_addr: MacSource,
    /// `rtl8169_init_counter_offsets()` can reset the tally counters (`VER_19` and later).
    pub counter_reset: bool,
    /// `rtl8169_set_magic_reg()`'s base value (`VER_05`, `VER_06`).
    pub magic_reg: Option<u32>,
    /// `CPlusCmd.EnAnaPLL` in `rtl_hw_start_8169()` (`VER_02`, `VER_03`).
    pub ana_pll: bool,
    /// The 8125 coalescing block end and whether `INT_CFG1_8125` is cleared
    /// too (`rtl_hw_start_8125()`).
    pub coalesce_8125: Option<(usize, bool)>,
    /// Tx LPI off on link-up (`rtl_mac_link_up()`, `VER_46`).
    pub tx_lpi_off_on_link: bool,
    /// "Pretend we are using VLANs": `RxVlan` always on (`VER_05`).
    pub rx_vlan_forced: bool,
    /// `rtl_prepare_power_down()`'s EPHY `0x19 = 0xff64` (`VER_32`, `VER_33`).
    pub power_down_ephy: bool,
    /// The multicast hash filter is broken; accept all multicast
    /// (`rtl_set_rx_mode()`, `VER_35`).
    pub mc_hash_broken: bool,
    /// `rtl_rar_set()` also writes the address through ERI
    /// (`rtl_rar_exgmac_set()`, `VER_34`).
    pub rar_exgmac: bool,
    /// `rtl8168g_phy_suspend_quirk()`: PHY MCU interrupts off before a
    /// PHY power-down (`VER_40`).
    pub phy_suspend_quirk: bool,
    /// `hw_configs[]`: the `rtl_hw_start_*()` program.
    pub program: &'static [MacOp],
    /// `phy_configs[]`: the `rtlxxxx_hw_phy_config()` program.
    pub phy_config: &'static [PhyOp],
}

const R128: u32 = RX128_INT_EN | RX_DMA_BURST;
const R128_MULTI: u32 = RX128_INT_EN | RX_MULTI_EN | RX_DMA_BURST;
const RFIFO: u32 = RX_FIFO_THRESH | RX_DMA_BURST;

/// The PCI RTL8169 template.
const R8169: Chip = Chip {
    ver: V::V02,
    family: Family::R8169,
    evl: false,
    eee: false,
    csum_v2: false,
    phy_access: PhyAccess::Phyar,
    jumbo_max: JUMBO_7K,
    dash: DashType::None,
    dash_revision: None,
    irq_vectors: 1,
    min_irq_vectors: 1,
    rx_queues: 1,
    rss: false,
    rxcfg: RFIFO,
    quiesce: Quiesce::StopReq,
    fifo_empty: FifoEmpty::None,
    hw_init: HwInit::None,
    jumbo: Jumbo::None,
    jumbo_readrq: 4096,
    exit_l1: ExitL1::None,
    d3_pll: D3Pll::None,
    eee_txidle: EeeTxIdle::None,
    aspm: Aspm::None,
    clkreq: ClkReq::Config2,
    l12: false,
    ltr: Ltr::None,
    link_chg: LinkChg::None,
    mac_addr: MacSource::Mac0,
    counter_reset: false,
    magic_reg: None,
    ana_pll: false,
    coalesce_8125: None,
    tx_lpi_off_on_link: false,
    rx_vlan_forced: false,
    power_down_ephy: false,
    mc_hash_broken: false,
    rar_exgmac: false,
    phy_suspend_quirk: false,
    program: &[],
    phy_config: &[],
};

/// The early PCIe 8101/8168 template (8102e).
const R8102E: Chip = Chip {
    family: Family::R8168,
    csum_v2: true,
    jumbo_max: JUMBO_9K,
    rxcfg: R128,
    ..R8169
};

/// The 8168c/cp template (`VER_18`..`VER_24`).
const R8168C: Chip = Chip {
    jumbo_max: JUMBO_6K,
    rxcfg: R128_MULTI,
    jumbo: Jumbo::Config3And4,
    jumbo_readrq: 512,
    counter_reset: true,
    ..R8102E
};

/// The template from the 8168d on: `PMCH` PLL control, 9K jumbo.
const R8168D: Chip = Chip {
    jumbo_max: JUMBO_9K,
    rxcfg: R128,
    d3_pll: D3Pll::Pmch,
    counter_reset: true,
    ..R8102E
};

/// The 8168e-vl template (`rtl_is_8168evl_up()`).
const R8168EVL: Chip = Chip {
    evl: true,
    eee: true,
    rxcfg: R128_MULTI,
    quiesce: Quiesce::StopReqTxcfgEmpty,
    exit_l1: ExitL1::Eri { set: 0x1f00 },
    aspm: Aspm::Managed,
    mac_addr: MacSource::Eri,
    ..R8168D
};

/// The 8168g template.
const R8168G: Chip = Chip {
    phy_access: PhyAccess::GphyOcp,
    rxcfg: R128_MULTI | RX_EARLY_OFF,
    quiesce: Quiesce::RxDvGate,
    fifo_empty: FifoEmpty::TxcfgRxtx,
    hw_init: HwInit::R8168g,
    exit_l1: ExitL1::MacOcp,
    link_chg: LinkChg::None,
    ..R8168EVL
};

/// The 8125 template.
const R8125: Chip = Chip {
    family: Family::R8125,
    evl: false,
    jumbo_max: JUMBO_16K,
    rxcfg: RX_FETCH_DFLT_8125 | RX_DMA_BURST | RX_PAUSE_SLOT_ON,
    fifo_empty: FifoEmpty::StopReqRxtx2,
    hw_init: HwInit::R8125,
    eee_txidle: EeeTxIdle::Reg8125,
    l12: true,
    ltr: Ltr::R8125,
    mac_addr: MacSource::Backup,
    coalesce_8125: Some((COALESCE_8125_END, false)),
    ..R8168G
};

/// Every supported version's row, in [`MacVersion::ALL`] order.
pub const CHIPS: [Chip; 47] = [
    Chip {
        ver: V::V02,
        ana_pll: true,
        phy_config: pc::RTL8169S,
        ..R8169
    },
    Chip {
        ver: V::V03,
        ana_pll: true,
        phy_config: pc::RTL8169S,
        ..R8169
    },
    Chip {
        ver: V::V04,
        phy_config: pc::RTL8169SB,
        ..R8169
    },
    Chip {
        ver: V::V05,
        magic_reg: Some(0x000f_ff00),
        rx_vlan_forced: true,
        phy_config: pc::RTL8169SCD,
        ..R8169
    },
    Chip {
        ver: V::V06,
        magic_reg: Some(0x00ff_ff00),
        phy_config: pc::RTL8169SCE,
        ..R8169
    },
    Chip {
        ver: V::V07,
        program: hs::HW_START_8102E_1,
        phy_config: pc::RTL8102E,
        ..R8102E
    },
    Chip {
        ver: V::V08,
        program: hs::HW_START_8102E_3,
        phy_config: pc::RTL8102E,
        ..R8102E
    },
    Chip {
        ver: V::V09,
        program: hs::HW_START_8102E_2,
        phy_config: pc::RTL8102E,
        ..R8102E
    },
    Chip {
        ver: V::V10,
        csum_v2: false,
        rxcfg: RFIFO,
        ..R8102E
    },
    Chip {
        ver: V::V14,
        csum_v2: false,
        rxcfg: RFIFO,
        program: hs::HW_START_8401,
        phy_config: pc::RTL8401,
        ..R8102E
    },
    Chip {
        ver: V::V17,
        csum_v2: false,
        jumbo_max: JUMBO_4K,
        rxcfg: RFIFO,
        jumbo: Jumbo::Config4Bit0,
        jumbo_readrq: 512,
        program: hs::HW_START_8168B,
        phy_config: pc::RTL8168BEF,
        ..R8102E
    },
    Chip {
        ver: V::V18,
        counter_reset: false,
        program: hs::HW_START_8168CP_1,
        phy_config: pc::RTL8168CP_1,
        ..R8168C
    },
    Chip {
        ver: V::V19,
        program: hs::HW_START_8168C_1,
        phy_config: pc::RTL8168C_1,
        ..R8168C
    },
    Chip {
        ver: V::V20,
        program: hs::HW_START_8168C_2,
        phy_config: pc::RTL8168C_2,
        ..R8168C
    },
    Chip {
        ver: V::V21,
        program: hs::HW_START_8168C_2,
        phy_config: pc::RTL8168C_3,
        ..R8168C
    },
    Chip {
        ver: V::V22,
        program: hs::HW_START_8168C_4,
        phy_config: pc::RTL8168C_3,
        ..R8168C
    },
    Chip {
        ver: V::V23,
        program: hs::HW_START_8168CP_2,
        phy_config: pc::RTL8168CP_2,
        ..R8168C
    },
    Chip {
        ver: V::V24,
        program: hs::HW_START_8168CP_3,
        phy_config: pc::RTL8168CP_2,
        ..R8168C
    },
    Chip {
        ver: V::V25,
        jumbo: Jumbo::Config3And4,
        jumbo_readrq: 512,
        program: hs::HW_START_8168D,
        phy_config: pc::RTL8168D_1,
        ..R8168D
    },
    Chip {
        ver: V::V26,
        jumbo: Jumbo::Config3And4,
        jumbo_readrq: 512,
        program: hs::HW_START_8168D,
        phy_config: pc::RTL8168D_2,
        ..R8168D
    },
    Chip {
        ver: V::V28,
        phy_access: PhyAccess::Dp2,
        dash: DashType::Dp,
        quiesce: Quiesce::Npq,
        jumbo: Jumbo::Config3,
        d3_pll: D3Pll::None,
        program: hs::HW_START_8168D_4,
        phy_config: pc::RTL8168D_4,
        ..R8168D
    },
    Chip {
        ver: V::V29,
        program: hs::HW_START_8105E_1,
        phy_config: pc::RTL8105E,
        ..R8168D
    },
    Chip {
        ver: V::V30,
        program: hs::HW_START_8105E_2,
        phy_config: pc::RTL8105E,
        ..R8168D
    },
    Chip {
        ver: V::V31,
        phy_access: PhyAccess::Dp2,
        dash: DashType::Dp,
        quiesce: Quiesce::Npq,
        jumbo: Jumbo::TxSizeConfig3Config4,
        d3_pll: D3Pll::None,
        program: hs::HW_START_8168D,
        ..R8168D
    },
    Chip {
        ver: V::V32,
        jumbo: Jumbo::TxSizeConfig3Config4,
        aspm: Aspm::Managed,
        power_down_ephy: true,
        program: hs::HW_START_8168E_1,
        phy_config: pc::RTL8168E_1,
        ..R8168D
    },
    Chip {
        ver: V::V33,
        jumbo: Jumbo::TxSizeConfig3Config4,
        aspm: Aspm::Managed,
        power_down_ephy: true,
        program: hs::HW_START_8168E_1,
        phy_config: pc::RTL8168E_1,
        ..R8168D
    },
    Chip {
        ver: V::V34,
        rar_exgmac: true,
        rxcfg: R128_MULTI,
        link_chg: LinkChg::Evl,
        mac_addr: MacSource::Mac0,
        program: hs::HW_START_8168E_2,
        phy_config: pc::RTL8168E_2,
        ..R8168EVL
    },
    Chip {
        ver: V::V35,
        link_chg: LinkChg::F,
        mc_hash_broken: true,
        program: hs::HW_START_8168F_1,
        phy_config: pc::RTL8168F_1,
        ..R8168EVL
    },
    Chip {
        ver: V::V36,
        link_chg: LinkChg::F,
        program: hs::HW_START_8168F_1,
        phy_config: pc::RTL8168F_2,
        ..R8168EVL
    },
    Chip {
        ver: V::V37,
        eee: false,
        rxcfg: R128,
        exit_l1: ExitL1::Eri { set: 0x0c00 },
        link_chg: LinkChg::R8402,
        program: hs::HW_START_8402,
        phy_config: pc::RTL8402,
        ..R8168EVL
    },
    Chip {
        ver: V::V38,
        exit_l1: ExitL1::Eri { set: 0x0c00 },
        d3_pll: D3Pll::None,
        link_chg: LinkChg::Evl,
        program: hs::HW_START_8411,
        phy_config: pc::RTL8411,
        ..R8168EVL
    },
    Chip {
        ver: V::V39,
        aspm: Aspm::Managed,
        program: hs::HW_START_8106,
        phy_config: pc::RTL8106E,
        ..R8168D
    },
    Chip {
        ver: V::V40,
        phy_suspend_quirk: true,
        program: hs::HW_START_8168G_1,
        phy_config: pc::RTL8168G_1,
        ..R8168G
    },
    Chip {
        ver: V::V42,
        aspm: Aspm::Harmful,
        program: hs::HW_START_8168G_2,
        phy_config: pc::RTL8168G_2,
        ..R8168G
    },
    Chip {
        ver: V::V43,
        aspm: Aspm::Harmful,
        program: hs::HW_START_8168G_2,
        phy_config: pc::RTL8168G_2,
        ..R8168G
    },
    Chip {
        ver: V::V44,
        program: hs::HW_START_8411_2,
        phy_config: pc::RTL8168G_2,
        ..R8168G
    },
    Chip {
        ver: V::V46,
        eee_txidle: EeeTxIdle::MacOcp,
        l12: true,
        ltr: Ltr::R8168h,
        tx_lpi_off_on_link: true,
        program: hs::HW_START_8168H_1,
        phy_config: pc::RTL8168H_2,
        ..R8168G
    },
    Chip {
        ver: V::V48,
        eee_txidle: EeeTxIdle::MacOcp,
        l12: true,
        ltr: Ltr::R8168h,
        program: hs::HW_START_8168H_1,
        phy_config: pc::RTL8168H_2,
        ..R8168G
    },
    Chip {
        ver: V::V51,
        dash: DashType::Ep,
        hw_init: HwInit::R8168ep,
        ltr: Ltr::R8168ep,
        program: hs::HW_START_8168EP_3,
        phy_config: pc::RTL8168EP_2,
        ..R8168G
    },
    Chip {
        ver: V::V52,
        dash: DashType::Ep,
        hw_init: HwInit::R8168ep,
        l12: true,
        ltr: Ltr::R8117,
        program: hs::HW_START_8117,
        phy_config: pc::RTL8117,
        ..R8168G
    },
    Chip {
        ver: V::V61,
        rxcfg: RX_FETCH_DFLT_8125 | RX_DMA_BURST,
        fifo_empty: FifoEmpty::Rxtx,
        program: hs::HW_START_8125A_2,
        phy_config: pc::RTL8125A_2,
        ..R8125
    },
    Chip {
        ver: V::V63,
        coalesce_8125: Some((COALESCE_8125B_END, true)),
        program: hs::HW_START_8125B,
        phy_config: pc::RTL8125B,
        ..R8125
    },
    Chip {
        ver: V::V64,
        program: hs::HW_START_8125D,
        phy_config: pc::RTL8125D,
        ..R8125
    },
    Chip {
        ver: V::V65,
        program: hs::HW_START_8125D,
        phy_config: pc::RTL8125CP,
        ..R8125
    },
    Chip {
        ver: V::V66,
        dash: DashType::Bp25,
        program: hs::HW_START_8125D,
        phy_config: pc::RTL8125BP,
        ..R8125
    },
    Chip {
        ver: V::V70,
        clkreq: ClkReq::IntCfg0,
        ltr: Ltr::R8126,
        coalesce_8125: Some((COALESCE_8125B_END, true)),
        program: hs::HW_START_8126A,
        phy_config: pc::RTL8126A,
        ..R8125
    },
    Chip {
        ver: V::V80,
        dash: DashType::Bp25,
        dash_revision: Some(0x04),
        irq_vectors: 32,
        min_irq_vectors: 30,
        rx_queues: 8,
        rss: true,
        d3_pll: D3Pll::Pmch8127,
        clkreq: ClkReq::IntCfg0,
        ltr: Ltr::R8127,
        coalesce_8125: Some((COALESCE_8125_END, true)),
        program: hs::HW_START_8127A,
        phy_config: pc::RTL8127A_1,
        ..R8125
    },
];

/// `CHIPS` position of each version number (`u8::MAX`: no such version).
const INDEX: [u8; 81] = {
    let mut idx = [u8::MAX; 81];
    let mut i = 0;
    while i < CHIPS.len() {
        idx[CHIPS[i].ver as usize] = i as u8;
        i += 1;
    }
    idx
};

impl Chip {
    /// The row for `ver`.
    #[inline]
    #[must_use]
    pub const fn of(ver: MacVersion) -> &'static Chip {
        &CHIPS[INDEX[ver as usize] as usize]
    }

    /// `rtl_get_dash_type()` for a function of PCI revision `revision`.
    #[inline]
    #[must_use]
    pub const fn dash_type(&self, revision: u8) -> DashType {
        match self.dash_revision {
            Some(r) if r != revision => DashType::None,
            _ => self.dash,
        }
    }

    /// `rtl_jumbo_max()`: 0 on a part without gigabit ("Non-GBit versions
    /// don't support jumbo frames").
    #[inline]
    #[must_use]
    pub const fn jumbo_max(&self, gmii: bool) -> u32 {
        if gmii { self.jumbo_max } else { 0 }
    }

    /// `rtl_is_8125()`.
    #[inline]
    #[must_use]
    pub const fn is_8125(&self) -> bool {
        matches!(self.family, Family::R8125)
    }

    /// `mac_version <= RTL_GIGA_MAC_VER_06`.
    #[inline]
    #[must_use]
    pub const fn is_8169(&self) -> bool {
        matches!(self.family, Family::R8169)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_version_has_its_row() {
        assert_eq!(CHIPS.len(), MacVersion::ALL.len());
        for (row, v) in CHIPS.iter().zip(MacVersion::ALL) {
            assert_eq!(row.ver, *v);
            assert_eq!(Chip::of(*v).ver, *v);
        }
    }

    /// The table against the predicates Linux spells as ranges.
    #[test]
    fn rows_match_linux_ranges() {
        let r = |lo: V, hi: V, v: V| v as u8 >= lo as u8 && v as u8 <= hi as u8;
        for &v in MacVersion::ALL {
            let c = Chip::of(v);
            assert_eq!(c.is_8125(), v as u8 >= 61, "{v:?}");
            assert_eq!(c.is_8169(), v as u8 <= 6, "{v:?}");
            assert_eq!(c.evl, r(V::V34, V::V52, v) && v != V::V39, "evl {v:?}");
            assert_eq!(
                c.eee,
                v as u8 >= 34 && !matches!(v, V::V37 | V::V39),
                "eee {v:?}"
            );
            assert_eq!(
                c.csum_v2,
                !(r(V::V02, V::V06, v) || r(V::V10, V::V17, v)),
                "csum {v:?}"
            );
            assert_eq!(c.counter_reset, v as u8 >= 19, "counters {v:?}");
            assert_eq!(c.jumbo_readrq == 512, r(V::V17, V::V26, v), "readrq {v:?}");
            assert_eq!(c.aspm != Aspm::None, v as u8 >= 32, "aspm {v:?}");
            assert_eq!(c.hw_init != HwInit::None, v as u8 >= 40, "hw_init {v:?}");
            assert_eq!(
                c.l12,
                r(V::V46, V::V48, v) || v == V::V52 || v as u8 >= 61,
                "l12 {v:?}"
            );
            assert_eq!(
                c.d3_pll == D3Pll::None,
                r(V::V02, V::V24, v) || matches!(v, V::V28 | V::V31 | V::V38),
                "d3 {v:?}"
            );
            let q = match v {
                V::V28 | V::V31 => Quiesce::Npq,
                v if r(V::V34, V::V38, v) => Quiesce::StopReqTxcfgEmpty,
                v if v as u8 >= 40 => Quiesce::RxDvGate,
                _ => Quiesce::StopReq,
            };
            assert_eq!(c.quiesce, q, "quiesce {v:?}");
            let rx = match v {
                v if r(V::V02, V::V06, v) || r(V::V10, V::V17, v) => RFIFO,
                v if r(V::V18, V::V24, v) || r(V::V34, V::V36, v) || v == V::V38 => R128_MULTI,
                v if r(V::V40, V::V52, v) => R128_MULTI | RX_EARLY_OFF,
                V::V61 => RX_FETCH_DFLT_8125 | RX_DMA_BURST,
                v if v as u8 >= 63 => RX_FETCH_DFLT_8125 | RX_DMA_BURST | RX_PAUSE_SLOT_ON,
                _ => R128,
            };
            assert_eq!(c.rxcfg, rx, "rxcfg {v:?}");
            let mac = if c.evl && v != V::V34 {
                MacSource::Eri
            } else if c.is_8125() {
                MacSource::Backup
            } else {
                MacSource::Mac0
            };
            assert_eq!(c.mac_addr, mac, "mac {v:?}");
            assert_eq!(
                c.program.is_empty(),
                matches!(v, V::V02 | V::V03 | V::V04 | V::V05 | V::V06 | V::V10),
                "program {v:?}"
            );
            assert_eq!(
                c.phy_config.is_empty(),
                matches!(v, V::V10 | V::V31),
                "phy {v:?}"
            );
        }
        assert_eq!(Chip::of(V::V80).dash_type(4), DashType::Bp25);
        assert_eq!(Chip::of(V::V80).dash_type(1), DashType::None);
        assert_eq!(Chip::of(V::V66).dash_type(0), DashType::Bp25);
        assert_eq!(Chip::of(V::V25).jumbo_max(false), 0);
    }
}
