//! The control path: [`Controller`], [`Config`], [`Timeouts`] and the
//! lifecycle of `r8169_main.c` (`rtl_init_one()`, `rtl8169_up()`,
//! `rtl_hw_start()`, `rtl8169_cleanup()`, `rtl8169_down()`,
//! `rtl_reset_work()`, the phylink `mac_link_up` hook,
//! `rtl8168_driver_start()`/`_stop()`, the tally counters), and the
//! interrupt context's [`IrqHandle`] (`rtl8169_interrupt()`).
//!
//! The controller owns the register handle, the chip identity and its
//! behaviour row ([`Chip`]), the [`Phy`] (and its `ocp_base` paging
//! state), the `CPlusCmd` shadow (`tp->cp_cmd`), the receive filter and the
//! link. It never owns a ring: the methods that program or reset one take
//! the [`TxQueue`]/[`RxQueue`] `&mut`, so they cannot race the data path.
//! It never owns the interrupt either: [`Controller::irq_handle`] hands out
//! a register-only value an interrupt handler keeps.

use core::time::Duration;
use hw::Hal;

use hw::time::{ms, us};
use hw::wait::{self, Bound};
use hw::{BusAddr, Diag, DmaBuffer, Mmio, PciConfig, PciId, PciKey, Sleep, lifecycle, log};

use crate::access::{
    self, dp_ocp_read, dp_oob_notify, ep_ocp_read, ep_ocp_write, eri_read, eri_write,
};
use crate::chip::{Chip, D3Pll, EeeTxIdle, HwInit, Jumbo, LinkChg, MacSource, Quiesce};
use crate::ctx::{Hw, RegsExt};
use crate::error::{Error, Invalid, Unsupported, Wait};
use crate::fw::Firmware;
use crate::hw_start::{self, Ctx};
use crate::irq::{self, Coalesce, Irq, IrqRegs};
use crate::mac::{self, LinkStatus, RxFilter, RxMode};
use crate::pcie;
use crate::phy::Phy;
use crate::phy_config;
use crate::quirks::{self, ChipInfo, ChipLookup, DashType, MacVersion, Quirks};
use crate::regs::{
    self, CFG9346, CHIP_CMD, COUNTER_ADDR_HIGH, COUNTER_ADDR_LOW, CPLUS_CMD, ChipCmd, IntrStatus,
    PHY_STATUS, PMCH, PhyStatus, Pmch, RX_CONFIG, RX_DESC_ADDR_HIGH, RX_DESC_ADDR_LOW, RX_MAX_SIZE,
    TX_CONFIG, TX_CONFIG_V2, TX_DESC_START_ADDR_HIGH, TX_DESC_START_ADDR_LOW, cfg9346, config3,
    config4, cpcmd, eri_mask, oob_cmd, rxcfg, txcfg,
};
use crate::rss::{self, VectorRole};
use crate::rx::{RxLayout, RxOptions, RxQueue};
use crate::tx::TxQueue;
use crate::wire::counters::{COUNTERS_ALIGN, COUNTERS_SIZE, Counters};
use crate::wire::tx::{TxOffload, TxOpts};
use crate::wire::{NUM_RX_DESC, NUM_TX_DESC, RX_BUF_SIZE};

use MacVersion as V;
use eth::{Duplex, Speed};

/// Every bounded wait and every fixed delay in the control path, with
/// Linux's values. Tests shorten them; kernels use [`Timeouts::LINUX`].
///
/// Every bound is Linux's `rtl_loop_wait(tp, cond, usecs, n)` written as
/// `n * usecs`, polled every `usecs` (its per-iteration `fsleep(usecs)`),
/// so the derivation can be checked against the `rtl_loop_wait_*()` call.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `ERIAR.FLAG`: `rtl_loop_wait_{low,high}(tp, &rtl_eriar_cond, 100, 100)`.
    pub eriar: Bound,
    /// `GPHY_OCP.FLAG`: `rtl_loop_wait_{low,high}(tp, &rtl_ocp_gphy_cond, 25, 10)`.
    pub gphy_ocp: Bound,
    /// `PHYAR.FLAG`: `rtl_loop_wait_{low,high}(tp, &rtl_phyar_cond, 25, 20)`.
    pub phyar: Bound,
    /// "According to hardware specs a 20us delay is required after
    /// write/read complete indication, but before sending next command"
    /// (`r8169_mdio_write()`/`r8169_mdio_read()`: `udelay(20)`).
    pub phyar_gap: Duration,
    /// `EPHYAR.FLAG`: `rtl_loop_wait_{low,high}(tp, &rtl_ephyar_cond, 10, 100)`.
    pub ephyar: Bound,
    /// `udelay(10)` after an EPHY write (`rtl_ephy_write()`).
    pub ephyar_gap: Duration,
    /// `OCPAR.FLAG`: `rtl_loop_wait_{low,high}(tp, &rtl_ocpar_cond, 100, 20)`.
    pub ocpar: Bound,
    /// `CSIAR.FLAG`: `rtl_loop_wait_{low,high}(tp, &rtl_csiar_cond, 10, 100)`.
    pub csiar: Bound,
    /// `EFUSEAR.FLAG`: `rtl_loop_wait_high(tp, &rtl_efusear_cond, 100, 300)`.
    pub efusear: Bound,
    /// Counter command bits: `rtl_loop_wait_low(tp, &rtl_counters_cond, 10, 1000)`.
    pub counters: Bound,
    /// `ChipCmd.CmdReset`: `rtl_loop_wait_low(tp, &rtl_chipcmd_cond, 100, 100)`.
    pub chip_reset: Bound,
    /// `TxPoll.NPQ`: `rtl_loop_wait_low(tp, &rtl_npq_cond, 20, 2000)` (8168dp cleanup).
    pub npq: Bound,
    /// `TXCFG_EMPTY` in `rtl8169_cleanup()`: `rtl_loop_wait_high(tp, &rtl_txcfg_empty_cond, 100, 666)`.
    pub txcfg_empty_cleanup: Bound,
    /// `TXCFG_EMPTY` in `rtl_wait_txrx_fifo_empty()`: `rtl_loop_wait_high(.., 100, 42)`.
    pub txcfg_empty: Bound,
    /// `MCU.RXTX_EMPTY`: `rtl_loop_wait_high(tp, &rtl_rxtx_empty_cond, 100, 42)`.
    pub rxtx_empty: Bound,
    /// `IntrMitigate 0x0103`: `rtl_loop_wait_high(tp, &rtl_rxtx_empty_cond_2, 100, 42)`.
    pub rxtx_empty_2: Bound,
    /// `MCU.LINK_LIST_RDY`: `rtl_loop_wait_high(tp, &rtl_link_list_ready_cond, 100, 42)`.
    pub link_list_ready: Bound,
    /// 8168dp DASH: `rtl_loop_wait_{high,low}(tp, &rtl_dp_ocp_read_cond, 10000, 10)`.
    pub dash_dp: Bound,
    /// 8168ep DASH start: `rtl_loop_wait_high(tp, &rtl_ep_ocp_read_cond, 10000, 30)`.
    pub dash_ep_start: Bound,
    /// 8168ep DASH stop: `rtl_loop_wait_low(tp, &rtl_ep_ocp_read_cond, 10000, 10)`.
    pub dash_ep_stop: Bound,
    /// `IBISR0 & 0x20`: `rtl_loop_wait_high(tp, &rtl_ocp_tx_cond, 50000, 2000)`
    /// (`rtl8168ep_stop_cmac()`).
    pub ocp_tx: Bound,
    /// MAC OCP `0xe00e` bit 13: `rtl_loop_wait_low(tp, &rtl_mac_ocp_e00e_cond, 1000, 10)`.
    pub mac_ocp_e00e: Bound,
    /// `R8127_SDS_CMD.EXEC`: `rtl_loop_wait_low(tp, &r8127_sds_cmd_cond, 10, 100)`.
    pub sds_cmd: Bound,
    /// `BMCR.RESET` after a firmware load: `phy_read_poll_timeout(.., 50000, 600000, true)`.
    pub phy_reset: Bound,

    // Fixed delays.
    /// `fsleep(2000)` after setting `RXDV_GATED_EN` (`rtl_enable_rxdvgate()`).
    pub rxdv_gate_settle: Duration,
    /// `msleep(1)` after clearing `CmdTxEnb|CmdRxEnb` in `rtl_hw_init_8168g()`/`8125()`.
    pub hw_init_settle: Duration,
    /// `fsleep(100)` after `StopReq` in the default `rtl8169_cleanup()` branch.
    pub stop_req_settle: Duration,
    /// `fsleep(2000)` after `rtl_enable_rxdvgate()` in `rtl8169_cleanup()` (8168g+).
    pub cleanup_rxdv_settle: Duration,
    /// `mdelay(3)` in `rtl_hw_start_8411_2()`.
    pub rtl8411_2_settle: Duration,
    /// `udelay(1)` between the `0xeb54` toggles of `rtl_hw_start_8125_common()`.
    pub eb54_pulse: Duration,
    /// `msleep(100)` after disabling ALDPS before a RAM code load
    /// (`rtl8105e_hw_phy_config()`, `rtl8106e_hw_phy_config()`).
    pub aldps_disable_100: Duration,
    /// `msleep(20)` after disabling ALDPS (`rtl8402_hw_phy_config()`).
    pub aldps_disable_20: Duration,
    /// `udelay(1)` in `r8127_sfp_sds_phy_reset()`.
    pub sds_reset_low: Duration,
    /// `usleep_range(10, 20)` in `r8127_sfp_sds_phy_reset()`.
    pub sds_reset_high: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        eriar: Bound::new(us(100 * 100), us(100)),
        gphy_ocp: Bound::new(us(25 * 10), us(25)),
        phyar: Bound::new(us(25 * 20), us(25)),
        phyar_gap: us(20),
        ephyar: Bound::new(us(10 * 100), us(10)),
        ephyar_gap: us(10),
        ocpar: Bound::new(us(100 * 20), us(100)),
        csiar: Bound::new(us(10 * 100), us(10)),
        efusear: Bound::new(us(100 * 300), us(100)),
        counters: Bound::new(us(10 * 1000), us(10)),
        chip_reset: Bound::new(us(100 * 100), us(100)),
        npq: Bound::new(us(20 * 2000), us(20)),
        txcfg_empty_cleanup: Bound::new(us(100 * 666), us(100)),
        txcfg_empty: Bound::new(us(100 * 42), us(100)),
        rxtx_empty: Bound::new(us(100 * 42), us(100)),
        rxtx_empty_2: Bound::new(us(100 * 42), us(100)),
        link_list_ready: Bound::new(us(100 * 42), us(100)),
        dash_dp: Bound::new(ms(10 * 10), ms(10)),
        dash_ep_start: Bound::new(ms(10 * 30), ms(10)),
        dash_ep_stop: Bound::new(ms(10 * 10), ms(10)),
        ocp_tx: Bound::new(ms(50 * 2000), ms(50)),
        mac_ocp_e00e: Bound::new(ms(10), ms(1)),
        sds_cmd: Bound::new(us(10 * 100), us(10)),
        phy_reset: Bound::new(ms(600), ms(50)),

        rxdv_gate_settle: us(2000),
        hw_init_settle: ms(1),
        stop_req_settle: us(100),
        cleanup_rxdv_settle: us(2000),
        rtl8411_2_settle: ms(3),
        eb54_pulse: us(1),
        aldps_disable_100: ms(100),
        aldps_disable_20: ms(20),
        sds_reset_low: us(1),
        sds_reset_high: us(10),
    };
}

/// The `netdev_features_t` bits the hardware acts on (`rtl8169_set_features()`,
/// `rtl_set_rx_config_features()`), as the caller's stack wants them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Features {
    /// `NETIF_F_RXCSUM`: `CPlusCmd.RxChkSum`.
    pub rx_csum: bool,
    /// `NETIF_F_HW_VLAN_CTAG_RX`: `CPlusCmd.RxVlan` (8169..8168) or
    /// `RX_VLAN_8125` in `RxConfig`.
    pub rx_vlan: bool,
    /// `NETIF_F_RXALL`: accept errored frames (`RX_CONFIG_ACCEPT_ERR_MASK`).
    pub rx_all: bool,
    /// `NETIF_F_RXFCS`: keep the FCS in delivered frames.
    pub rx_fcs: bool,
    /// `NETIF_F_RXHASH`: report the RSS hash (only frames received in the
    /// RSS layout carry one).
    pub rx_hash: bool,
}

impl Features {
    /// What `rtl_init_one()` turns on: receive checksum, VLAN stripping and
    /// (where RSS is supported) the receive hash.
    pub const LINUX: Self = Self {
        rx_csum: true,
        rx_vlan: true,
        rx_all: false,
        rx_fcs: false,
        rx_hash: true,
    };
}

/// Everything the caller decides before attaching, filled with Linux's
/// defaults by [`Config::for_pci`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The function's identity: vendor/device, subsystem (two
    /// `rtl8169_pci_tbl` rows key on it, and the Gigabyte RTL8110SCd PHY
    /// fixup of `rtl8169_init_phy()`), `PCI_REVISION_ID` (RTL8127A rev 4
    /// carries DASH).
    pub key: PciKey,
    /// The `rtl8169_pci_tbl` row's `driver_data`.
    pub quirks: Quirks,
    /// `PCI_FUNC(devfn)`, used by the CSI window.
    pub func: u8,
    /// The interface MTU (`ETH_DATA_LEN` unless the caller raises it, up
    /// to [`Chip::jumbo_max`]).
    pub mtu: u32,
    /// Interrupt vectors the caller allocated (`tp->irq_nvecs`): one, or
    /// on RTL8127A `30..=32` MSI-X vectors (`rtl_alloc_irq()`), which maps
    /// them (vector `i` is Rx ring `i`, [`rss::TX_VECTOR`] the Tx ring,
    /// [`rss::LINK_VECTOR`] link changes) and enables RSS.
    pub irq_nvecs: u32,
    /// The Rx queues the caller wants with RSS
    /// (`netif_get_num_default_rss_queues()`, its share of the CPUs). The
    /// controller uses `rounddown_pow_of_two(min(rss_queues, 8))` rings when
    /// the chip has RSS and `irq_nvecs` reached its minimum, one otherwise
    /// ([`Controller::rx_rings`], `rtl8169_set_rx_ring_num()`).
    pub rss_queues: u32,
    /// The RSS hash key (Linux: `netdev_rss_key_fill()`, random per boot;
    /// [`rss::DEFAULT_KEY`] by default here).
    pub rss_key: [u8; rss::KEY_SIZE],
    /// Extended configuration space reaches offset `0x70f` through the
    /// caller's [`PciConfig`] (`pdev->cfg_size > 0x70f`); otherwise the
    /// chip's CSI window is used.
    pub ext_cfg_space: bool,
    /// The OS lets the driver manage ASPM (`tp->aspm_manageable`: Linux
    /// disables L1 at probe unless the vendor flagged ASPM safe, and is
    /// manageable when that succeeded).
    pub aspm_manageable: bool,
    /// Offloads the stack wants.
    pub features: Features,
    /// Bounds and fixed delays.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults for a function `rtl8169_pci_tbl` binds, `None` for
    /// one it does not. Read the key with `PciKey::read_from(&pci_config)`.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        let quirks = quirks::quirks_for(key)?;
        Some(Self {
            key,
            quirks,
            func: 0,
            mtu: quirks::ETH_DATA_LEN,
            irq_nvecs: 1,
            rss_queues: 1,
            rss_key: rss::DEFAULT_KEY,
            ext_cfg_space: true,
            aspm_manageable: true,
            features: Features::LINUX,
            timeouts: Timeouts::LINUX,
        })
    }

    /// `tp->supports_gmii`: not an `RTL_CFG_NO_GBIT` row.
    #[must_use]
    pub const fn gmii(&self) -> bool {
        !self.quirks.contains(Quirks::NO_GBIT)
    }

    /// `dev->mtu > ETH_DATA_LEN`.
    #[must_use]
    pub const fn jumbo(&self) -> bool {
        self.mtu > quirks::ETH_DATA_LEN
    }
}

/// Where the controller is in its lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached; nothing written.
    New,
    /// [`Controller::reset`] ran: the chip is quiesced and reset.
    Reset,
    /// [`Controller::up`]/[`Controller::hw_start`] ran: Tx/Rx enabled.
    Up,
    /// [`Controller::down`] ran.
    Down,
    /// A sequence failed part-way; reset before use.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Reset => Reset,
        Up => Running,
        Down => Stopped,
        Failed => Failed,
    }
}

/// What [`Controller::check_link`] saw change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkEvent {
    /// Nothing changed.
    NoChange,
    /// The link came up (`rtl_mac_link_up()` ran).
    Up {
        /// Speed, if the MAC reports one (2.5 Gb/s and above it does not).
        speed: Option<Speed>,
        /// Full duplex.
        full_duplex: bool,
    },
    /// The link went down.
    Down,
}

/// The interrupt context's handle (`rtl8169_interrupt()`): a register
/// handle plus the masks fixed at attach. [`take_irq`](Self::take_irq)
/// needs no `hal` (so it cannot log or wait) and no driver state, so an
/// interrupt handler can own it while a long control operation holds the
/// [`Controller`].
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    kind: IrqRegs,
    mask: IntrStatus,
    is_8169: bool,
    rx_rings: u32,
}

impl<M: Mmio> IrqHandle<M> {
    /// `rtl8169_interrupt_msix()` / `rtl8169_interrupt_other()` for mapped
    /// MSI-X vector `vector` (more than one vector allocated): mask the
    /// vector (not the link vector, which Linux leaves enabled) and
    /// acknowledge it, and say what it serves: poll that Rx ring or the
    /// Tx ring and then [`enable_vector`](Self::enable_vector), or check
    /// the link from the control context. Reads nothing (Linux's handlers
    /// do not), so it cannot see a vanished device; `None` for a vector
    /// Linux requests no handler on (nothing written).
    #[inline]
    pub fn take_vector(&self, vector: u32) -> Option<VectorRole> {
        let role = rss::vector_role(vector, self.rx_rings)?;
        if role != VectorRole::Link {
            irq::disable_vector(&self.regs, vector);
        }
        irq::clear_vector(&self.regs, vector);
        Some(role)
    }

    /// `rtl8169_enable_hw_interrupt_msix()`: unmask `vector` when its poll
    /// is done (`napi_complete_done()`).
    #[inline]
    pub fn enable_vector(&self, vector: u32) {
        irq::enable_vector(&self.regs, vector);
    }

    /// `rtl8169_interrupt()`: read the status; report an all-ones read as
    /// [`Irq::gone`]; report `ours = false` for a shared-line interrupt
    /// that is not ours (nothing acknowledged); otherwise mask interrupts
    /// (Linux's `rtl_irq_disable()` before `napi_schedule()`; re-enable
    /// with [`enable`](Self::enable) when the poll is done) and acknowledge
    /// what was read. On [`Irq::pci_error`] (8169 `SYSErr`) interrupts stay
    /// unmasked and the caller clears `PCI_STATUS`
    /// ([`pcie::status_get_and_clear_errors`]) and runs
    /// [`Controller::recover`].
    #[inline]
    pub fn take_irq(&self) -> Irq {
        let status = irq::get_events(&self.regs, self.kind);
        if status.0 & 0xffff == 0xffff {
            return Irq {
                gone: true,
                ..Irq::default()
            };
        }
        let ev = irq::decode_events(status, self.mask, self.is_8169);
        if !ev.ours {
            return ev;
        }
        if !ev.pci_error {
            irq::irq_disable(&self.regs, self.kind);
        }
        irq::ack_events(&self.regs, self.kind, status);
        ev
    }

    /// The `IntrStatus` value without acknowledging anything.
    #[inline]
    pub fn irq_status(&self) -> IntrStatus {
        irq::get_events(&self.regs, self.kind)
    }

    /// `rtl_irq_enable()`.
    #[inline]
    pub fn enable(&self) {
        irq::irq_enable(&self.regs, self.kind, self.mask);
    }

    /// `rtl_irq_disable()`.
    #[inline]
    pub fn disable(&self) {
        irq::irq_disable(&self.regs, self.kind);
    }
}

/// The driver half of one RTL8169/8168/8101/8125 function.
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    id: ChipInfo,
    chip: &'static Chip,
    xid: u32,
    extended_xid: bool,
    phy: Phy,
    /// `tp->cp_cmd`.
    cp_cmd: u16,
    irq_regs: IrqRegs,
    irq_mask: IntrStatus,
    /// `tp->num_rx_rings`.
    rx_rings: u32,
    dash: DashType,
    dash_enabled: bool,
    filter: RxFilter,
    link: LinkStatus,
    state: State,
}

impl<M: Mmio> Controller<M> {
    /// Attach (`rtl_init_one()` up to the chip identification): read
    /// `TxConfig` (and `TX_CONFIG_V2` for an extended id) and `CPlusCmd`;
    /// write nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self, Error> {
        let txconfig = regs.read(TX_CONFIG);
        if txconfig == u32::MAX {
            // "PCI read failed"
            return Err(Error::Gone);
        }
        let mut xid = txcfg::xid(txconfig);
        let mut extended_xid = false;
        let id = match quirks::chip_version(xid, cfg.gmii()) {
            ChipLookup::Chip(c) => Some(c),
            ChipLookup::Extended => {
                extended_xid = true;
                xid = regs.read(TX_CONFIG_V2);
                quirks::extended_chip_version(xid)
            }
            ChipLookup::Unknown => None,
        };
        let Some(id) = id else {
            return Err(Unsupported::Chip {
                xid,
                extended: extended_xid,
            }
            .into());
        };
        let chip = Chip::of(id.mac_version);
        if cfg.mtu > chip.jumbo_max(cfg.gmii()).max(quirks::ETH_DATA_LEN) || cfg.mtu < 68 {
            return Err(Invalid::Mtu(cfg.mtu).into());
        }
        if cfg.irq_nvecs == 0
            || cfg.irq_nvecs > chip.irq_vectors
            || (cfg.irq_nvecs > 1 && cfg.irq_nvecs < chip.min_irq_vectors)
        {
            return Err(Invalid::IrqVectors(cfg.irq_nvecs).into());
        }
        if cfg.rss_queues == 0 {
            return Err(Invalid::RssQueues(0).into());
        }
        // linux: rtl8169_set_rx_ring_num()
        let rx_rings = rss::rx_rings(chip, cfg.irq_nvecs, cfg.rss_queues);
        let mut cp_cmd = regs.read(CPLUS_CMD) & cpcmd::CPCMD_MASK;
        cp_cmd = features_cp_cmd(cp_cmd, chip, cfg.features);
        let irq_regs = IrqRegs::for_chip(chip, cfg.irq_nvecs);
        Ok(Self {
            regs,
            cfg,
            id,
            chip,
            xid,
            extended_xid,
            phy: Phy::new(chip.ver),
            cp_cmd,
            irq_regs,
            irq_mask: irq::irq_mask(chip, cfg.irq_nvecs, rx_rings),
            rx_rings,
            dash: chip.dash_type(cfg.key.revision),
            dash_enabled: false,
            filter: mac::rx_filter(RxMode::default(), chip),
            link: LinkStatus::default(),
            state: State::New,
        })
    }

    // ------------------------------------------------------------------
    // Accessors
    // ------------------------------------------------------------------

    /// The configuration in effect.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The `rtl8169_pci_tbl` flags.
    pub const fn quirks(&self) -> Quirks {
        self.cfg.quirks
    }
    /// Wait bounds.
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// The `rtl_chip_infos` row the chip matched (name, firmware).
    pub const fn chip_info(&self) -> &ChipInfo {
        &self.id
    }
    /// The chip version's behaviour row.
    pub const fn chip(&self) -> &'static Chip {
        self.chip
    }
    /// The chip version.
    pub const fn mac_version(&self) -> MacVersion {
        self.chip.ver
    }
    /// The chip id (`TxConfig` bits 31:20, or `TX_CONFIG_V2`) and whether
    /// it is the extended one.
    pub const fn xid(&self) -> (u32, bool) {
        (self.xid, self.extended_xid)
    }
    /// The DASH firmware type and whether DASH is enabled (known after
    /// [`reset`](Self::reset)).
    pub const fn dash(&self) -> (DashType, bool) {
        (self.dash, self.dash_enabled)
    }
    /// The PHY access component.
    pub const fn phy(&self) -> &Phy {
        &self.phy
    }
    /// `tp->cp_cmd`.
    pub const fn cp_cmd(&self) -> u16 {
        self.cp_cmd
    }
    /// The interrupt causes the driver unmasks (`tp->irq_mask`).
    pub const fn irq_mask(&self) -> IntrStatus {
        self.irq_mask
    }
    /// `tp->num_rx_rings`: the Rx rings `up`/`recover`/`hw_start` take, in
    /// ring order (more than one only with RSS on RTL8127A).
    pub const fn rx_rings(&self) -> u32 {
        self.rx_rings
    }
    /// Which interrupt registers the chip has.
    pub const fn irq_regs(&self) -> IrqRegs {
        self.irq_regs
    }
    /// The receive filter last programmed.
    pub const fn rx_filter(&self) -> RxFilter {
        self.filter
    }
    /// The link as last seen by [`check_link`](Self::check_link).
    pub const fn link(&self) -> LinkStatus {
        self.link
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// The register handle.
    pub fn mmio(&self) -> &M {
        &self.regs
    }
    /// A second handle on the registers, for a [`TxQueue`].
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }
    /// The interrupt context's handle.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            kind: self.irq_regs,
            mask: self.irq_mask,
            is_8169: self.chip.is_8169(),
            rx_rings: self.rx_rings,
        }
    }
    /// The [`RxOptions`] every receive ring must use for the configured
    /// features: the RSS layout with two or more rings
    /// (`rtl8169_set_rx_ring_num()`: `init_rx_desc_type`).
    pub const fn rx_options(&self) -> RxOptions {
        RxOptions {
            layout: if self.rx_rings > 1 {
                RxLayout::Rss
            } else {
                RxLayout::Default
            },
            rx_all: self.cfg.features.rx_all,
            rx_fcs: self.cfg.features.rx_fcs,
            rx_hash: self.cfg.features.rx_hash,
        }
    }
    /// [`TxOpts::new`] in the encoding this chip wants (csum v1 or v2).
    pub fn tx_opts(&self, offload: TxOffload, vlan: Option<u16>) -> Result<TxOpts, Invalid> {
        TxOpts::new(offload, vlan, self.chip.csum_v2)
    }
    /// Bytes of descriptor memory a Tx ring of `count` needs.
    pub const fn ring_bytes(count: u32) -> usize {
        count as usize * crate::wire::DESC_SIZE
    }
    /// Bytes of memory an Rx ring of `count` needs (descriptors and the
    /// address shadow, [`RxQueue::bytes`]).
    pub const fn rx_ring_bytes(count: u32) -> usize {
        RxQueue::<hw::dma::HostDma<[u8; 0]>>::bytes(count)
    }

    /// The rings handed in must be exactly [`rx_rings`](Self::rx_rings).
    fn check_rings(&self, have: usize) -> Result<(), Error> {
        if have != self.rx_rings as usize {
            return Err(Invalid::RxRings {
                have: have as u32,
                need: self.rx_rings,
            }
            .into());
        }
        Ok(())
    }
    /// Linux's ring sizes (`NUM_TX_DESC`, `NUM_RX_DESC`).
    pub const LINUX_RING: (u32, u32) = (NUM_TX_DESC, NUM_RX_DESC);

    #[inline]
    fn hw<'a, H: Sleep + Diag + ?Sized>(&'a self, hal: &'a H) -> Hw<'a, H, M> {
        Hw::new(hal, &self.regs, &self.cfg.timeouts)
    }

    /// A failed step leaves the controller [`State::Failed`] (one place,
    /// not one per exit).
    fn fail<H: Diag + ?Sized, R>(&mut self, hal: &H, r: Result<R, Error>) -> Result<R, Error> {
        if r.is_err() {
            lifecycle::enter(hal, &mut self.state, State::Failed);
        }
        r
    }

    // ------------------------------------------------------------------
    // reset / handoff
    // ------------------------------------------------------------------

    /// The hardware half of `rtl_init_one()`: detect DASH
    /// (`rtl_dash_is_enabled()`), `rtl_init_rxcfg()`,
    /// `rtl8169_irq_mask_and_ack()`, `rtl_hw_initialize()`, `rtl_hw_reset()`,
    /// `rtl8169_set_features()`, `rtl_set_d3_pll_down()`, then tell DASH
    /// firmware the driver is here (`rtl8168_driver_start()`).
    pub async fn reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        let r = self.reset_inner(hal).await;
        if r.is_ok() {
            lifecycle::enter(hal, &mut self.state, State::Reset);
        }
        self.fail(hal, r)
    }

    async fn reset_inner<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        let chip = self.chip;
        let ver = chip.ver;
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        if hw.is_gone() {
            return Err(Error::Gone);
        }
        // linux: rtl_dash_is_enabled()
        self.dash_enabled = match self.dash {
            DashType::Dp => {
                dp_ocp_read(&hw, access::dp_ocp_status_reg(ver)).await? & (1 << 15) != 0
            }
            DashType::Ep | DashType::Bp25 => ep_ocp_read(&hw, ver, 0x128).await? & 1 != 0,
            DashType::None => false,
        };
        // linux: rtl_init_rxcfg()
        hw.write(RX_CONFIG, chip.rxcfg);
        // linux: rtl8169_irq_mask_and_ack()
        irq::irq_disable(&self.regs, self.irq_regs);
        irq::ack_events(&self.regs, self.irq_regs, IntrStatus(u32::MAX));
        hw.pci_commit();
        // linux: rtl_hw_initialize()
        hw_initialize(&hw, chip).await?;
        // linux: rtl_hw_reset()
        hw_reset(&hw).await?;
        // linux: rtl8169_set_features()
        self.write_features(&hw);
        // linux: rtl_set_d3_pll_down(tp, !tp->dash_enabled)
        set_d3_pll_down(&hw, chip, !self.dash_enabled);
        log!(
            hal,
            Info,
            "{}, {}XID {:x}, DASH {}",
            self.id.name,
            if self.extended_xid { "ext" } else { "" },
            self.xid,
            match (self.dash, self.dash_enabled) {
                (DashType::None, _) => "none",
                (_, true) => "enabled",
                (_, false) => "disabled",
            }
        );
        if self.dash != DashType::None {
            self.driver_start(hal).await?;
        }
        Ok(())
    }

    /// `rtl8168_driver_start()`: tell the DASH management firmware the
    /// driver now drives the NIC (and wait for it to agree when DASH is
    /// enabled). Nothing on chips without DASH.
    pub async fn driver_start<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        self.dash_notify(hal, oob_cmd::DRIVER_START).await
    }

    /// `rtl8168_driver_stop()`: hand the NIC back to the DASH firmware.
    pub async fn driver_stop<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        self.dash_notify(hal, oob_cmd::DRIVER_STOP).await
    }

    async fn dash_notify<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        cmd: u32,
    ) -> Result<(), Error> {
        let ver = self.chip.ver;
        let hw = self.hw(hal);
        let start = cmd == oob_cmd::DRIVER_START;
        match self.dash {
            DashType::None => Ok(()),
            DashType::Dp => {
                // linux: rtl8168dp_driver_start()/_stop()
                dp_oob_notify(&hw, ver, cmd).await?;
                if self.dash_enabled {
                    let reg = access::dp_ocp_status_reg(ver);
                    until_async(&hw, Wait::DashDpOcp, hw.t.dash_dp, || async {
                        Ok((dp_ocp_read(&hw, reg).await? & 0x800 != 0) == start)
                    })
                    .await?;
                }
                Ok(())
            }
            DashType::Ep => {
                // linux: rtl8168ep_driver_start()/_stop()
                if !start {
                    hw_start::stop_cmac(&hw).await?;
                }
                ep_ocp_write(&hw, ver, 0x01, 0x180, cmd).await?;
                let v = ep_ocp_read(&hw, ver, 0x30).await?;
                ep_ocp_write(&hw, ver, 0x01, 0x30, v | 0x01).await?;
                if self.dash_enabled {
                    let bound = if start {
                        hw.t.dash_ep_start
                    } else {
                        hw.t.dash_ep_stop
                    };
                    until_async(&hw, Wait::DashEpOcp, bound, || async {
                        Ok((ep_ocp_read(&hw, ver, 0x124).await? & 1 != 0) == start)
                    })
                    .await?;
                }
                Ok(())
            }
            DashType::Bp25 => {
                // linux: rtl8125bp_driver_start()/_stop()
                ep_ocp_write(&hw, ver, 0x01, 0x14, cmd).await?;
                ep_ocp_write(&hw, ver, 0x01, 0x18, 0x00).await?;
                ep_ocp_write(&hw, ver, 0x01, 0x10, 0x01).await
            }
        }
    }

    // ------------------------------------------------------------------
    // MAC address
    // ------------------------------------------------------------------

    /// `rtl_init_mac_address()` without the platform lookup: the address
    /// the chip holds (ERI `0xe0`/`0xe4` on 8168evl and later except
    /// `VER_34`, `MAC0_BKP` on 8125, else `MAC0..5`), `None` when none of
    /// them is a valid unicast address (Linux then picks a random one; so
    /// does the caller, and passes it to [`set_mac_addr`](Self::set_mac_addr)).
    pub async fn read_mac_addr<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
    ) -> Result<Option<[u8; 6]>, Error> {
        let ver = self.chip.ver;
        let hw = self.hw(hal);
        // linux: rtl_read_mac_address()
        let first = match self.chip.mac_addr {
            MacSource::Eri => {
                let lo = eri_read(&hw, ver, 0xe0).await?;
                let hi = eri_read(&hw, ver, 0xe4).await?;
                Some(mac::mac_from_words(lo, hi))
            }
            MacSource::Backup => Some(read_mac_from_reg(&self.regs, regs::MAC0_BKP)),
            MacSource::Mac0 => None,
        };
        let a = match first.filter(mac::is_valid_ether_addr) {
            Some(a) => a,
            // linux: rtl_read_mac_from_reg(tp, mac_addr, MAC0)
            None => read_mac_from_reg(&self.regs, regs::MAC0.offset),
        };
        // The address is read a byte (or an ERI word) at a time: a device
        // that leaves the bus part-way returns a mix of real and all-ones
        // bytes, which can still be a valid unicast address. Linux reads it
        // once in `rtl_init_one()` and trusts it; confirm the device is
        // still there after the last read (`rtl_task()`'s `TxConfig == ~0`
        // test), so a surprise removal is `Gone`, never a wrong address.
        if self.regs.is_gone() {
            return Err(Error::Gone);
        }
        Ok(mac::is_valid_ether_addr(&a).then_some(a))
    }

    /// `rtl_rar_set()`: program the station address (`MAC4` then `MAC0`
    /// with the configuration registers unlocked, and the ERI copy on
    /// `VER_34`).
    pub async fn set_mac_addr<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        addr: [u8; 6],
    ) -> Result<(), Error> {
        let ver = self.chip.ver;
        let hw = self.hw(hal);
        let (lo, hi) = mac::rar_words(&addr);
        hw.write(CFG9346, cfg9346::UNLOCK);
        hw.write(regs::MAC4, hi);
        hw.pci_commit();
        hw.write(regs::MAC0, lo);
        hw.pci_commit();
        let r = async {
            // linux: rtl_rar_exgmac_set()
            if self.chip.rar_exgmac {
                for (reg, v) in mac::rar_exgmac_words(&addr) {
                    eri_write(&hw, ver, reg, eri_mask::M1111, v).await?;
                }
            }
            Ok(())
        }
        .await;
        hw.write(CFG9346, cfg9346::LOCK);
        r
    }

    // ------------------------------------------------------------------
    // PHY
    // ------------------------------------------------------------------

    /// `rtl8169_init_phy()`: `phy_resume()`, `r8169_hw_phy_config()` (with
    /// the firmware blob when the version wants one; without it the
    /// firmware step is skipped as Linux skips it when
    /// `request_firmware()` failed), the RTL8169 PCI and `0x82` fixups, the
    /// Gigabyte RTL8110SCd fixup and `genphy_soft_reset()`.
    pub async fn init_phy<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized>(
        &mut self,
        hal: &H,
        pci: &C,
        fw: Option<&Firmware<'_>>,
    ) -> Result<(), Error> {
        let chip = self.chip;
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        let phy = &mut self.phy;
        phy.power_up(&hw).await?;
        phy_config::run(&hw, phy, fw, chip.phy_config).await?;
        if chip.is_8169() {
            pcie::rtl8169_init_phy_fixups(pci);
            // set undocumented MAC Reg C+CR Offset 0x82h
            hw.write(regs::REG_82, 0x01);
        }
        // linux: the Gigabyte RTL8110SCd board fixup (one board, one version)
        if chip.ver == V::V05
            && self.cfg.key.subsystem == PciId::new(quirks::vendor::GIGABYTE, 0xe000)
        {
            phy.write_paged(&hw, 0x0001, 0x10, 0xf01b).await?;
        }
        phy.soft_reset(&hw).await
    }

    /// `rtl_readphy()`.
    pub async fn read_phy<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        reg: u8,
    ) -> Result<u16, Error> {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        self.phy.read(&hw, reg).await
    }

    /// `rtl_writephy()`.
    pub async fn write_phy<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        reg: u8,
        value: u16,
    ) -> Result<(), Error> {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        self.phy.write(&hw, reg, value).await
    }

    // ------------------------------------------------------------------
    // configure / start / stop / recover
    // ------------------------------------------------------------------

    /// `rtl8169_up()` + `rtl_open()`'s hardware steps: DASH
    /// `driver_start`, bus mastering on, [`init_phy`](Self::init_phy), then
    /// [`recover`](Self::recover) (cleanup, re-mark every Rx descriptor,
    /// [`hw_start`](Self::hw_start)). The caller has posted a buffer to
    /// every slot of every Rx ring; `rx` holds [`rx_rings`](Self::rx_rings)
    /// rings in ring order.
    pub async fn up<H, C, D, TM>(
        &mut self,
        hal: &H,
        pci: &C,
        fw: Option<&Firmware<'_>>,
        tx: &mut TxQueue<D, TM>,
        rx: &mut [RxQueue<D>],
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        C: PciConfig + ?Sized,
        D: DmaBuffer,
        TM: Mmio,
    {
        self.check_rings(rx.len())?;
        if self.dash != DashType::None {
            let r = self.driver_start(hal).await;
            self.fail(hal, r)?;
        }
        // linux: pci_set_master()
        pcie::set_master(pci, true);
        let r = self.init_phy(hal, pci, fw).await;
        self.fail(hal, r)?;
        self.recover(hal, pci, fw, tx, rx).await
    }

    /// `rtl_reset_work()`: [`cleanup`](Self::cleanup), re-mark every Rx
    /// descriptor to the device (`rtl8169_rx_desc_reset()`), then
    /// [`hw_start`](Self::hw_start). Also Linux's recovery after a Tx
    /// timeout or `SYSErr` (`rtl_task()`).
    pub async fn recover<H, C, D, TM>(
        &mut self,
        hal: &H,
        pci: &C,
        fw: Option<&Firmware<'_>>,
        tx: &mut TxQueue<D, TM>,
        rx: &mut [RxQueue<D>],
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        C: PciConfig + ?Sized,
        D: DmaBuffer,
        TM: Mmio,
    {
        self.check_rings(rx.len())?;
        let r = self.cleanup(hal, tx).await;
        self.fail(hal, r)?;
        for ring in rx.iter_mut() {
            ring.reset_descriptors(hal);
        }
        self.hw_start(hal, pci, fw, tx, rx).await
    }

    /// `rtl8169_cleanup()`: mask and acknowledge interrupts, close the
    /// receive filter, quiesce the engines the version's way
    /// ([`Chip::quiesce`]), `rtl_hw_reset()`, and reset the Tx ring indices
    /// (`rtl8169_tx_clear()`, `rtl8169_init_ring_indexes()`).
    ///
    /// As in Linux a quiesce wait that times out is reported (an
    /// `Event::Ignored` under [`Wait::Quiesce`]) and the reset goes ahead;
    /// only the reset's own wait, or a vanished device, is an error.
    pub async fn cleanup<H, D, TM>(&mut self, hal: &H, tx: &mut TxQueue<D, TM>) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        TM: Mmio,
    {
        let chip = self.chip;
        let hw = self.hw(hal);
        // Descriptors the data path cleared since the last doorbell
        // (`rtl8169_unmap_tx_skb()`'s memset, an Rx re-post) must not be
        // overtaken by the register writes below; in Linux the `writel()`s
        // of `rtl8169_irq_mask_and_ack()` order them.
        hal.fence(hw::Fence::DmaWrite);
        // linux: rtl8169_irq_mask_and_ack()
        irq::irq_disable(&self.regs, self.irq_regs);
        irq::ack_events(&self.regs, self.irq_regs, IntrStatus(u32::MAX));
        hw.pci_commit();
        // linux: rtl_rx_close()
        hw.modify(RX_CONFIG, |v| v & !rxcfg::ACCEPT_MASK);
        let quiesce = quiesce(&hw, chip).await;
        if quiesce == Err(Error::Gone) {
            return Err(Error::Gone);
        }
        // linux: netdev_err() in rtl_loop_wait(), then the reset anyway
        hw::ignore(hal, Wait::Quiesce, quiesce);
        hw_reset(&hw).await?;
        tx.reset();
        Ok(())
    }

    /// `rtl_hw_start()`: program the chip for operation. Unlock the
    /// configuration registers; ASPM/CLKREQ off for the EPHY accesses;
    /// `CPlusCmd`; the EEE Tx idle timer; the family start
    /// (`rtl_hw_start_8169()`/`_8168()`/`_8125()`, running the version's
    /// [`Chip::program`]); exit-L1 events; ASPM/CLKREQ back on;
    /// `RxMaxSize`; the ring addresses (every Rx ring: `RxDescAddr`, then
    /// `RDSAR_Q1..`); on 8125-family chips the RSS configuration
    /// (`rtl_set_rss_config()`: `RSS_CTRL_8125`, the table, the key) with
    /// two or more rings, `RSS_CTRL_8125 = 0` otherwise; lock; the jumbo
    /// configuration; `ChipCmd = TE | RE`; `RxConfig`; `TxConfig`; the
    /// feature bits; the receive filter; interrupts on. `rx` holds
    /// [`rx_rings`](Self::rx_rings) rings in ring order
    /// ([`Invalid::RxRings`] before anything is written otherwise).
    pub async fn hw_start<H, C, D, TM>(
        &mut self,
        hal: &H,
        pci: &C,
        fw: Option<&Firmware<'_>>,
        tx: &TxQueue<D, TM>,
        rx: &[RxQueue<D>],
    ) -> Result<(), Error>
    where
        H: Sleep + Diag + ?Sized,
        C: PciConfig + ?Sized,
        D: DmaBuffer,
        TM: Mmio,
    {
        self.check_rings(rx.len())?;
        let r = self.hw_start_inner(hal, pci, fw, tx.bus_addr(), rx).await;
        if r.is_ok() {
            lifecycle::enter(hal, &mut self.state, State::Up);
        }
        self.fail(hal, r)
    }

    async fn hw_start_inner<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized, D: DmaBuffer>(
        &mut self,
        hal: &H,
        pci: &C,
        fw: Option<&Firmware<'_>>,
        tx_addr: BusAddr,
        rx: &[RxQueue<D>],
    ) -> Result<(), Error> {
        let chip = self.chip;
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        if hw.is_gone() {
            return Err(Error::Gone);
        }
        let aspm = self.cfg.aspm_manageable;
        hw.write(CFG9346, cfg9346::UNLOCK);
        // disable aspm and clock request before ephy access
        hw_start::hw_aspm_clkreq_enable(&hw, chip, aspm, false)?;
        hw.write(CPLUS_CMD, self.cp_cmd);
        set_eee_txidle_timer(&hw, chip, self.cfg.mtu)?;
        let ctx = Ctx {
            ver: chip.ver,
            pci,
            func: self.cfg.func,
            irq_nvecs: self.cfg.irq_nvecs,
            num_rx_rings: self.rx_rings,
            ext_cfg_space: self.cfg.ext_cfg_space,
            fw,
        };
        match chip.family {
            crate::chip::Family::R8169 => {
                // linux: rtl_hw_start_8169()
                hw.write(regs::EARLY_TX_THRES, regs::NO_EARLY_TX);
                self.cp_cmd |= cpcmd::PCI_MUL_RW;
                if chip.ana_pll {
                    self.cp_cmd |= cpcmd::EN_ANA_PLL;
                }
                hw.write(CPLUS_CMD, self.cp_cmd);
                // linux: rtl8169_set_magic_reg()
                if let Some(mut val) = chip.magic_reg {
                    if hw.read(regs::CONFIG2) & regs::config2::PCI_CLOCK_66MHZ != 0 {
                        val |= 0xff;
                    }
                    hw.write(regs::MAGIC_7C, val);
                }
                // disable interrupt coalescing
                hw.write(regs::INTR_MITIGATE, 0);
            }
            crate::chip::Family::R8125 => {
                // linux: rtl_hw_start_8125()
                hw.write(regs::INT_CFG0_8125, regs::IntCfg0(0));
                // disable interrupt coalescing
                let (end, cfg1) = chip
                    .coalesce_8125
                    .unwrap_or((regs::COALESCE_8125_END, false));
                for off in (regs::COALESCE_8125_START..end).step_by(4) {
                    hw.write(hw::Reg::<u32>::new(off), 0);
                }
                if cfg1 {
                    hw.write(regs::INT_CFG1_8125, 0);
                }
                // enable extended tally counter
                access::mac_ocp_modify(&hw, 0xea84, 0, 0x0003)?;
                hw_start::run(&hw, &mut self.phy, &ctx, chip.program).await?;
            }
            crate::chip::Family::R8168 => {
                // linux: rtl_hw_start_8168()
                hw.write(regs::MAX_TX_PACKET_SIZE, hw_start::max_tx_packet_size(chip));
                hw_start::run(&hw, &mut self.phy, &ctx, chip.program).await?;
                // disable interrupt coalescing
                hw.write(regs::INTR_MITIGATE, 0);
            }
        }
        hw_start::enable_exit_l1(&hw, chip).await?;
        hw_start::hw_aspm_clkreq_enable(&hw, chip, aspm, true)?;
        // linux: rtl_set_rx_max_size(): "Low hurts. Let's disable the filtering."
        hw.write(RX_MAX_SIZE, (RX_BUF_SIZE + 1) as u16);
        // linux: rtl_set_rx_tx_desc_registers(); "some iop3xx ARM board
        // needs the TxDescAddrHigh register to be written before
        // TxDescAddrLow to work".
        hw.write(TX_DESC_START_ADDR_HIGH, (tx_addr.0 >> 32) as u32);
        hw.write(TX_DESC_START_ADDR_LOW, tx_addr.0 as u32);
        for (i, ring) in rx.iter().enumerate() {
            let a = ring.bus_addr().0;
            let (high, low) = if i == 0 {
                (RX_DESC_ADDR_HIGH.offset, RX_DESC_ADDR_LOW.offset)
            } else {
                let low = rss::rdsar(i as u32);
                (low + 4, low)
            };
            hw.write(hw::Reg::<u32>::new(high), (a >> 32) as u32);
            hw.write(hw::Reg::<u32>::new(low), a as u32);
        }
        if chip.is_8125() {
            if self.rx_rings > 1 {
                // linux: rtl_set_rss_config(), with rtl8169_init_rss()'s table
                let table = rss::default_indir_table(self.rx_rings);
                rss::write_config(&hw, self.rx_rings, &self.cfg.rss_key, &table);
            } else {
                hw.write(regs::RSS_CTRL_8125, regs::RssCtrl(0));
            }
        }
        hw.write(CFG9346, cfg9346::LOCK);
        self.jumbo_config(&hw, pci);
        // "Initially a 10 us delay. Turned it into a PCI commit. - FR"
        hw.pci_commit();
        hw.write(
            CHIP_CMD,
            ChipCmd(0).with(ChipCmd::TX_ENB, 1).with(ChipCmd::RX_ENB, 1),
        );
        hw.write(RX_CONFIG, chip.rxcfg);
        hw.write(TX_CONFIG, hw_start::tx_config_value(chip));
        self.write_rx_config_features(&hw);
        self.write_rx_filter(&hw);
        irq::irq_enable(&self.regs, self.irq_regs, self.irq_mask);
        Ok(())
    }

    /// `rtl_jumbo_config()`.
    fn jumbo_config<R: Mmio, C: PciConfig + ?Sized>(&self, hw: &R, pci: &C) {
        let jumbo = self.cfg.jumbo();
        hw.write(CFG9346, cfg9346::UNLOCK);
        match self.chip.jumbo {
            Jumbo::None => {}
            Jumbo::Config4Bit0 => hw.mod_reg8_cond(regs::CONFIG4, config4::BIT0, jumbo),
            Jumbo::Config3And4 => {
                hw.mod_reg8_cond(regs::CONFIG3, config3::JUMBO_EN0, jumbo);
                hw.mod_reg8_cond(regs::CONFIG4, config4::JUMBO_EN1, jumbo);
            }
            Jumbo::Config3 => hw.mod_reg8_cond(regs::CONFIG3, config3::JUMBO_EN0, jumbo),
            Jumbo::TxSizeConfig3Config4 => {
                hw.write(regs::MAX_TX_PACKET_SIZE, if jumbo { 0x24 } else { 0x3f });
                hw.mod_reg8_cond(regs::CONFIG3, config3::JUMBO_EN0, jumbo);
                hw.mod_reg8_cond(regs::CONFIG4, config4::BIT0, jumbo);
            }
        }
        hw.write(CFG9346, cfg9346::LOCK);
        if self.cfg.gmii() {
            pcie::set_readrq(pci, readrq(self.chip, jumbo));
        }
    }

    /// `rtl8169_down()`: bus mastering off, [`cleanup`](Self::cleanup),
    /// exit-L1 events off, `rtl_prepare_power_down()` (the 8168e EPHY
    /// fixup; Wake-on-LAN is the caller's), and DASH `driver_stop`. Dump
    /// the counters with [`dump_counters`](Self::dump_counters) first if
    /// you want them (`rtl8169_update_counters()`).
    pub async fn down<H, C, D, TM>(
        &mut self,
        hal: &H,
        pci: &C,
        tx: &mut TxQueue<D, TM>,
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        C: PciConfig + ?Sized,
        D: DmaBuffer,
        TM: Mmio,
    {
        let chip = self.chip;
        // linux: pci_clear_master()
        pcie::set_master(pci, false);
        self.regs.pci_commit();
        let r = self.cleanup(hal, tx).await;
        self.fail(hal, r)?;
        let hw = self.hw(hal);
        let r = async {
            hw_start::disable_exit_l1(&hw, chip).await?;
            // linux: rtl_prepare_power_down()
            if chip.power_down_ephy {
                access::ephy_write(&hw, 0x19, 0xff64).await?;
            }
            Ok(())
        }
        .await;
        self.fail(hal, r)?;
        if self.dash != DashType::None {
            let r = self.driver_stop(hal).await;
            self.fail(hal, r)?;
        }
        self.link = LinkStatus::default();
        lifecycle::enter(hal, &mut self.state, State::Down);
        Ok(())
    }

    // ------------------------------------------------------------------
    // Features, filters, coalescing
    // ------------------------------------------------------------------

    /// `rtl8169_set_features()`: change the offloads. The receive ring's
    /// options follow ([`rx_options`](Self::rx_options)); apply them with
    /// [`RxQueue::set_options`].
    pub fn set_features(&mut self, features: Features) {
        self.cfg.features = features;
        self.cp_cmd = features_cp_cmd(self.cp_cmd, self.chip, features);
        self.write_features(&self.regs);
    }

    fn write_features<R: Mmio>(&self, hw: &R) {
        self.write_rx_config_features(hw);
        hw.write(CPLUS_CMD, self.cp_cmd);
        hw.pci_commit();
    }

    /// `rtl_set_rx_config_features()`.
    fn write_rx_config_features<R: Mmio>(&self, hw: &R) {
        let f = self.cfg.features;
        let is_8125 = self.chip.is_8125();
        hw.modify(RX_CONFIG, |v| rx_config_features(v, f, is_8125));
    }

    /// `rtl_set_rx_mode()`: promiscuous/multicast filtering.
    pub fn set_rx_mode(&mut self, mode: RxMode<'_>) {
        self.filter = mac::rx_filter(mode, self.chip);
        self.write_rx_filter(&self.regs);
    }

    fn write_rx_filter<R: Mmio>(&self, hw: &R) {
        hw.write(regs::MAR4, self.filter.mc_filter[1]);
        hw.write(regs::MAR0, self.filter.mc_filter[0]);
        let rx_mode = self.filter.rx_mode;
        hw.modify(RX_CONFIG, |v| (v & !rxcfg::ACCEPT_OK_MASK) | rx_mode);
    }

    /// `rtl_get_coalesce()` at the current link speed; `None` on 8125.
    pub fn coalesce(&self) -> Option<Coalesce> {
        irq::coalesce_decode(
            self.chip,
            self.link.speed,
            self.regs.read(CPLUS_CMD) & cpcmd::INTT_MASK,
            self.regs.read(regs::INTR_MITIGATE),
        )
    }

    /// `rtl_set_coalesce()`.
    pub fn set_coalesce(&mut self, c: Coalesce) -> Result<(), Error> {
        let r = irq::coalesce_encode(self.chip, self.link.speed, c)?;
        self.cp_cmd = irq::apply_coalesce_cp_cmd(self.cp_cmd, r);
        self.regs.write(regs::INTR_MITIGATE, r.intrmit);
        self.regs.write(CPLUS_CMD, self.cp_cmd);
        self.regs.pci_commit();
        Ok(())
    }

    // ------------------------------------------------------------------
    // Interrupts (for a caller that services them from the control
    // context; an interrupt handler uses its own `IrqHandle`)
    // ------------------------------------------------------------------

    /// `rtl_irq_enable()`.
    pub fn irq_enable(&self) {
        irq::irq_enable(&self.regs, self.irq_regs, self.irq_mask);
    }

    /// `rtl_irq_disable()`.
    pub fn irq_disable(&self) {
        irq::irq_disable(&self.regs, self.irq_regs);
    }

    // ------------------------------------------------------------------
    // Link
    // ------------------------------------------------------------------

    /// Read `PHYstatus` (`rtl8169_xmii_link_ok()` and friends).
    pub fn link_status(&self) -> LinkStatus {
        LinkStatus::decode(self.regs.read(PHY_STATUS))
    }

    /// Compare `PHYstatus` with the last seen link and, on a change to up,
    /// run what phylink's `mac_link_up` does here (`rtl_mac_link_up()`:
    /// `rtl_link_chg_patch()`, Tx LPI off on `VER_46`). Call after a
    /// `LinkChg` interrupt ([`Irq::link_change`]) or from a timer; nothing
    /// here sleeps.
    pub async fn check_link<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<LinkEvent, Error> {
        let chip = self.chip;
        let raw: PhyStatus = self.regs.read(PHY_STATUS);
        if raw.0 == 0xff && self.regs.is_gone() {
            return Err(Error::Gone);
        }
        let now = LinkStatus::decode(raw);
        if now.up == self.link.up && (!now.up || now.speed == self.link.speed) {
            self.link = now;
            return Ok(LinkEvent::NoChange);
        }
        self.link = now;
        if !now.up {
            log!(hal, Info, "Link is Down");
            return Ok(LinkEvent::Down);
        }
        let hw = self.hw(hal);
        link_chg_patch(&hw, chip, now.speed).await?;
        if chip.tx_lpi_off_on_link {
            // linux: rtl_enable_tx_lpi(tp, false)
            hw.modify(regs::EEE_LED, |v| v & !0x07);
            access::eri_clear_bits(&hw, chip.ver, 0x1b0, 0x0003).await?;
        }
        log!(
            hal,
            Info,
            "Link is Up - {}Mbps/{}",
            now.speed.map_or(0, Speed::mbps),
            if now.duplex == Duplex::Full {
                "Full"
            } else {
                "Half"
            }
        );
        Ok(LinkEvent::Up {
            speed: now.speed,
            full_duplex: now.duplex == Duplex::Full,
        })
    }

    // ------------------------------------------------------------------
    // Counters
    // ------------------------------------------------------------------

    /// `rtl8169_update_counters()` + `rtl8169_do_counters(CounterDump)`:
    /// have the chip DMA its tally counters into `buf` (at least
    /// [`COUNTERS_SIZE`] bytes, [`COUNTERS_ALIGN`]-aligned) and decode them.
    /// "Some chips are unable to dump tally counters when the receiver is
    /// disabled": `None` then.
    pub async fn dump_counters<H, D>(&self, hal: &H, buf: &D) -> Result<Option<Counters>, Error>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        check_counters_buffer(buf)?;
        let hw = self.hw(hal);
        let val = hw.read(CHIP_CMD);
        if !val.is_set(ChipCmd::RX_ENB) || val.0 == 0xff {
            return Ok(None);
        }
        do_counters(&hw, buf.bus_addr(), regs::COUNTER_DUMP).await?;
        buf.sync_for_cpu(0, COUNTERS_SIZE);
        hal.fence(hw::Fence::DmaRead);
        Ok(Some(Counters::decode(&hw::bytes::DmaBytes(buf))))
    }

    /// `rtl8169_do_counters(CounterReset)` (`rtl8169_init_counter_offsets()`
    /// on `VER_19` and later; earlier chips only reset on a power cycle,
    /// [`Unsupported::CounterReset`]).
    pub async fn reset_counters<H, D>(&self, hal: &H, buf: &D) -> Result<(), Error>
    where
        H: Sleep + Diag + ?Sized,
        D: DmaBuffer,
    {
        check_counters_buffer(buf)?;
        if !self.chip.counter_reset {
            return Err(Unsupported::CounterReset.into());
        }
        do_counters(&self.hw(hal), buf.bus_addr(), regs::COUNTER_RESET).await
    }
}

// ----------------------------------------------------------------------
// Sequences shared by reset and start, one per behaviour of the chip row
// ----------------------------------------------------------------------

/// `rtl_hw_reset()`: `ChipCmd = CmdReset`, wait for it to clear.
pub async fn hw_reset<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) -> Result<(), Error> {
    hw.write(CHIP_CMD, ChipCmd(0).with(ChipCmd::RESET, 1));
    wait::bit(
        hw.hal,
        Wait::ChipReset,
        hw.regs,
        CHIP_CMD,
        ChipCmd::RESET,
        false,
        hw.t.chip_reset,
    )
    .await?;
    Ok(())
}

/// `rtl8169_cleanup()`'s quiesce, by [`Chip::quiesce`].
async fn quiesce<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    chip: &Chip,
) -> Result<(), Error> {
    let t = hw.t;
    match chip.quiesce {
        Quiesce::Npq => {
            wait::bit(
                hw.hal,
                Wait::Npq,
                hw.regs,
                regs::TX_POLL,
                regs::TxPoll::NPQ,
                false,
                t.npq,
            )
            .await?;
        }
        Quiesce::StopReqTxcfgEmpty => {
            hw.modify(CHIP_CMD, |c| c.with(ChipCmd::STOP_REQ, 1));
            wait::bit(
                hw.hal,
                Wait::TxcfgEmpty,
                hw.regs,
                TX_CONFIG,
                hw::Field::bit(11),
                true,
                t.txcfg_empty_cleanup,
            )
            .await?;
        }
        Quiesce::RxDvGate => {
            let r = hw_start::enable_rxdvgate(hw, chip).await;
            hw.sleep(t.cleanup_rxdv_settle).await;
            r?;
        }
        Quiesce::StopReq => {
            hw.modify(CHIP_CMD, |c| c.with(ChipCmd::STOP_REQ, 1));
            hw.sleep(t.stop_req_settle).await;
        }
    }
    Ok(())
}

/// `rtl_hw_initialize()`: on 8168g and later, gate Rx, stop the engines,
/// leave OOB mode and reinitialise the link-list FIFO
/// (`rtl_hw_init_8168g()`/`rtl_hw_init_8125()`; 8168ep/8117 stop the CMAC
/// first).
pub async fn hw_initialize<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    chip: &Chip,
) -> Result<(), Error> {
    match chip.hw_init {
        HwInit::None => return Ok(()),
        HwInit::R8168ep => hw_start::stop_cmac(hw).await?,
        HwInit::R8168g | HwInit::R8125 => {}
    }
    hw_start::enable_rxdvgate(hw, chip).await?;
    hw.modify(CHIP_CMD, |c| {
        c.without(ChipCmd::TX_ENB).without(ChipCmd::RX_ENB)
    });
    hw.sleep(hw.t.hw_init_settle).await;
    hw.modify(regs::MCU, |m| m.without(regs::Mcu::NOW_IS_OOB));
    access::mac_ocp_modify(hw, 0xe8de, 1 << 14, 0)?;
    wait_ll_share_fifo_ready(hw).await?;
    if chip.hw_init == HwInit::R8125 {
        access::mac_ocp_write(hw, 0xc0aa, 0x07d0)?;
        access::mac_ocp_write(hw, 0xc0a6, 0x0150)?;
        access::mac_ocp_write(hw, 0xc01e, 0x5555)?;
    } else {
        access::mac_ocp_modify(hw, 0xe8de, 0, 1 << 15)?;
    }
    wait_ll_share_fifo_ready(hw).await
}

/// `r8168g_wait_ll_share_fifo_ready()`.
async fn wait_ll_share_fifo_ready<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
) -> Result<(), Error> {
    wait::bit(
        hw.hal,
        Wait::LinkListReady,
        hw.regs,
        regs::MCU,
        regs::Mcu::LINK_LIST_RDY,
        true,
        hw.t.link_list_ready,
    )
    .await?;
    Ok(())
}

/// `rtl_set_d3_pll_down()`.
fn set_d3_pll_down<R: Mmio>(hw: &R, chip: &Chip, enable: bool) {
    let pmch = hw::Reg::<u8>::new(PMCH.offset);
    match chip.d3_pll {
        D3Pll::None => {}
        D3Pll::Pmch8127 => hw.mod_reg8_cond(pmch, Pmch::D3_NO_PLL_DOWN, true),
        D3Pll::Pmch => {
            hw.mod_reg8_cond(pmch, 1 << 6, true);
            hw.mod_reg8_cond(pmch, 1 << 7, !enable);
        }
    }
}

/// `rtl_set_eee_txidle_timer()`: `mtu + ETH_HLEN + 0x20`.
fn set_eee_txidle_timer<R: Mmio>(hw: &R, chip: &Chip, mtu: u32) -> Result<(), Error> {
    let timer = eee_txidle_timer(mtu);
    match chip.eee_txidle {
        EeeTxIdle::MacOcp => access::mac_ocp_write(hw, 0xe048, timer)?,
        EeeTxIdle::Reg8125 => hw.write(regs::EEE_TXIDLE_TIMER_8125, timer),
        EeeTxIdle::None => {}
    }
    Ok(())
}

/// The EEE Tx idle timer for `mtu` (`rtl_set_eee_txidle_timer()`).
#[inline]
#[must_use]
pub const fn eee_txidle_timer(mtu: u32) -> u16 {
    (mtu + quirks::ETH_HLEN + 0x20) as u16
}

/// `rtl_link_chg_patch()`, by [`Chip::link_chg`].
async fn link_chg_patch<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    chip: &Chip,
    speed: Option<Speed>,
) -> Result<(), Error> {
    let ver = chip.ver;
    let w = |addr: u16, mask: u32, v: u32| eri_write(hw, ver, addr, mask, v);
    match chip.link_chg {
        LinkChg::Evl => {
            let (a, b) = match speed {
                Some(Speed::M1000) => (0x11, 0x05),
                Some(Speed::M100) => (0x1f, 0x05),
                _ => (0x1f, 0x3f),
            };
            w(0x1bc, eri_mask::M1111, a).await?;
            w(0x1dc, eri_mask::M1111, b).await?;
            hw_start::reset_packet_filter(hw, ver).await
        }
        LinkChg::F => {
            let (a, b) = if speed == Some(Speed::M1000) {
                (0x11, 0x05)
            } else {
                (0x1f, 0x3f)
            };
            w(0x1bc, eri_mask::M1111, a).await?;
            w(0x1dc, eri_mask::M1111, b).await
        }
        LinkChg::R8402 => {
            if speed == Some(Speed::M10) {
                w(0x1d0, eri_mask::M0011, 0x4d02).await?;
                w(0x1dc, eri_mask::M0011, 0x0060a).await
            } else {
                w(0x1d0, eri_mask::M0011, 0x0000).await
            }
        }
        LinkChg::None => Ok(()),
    }
}

/// `rtl8169_do_counters()`: `CounterAddrHigh`, commit, `CounterAddrLow`,
/// `CounterAddrLow | cmd`, wait for the command bits to clear.
async fn do_counters<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    addr: BusAddr,
    cmd: u32,
) -> Result<(), Error> {
    let lo = addr.0 as u32;
    hw.write(COUNTER_ADDR_HIGH, (addr.0 >> 32) as u32);
    hw.pci_commit();
    hw.write(COUNTER_ADDR_LOW, lo);
    hw.write(COUNTER_ADDR_LOW, lo | cmd);
    wait::until(hw.hal, Wait::CountersCmd, hw.t.counters, || {
        let v = hw.read(COUNTER_ADDR_LOW);
        if v == u32::MAX {
            return Some(Err(Error::Gone));
        }
        (v & (regs::COUNTER_RESET | regs::COUNTER_DUMP) == 0).then_some(Ok(()))
    })
    .await?
}

fn check_counters_buffer<D: DmaBuffer>(buf: &D) -> Result<(), Invalid> {
    if buf.len() < COUNTERS_SIZE {
        return Err(Invalid::BufferTooSmall {
            need: COUNTERS_SIZE,
            have: buf.len(),
        });
    }
    if !buf.bus_addr().is_aligned(COUNTERS_ALIGN) {
        return Err(Invalid::BufferMisaligned {
            align: COUNTERS_ALIGN,
        });
    }
    Ok(())
}

/// `rtl_read_mac_from_reg()`: six byte reads from `reg`.
fn read_mac_from_reg<R: Mmio>(regs: &R, reg: usize) -> [u8; 6] {
    let mut a = [0u8; 6];
    for (i, b) in a.iter_mut().enumerate() {
        *b = regs.read(hw::Reg::<u8>::new(reg + i));
    }
    a
}

/// Poll an asynchronous probe (one that itself goes through an indirect
/// window and waits) within `bound`: Linux's `rtl_loop_wait()` over a
/// `DECLARE_RTL_COND` that does an OCP read. `hw::wait::until` takes a
/// synchronous probe, so the DASH handshakes, whose probe is an ERI/OCP
/// transaction, use this over [`wait::Paced`], which reports `Event::Waited`
/// (as the inner transactions' waits do).
async fn until_async<H, M, F, Fut>(
    hw: &Hw<'_, H, M>,
    what: Wait,
    bound: Bound,
    mut probe: F,
) -> Result<(), Error>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
    F: FnMut() -> Fut,
    Fut: core::future::Future<Output = Result<bool, Error>>,
{
    let mut w = wait::Paced::start(hw.hal, what, bound);
    loop {
        if probe().await? {
            w.ready(());
            return Ok(());
        }
        w.not_yet_unread().await?;
    }
}

// ----------------------------------------------------------------------
// Pure decisions
// ----------------------------------------------------------------------

/// `rtl8169_set_features()`'s `cp_cmd`: `RxChkSum` from `rx_csum`,
/// `RxVlan` from `rx_vlan` on chips before the 8125 ("Pretend we are using
/// VLANs" on `VER_05`, [`Chip::rx_vlan_forced`]: always on there).
#[must_use]
pub const fn features_cp_cmd(cp_cmd: u16, chip: &Chip, f: Features) -> u16 {
    let mut c = cp_cmd;
    if f.rx_csum {
        c |= cpcmd::RX_CHK_SUM;
    } else {
        c &= !cpcmd::RX_CHK_SUM;
    }
    if !chip.is_8125() {
        if f.rx_vlan || chip.rx_vlan_forced {
            c |= cpcmd::RX_VLAN;
        } else {
            c &= !cpcmd::RX_VLAN;
        }
    }
    c
}

/// `rtl_set_rx_config_features()` on a `RxConfig` value.
#[must_use]
pub const fn rx_config_features(rx_config: u32, f: Features, is_8125: bool) -> u32 {
    let mut v = rx_config;
    if f.rx_all {
        v |= rxcfg::ACCEPT_ERR_MASK;
    } else {
        v &= !rxcfg::ACCEPT_ERR_MASK;
    }
    if is_8125 {
        if f.rx_vlan {
            v |= rxcfg::RX_VLAN_8125;
        } else {
            v &= !rxcfg::RX_VLAN_8125;
        }
    }
    v
}

/// `rtl_jumbo_config()`'s read request size ([`Chip::jumbo_readrq`] with
/// jumbo frames, 4096 otherwise).
#[must_use]
pub const fn readrq(chip: &Chip, jumbo: bool) -> u32 {
    if jumbo { chip.jumbo_readrq } else { 4096 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_derivations() {
        let t = Timeouts::LINUX;
        // rtl_loop_wait(tp, &rtl_eriar_cond, 100, 100): 100 iterations of 100 us.
        assert_eq!(t.eriar, Bound::new(ms(10), us(100)));
        assert_eq!(t.gphy_ocp.limit, us(250));
        assert_eq!(t.phyar.limit, us(500));
        assert_eq!(t.chip_reset.limit, ms(10));
        assert_eq!(t.ocp_tx.limit, Duration::from_secs(100));
        assert_eq!(t.npq.limit, ms(40));
        assert_eq!(t.txcfg_empty_cleanup.limit, us(66_600));
        assert_eq!(t.efusear.limit, ms(30));
    }

    #[test]
    fn pure_decisions() {
        let f = Features::LINUX;
        let c = Chip::of;
        assert_eq!(
            features_cp_cmd(0, c(V::V46), f),
            cpcmd::RX_CHK_SUM | cpcmd::RX_VLAN
        );
        assert_eq!(features_cp_cmd(0, c(V::V63), f), cpcmd::RX_CHK_SUM);
        let off = Features {
            rx_csum: false,
            rx_vlan: false,
            ..f
        };
        assert_eq!(
            features_cp_cmd(0xffff, c(V::V46), off),
            !(cpcmd::RX_CHK_SUM | cpcmd::RX_VLAN)
        );
        assert_eq!(
            features_cp_cmd(0, c(V::V05), off),
            cpcmd::RX_VLAN,
            "VER_05 keeps RxVlan"
        );
        assert_eq!(rx_config_features(0x3f, f, false), 0x0f);
        assert_eq!(
            rx_config_features(0, Features { rx_all: true, ..f }, true),
            rxcfg::ACCEPT_ERR_MASK | rxcfg::RX_VLAN_8125
        );
        assert_eq!(readrq(c(V::V25), true), 512);
        assert_eq!(readrq(c(V::V25), false), 4096);
        assert_eq!(readrq(c(V::V46), true), 4096);
        assert_eq!(c(V::V05).magic_reg, Some(0x000f_ff00));
        assert_eq!(c(V::V04).magic_reg, None);
        assert_eq!(eee_txidle_timer(1500), 1500 + 14 + 0x20);
    }

    #[test]
    fn config_for_pci() {
        let c = Config::for_pci(PciKey::new(PciId::new(0x10ec, 0x8168))).unwrap();
        assert!(c.gmii() && !c.jumbo());
        assert_eq!(c.timeouts, Timeouts::LINUX);
        let c = Config::for_pci(PciKey::new(PciId::new(0x10ec, 0x8136))).unwrap();
        assert!(!c.gmii());
        assert_eq!(
            Config::for_pci(PciKey::new(PciId::new(0x8086, 0x10d3))),
            None
        );
    }
}
