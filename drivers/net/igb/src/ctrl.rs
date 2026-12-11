//! The control path: probe, reset, configuration, link watchdog, interrupt
//! setup (Linux `igb_main.c`: `igb_probe()`, `igb_reset()`,
//! `igb_configure()`, `igb_setup_tctl()`, `igb_configure_tx_ring()`,
//! `igb_setup_rctl()`, `igb_configure_rx_ring()`, `igb_setup_srrctl()`,
//! `igb_set_rx_mode()`, `igb_up()`, `igb_down()`, `igb_watchdog_task()`,
//! `igb_has_link()`, `igb_configure_msix()`, `igb_irq_enable()`;
//! `e1000_82575.c`: `igb_reset_hw_82575()`, `igb_reset_hw_82580()`,
//! `igb_init_hw_82575()`, `igb_setup_copper_link_82575()`,
//! `igb_check_for_link_82575()`; `e1000_mac.c`: `igb_setup_link()`,
//! `igb_check_for_copper_link()`, `igb_config_fc_after_link_up()`).
//!
//! Every `async fn` yields only through `Sleep::sleep`, inside the labelled
//! [`hw::wait::bit`]/[`until`](hw::wait::until) or a loop counted by a
//! `Bound`; every bound is in [`Timeouts`]. Nothing here sleeps on behalf of
//! a timer: [`Controller::watchdog`] returns its next deadline.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `igb_probe()` up to `get_invariants` (register reads only) |
//! | [`Controller::init_pci`] | the PCIe `DEVICE_CONTROL2` half of `igb_set_pcie_completion_timeout()` |
//! | [`Controller::reset`] | `igb_reset()` (`reset_hw` + `init_hw`), with `igb_init_phy_params_82575()` on first use |
//! | [`Controller::read_mac_addr`] / [`Controller::set_mac_addr`] | `igb_read_mac_addr_82575()` / `igb_set_mac()` |
//! | [`Controller::validate_nvm_checksum`] | `hw->nvm.ops.validate` as `igb_probe()` calls it |
//! | [`Controller::configure`] | `igb_configure()` for one queue pair |
//! | [`Controller::configure_tx_ring`] / [`Controller::configure_rx_ring`] | `igb_configure_tx_ring()` / `igb_configure_rx_ring()` + `igb_setup_srrctl()` |
//! | [`Controller::set_rx_mode`] | `igb_set_rx_mode()` |
//! | [`Controller::up`] / [`Controller::down`] | `igb_up()` after `igb_configure()` / `igb_down()` without the reset |
//! | [`Controller::watchdog`] | the link half of `igb_watchdog_task()` |
//! | [`Controller::configure_msix`] / [`Controller::irq_enable`] / [`Controller::irq_disable`] | `igb_configure_msix()` / `igb_irq_enable()` / `igb_irq_disable()` |
//! | [`Controller::irq_handle`] → [`IrqHandle::take_irq`], then [`Controller::on_irq`] | the top of `igb_intr()` / `igb_intr_msi()` / `igb_msix_other()` |

use core::time::Duration;
use hw::Hal;

use eth::pause::FcMode;
use hw::time::{ms, s, us};
use hw::{Bound, Diag, Fence, Instant, Mmio, PciConfig, PciKey, Sleep, lifecycle, log};

use crate::ctx::Hw;
use crate::error::{Error, Fault, Invalid, Result, Unsupported};
use crate::irq::{self, IntMode, IrqEvents, IrqHandle};
use crate::mac::{self, Duplex, Mac, Speed};
use crate::nvm::Nvm;
use crate::phy::{self, Phy, PhyKind, attempts, mii, reg as pr};
use crate::quirks::{self, BoardInfo, IvarScheme, MacType, MediaType, Quirks};
use crate::regs::{
    self, CTRL, CTRL_EXT, Ctrl, CtrlExt, EECD, EIAC, EIAM, EICS, EIMC, EIMS, FWSM, GCR, GPIE, Gcr,
    Gpie, IAM, ICR, ICS, IMC, IMS, IVAR_MISC, IVAR_VALID, Icr, PBA, PHPM, Phpm, RCTL, RLPML, RXPBS,
    Rah, Rctl, Rxdctl, STATUS, Srrctl, TCTL, Tctl, Txdctl, VET, Vmolr, WUC, eicr, eitr, rah, ral,
    rdbah, rdbal, rdh, rdlen, rdt, rxdctl, srrctl, tdbah, tdbal, tdh, tdlen, tdt, txdctl, vfta,
    vmolr,
};
use crate::rss;
use crate::rx::{self, RxOptions, RxQueue};
use crate::sem::{self, Semaphore};
use crate::stats::HwStats;
use crate::tx::{MAX_DATA_PER_TXD, TxLimits, TxQueue};

/// Every bounded wait and every fixed delay in the control path, with
/// Linux's values. Tests shorten them; kernels use [`Timeouts::LINUX`].
///
/// A bound is written as Linux's loop count times its per-iteration sleep
/// so the derivation can be checked against the source.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `MDIC.READY`: `E1000_GEN_POLL_TIMEOUT * 3` (1920) × `udelay(50)`
    /// (`igb_read_phy_reg_mdic()`).
    pub mdic_ready: Bound,
    /// `EERD/EEWR.DONE`: 100000 × `udelay(5)` (`igb_poll_eerd_eewr_done()`).
    pub eerd_done: Bound,
    /// `EECD.GNT`: `E1000_NVM_GRANT_ATTEMPTS` (1000) × `udelay(5)`
    /// (`igb_acquire_nvm()`).
    pub nvm_grant: Bound,
    /// `STATUS.GIO_MASTER_ENABLE` clear: `MASTER_DISABLE_TIMEOUT` (800) ×
    /// `udelay(100)` (`igb_disable_pcie_master()`).
    pub master_disable: Bound,
    /// `EECD.AUTO_RD`: `AUTO_READ_DONE_TIMEOUT` (10) × `usleep_range(1000,
    /// 2000)` (`igb_get_auto_rd_done()`).
    pub auto_rd_done: Bound,
    /// `EEMNGCTL` config done: `PHY_CFG_TIMEOUT` (100) × `usleep_range(1000,
    /// 2000)` (`igb_get_cfg_done_82575()`).
    pub phy_cfg_done: Bound,
    /// Per-attempt sleep while polling `SWSM.SMBI`/`SWESMBI`: `udelay(50)`;
    /// the bound is `word_size + 1` attempts (`intel_eth::sem::swsm_bound`).
    pub swsm_poll: Duration,
    /// `SW_FW_SYNC` resource free: 200 × `mdelay(5)`
    /// (`igb_acquire_swfw_sync_82575()`).
    pub swfw_sync: Bound,
    /// PHY link after autoneg restart: `COPPER_LINK_UP_LIMIT` (10) ×
    /// `udelay(10)` (`igb_setup_copper_link()`).
    pub copper_link_up: Bound,
    /// PHY link after forcing speed/duplex: `PHY_FORCE_LIMIT` (20) ×
    /// 100 ms (`igb_phy_force_speed_duplex_m88()`).
    pub phy_force_link: Bound,
    /// The IGP3 forced-link poll interval: 10 ms
    /// (`igb_phy_force_speed_duplex_igp()`), within `phy_force_link`'s
    /// count.
    pub phy_force_poll_igp: Duration,
    /// Autoneg complete: `PHY_AUTO_NEG_LIMIT` (45) × `msleep(100)`
    /// (`igb_wait_autoneg()`).
    pub autoneg_complete: Bound,
    /// `EECD.FLUDONE_I210`: `E1000_FLUDONE_ATTEMPTS` (20000) × `udelay(5)`
    /// (`igb_pool_flash_update_done_i210()`).
    pub flash_update: Bound,
    /// The watchdog's wait for the partner's receiver after a gigabit
    /// link-up: 20 × `msleep(100)` on `PHY_1000T_STATUS`
    /// (`igb_watchdog_task()`; "exceed max 2 second" is only logged). Not
    /// slept: [`Controller::watchdog`] returns a deadline `poll` away.
    pub remote_rx: Bound,
    /// The watchdog period: `mod_timer(&adapter->watchdog_timer,
    /// round_jiffies(jiffies + 2 * HZ))`.
    pub watchdog: Duration,

    // Fixed delays.
    /// After disabling Tx and Rx before a MAC reset:
    /// `usleep_range(10000, 20000)` (`igb_reset_hw_82575()`).
    pub after_tx_rx_disable: Duration,
    /// "Add delay to insure DEV_RST has time to complete":
    /// `usleep_range(5000, 6000)` (`igb_reset_hw_82580()`).
    pub after_dev_rst: Duration,
    /// `CTRL.PHY_RST` held: `phy->reset_delay_us` (100 µs).
    pub phy_reset_assert: Duration,
    /// After releasing `PHY_RST`: `udelay(150)`.
    pub phy_reset_settle: Duration,
    /// After `BMCR.RESET`: `udelay(1)` (`igb_phy_sw_reset()`).
    pub phy_sw_reset_settle: Duration,
    /// Between the two PHY id reads: `udelay(20)` (`igb_get_phy_id()`).
    pub phy_id_gap: Duration,
    /// After an IGP PHY reset: `msleep(100)` ("Wait 100ms for MAC to
    /// configure PHY from NVM settings", `igb_copper_link_setup_igp()`).
    pub after_igp_phy_reset: Duration,
    /// SFP cage power-up before touching an SGMII PHY: `msleep(300)`.
    pub sfp_power_up: Duration,
    /// After `BMCR.PDOWN`: `usleep_range(1000, 2000)`
    /// (`igb_power_down_phy_copper()`).
    pub power_down_settle: Duration,
    /// Between I210 PLL workaround attempts: `usleep_range(1000, 2000)`
    /// (`igb_pll_workaround_i210()`).
    pub pll_retry: Duration,
    /// After disabling the Tx queues in `igb_configure_tx()` and Rx/Tx in
    /// `igb_down()`: `usleep_range(10000, 20000)` / `(10000, 11000)`.
    pub queue_disable_settle: Duration,
}

impl Timeouts {
    /// The Linux values, each bound written as Linux's loop count times its
    /// per-iteration sleep so the derivation reads off the source.
    pub const LINUX: Self = Self {
        mdic_ready: Bound::new(us(1920 * 50), us(50)),
        eerd_done: Bound::new(us(100_000 * 5), us(5)),
        nvm_grant: Bound::new(us(1000 * 5), us(5)),
        master_disable: Bound::new(us(800 * 100), us(100)),
        auto_rd_done: Bound::new(ms(10), ms(1)),
        phy_cfg_done: Bound::new(ms(100), ms(1)),
        swsm_poll: us(50),
        swfw_sync: Bound::new(ms(200 * 5), ms(5)),
        copper_link_up: Bound::new(us(10 * 10), us(10)),
        phy_force_link: Bound::new(ms(20 * 100), ms(100)),
        phy_force_poll_igp: ms(10),
        autoneg_complete: Bound::new(ms(45 * 100), ms(100)),
        flash_update: Bound::new(us(20_000 * 5), us(5)),
        remote_rx: Bound::new(ms(20 * 100), ms(100)),
        watchdog: s(2),

        after_tx_rx_disable: ms(10),
        after_dev_rst: ms(5),
        phy_reset_assert: us(100),
        phy_reset_settle: us(150),
        phy_sw_reset_settle: us(1),
        phy_id_gap: us(20),
        after_igp_phy_reset: ms(100),
        sfp_power_up: ms(300),
        power_down_settle: ms(1),
        pll_retry: ms(1),
        queue_disable_settle: ms(10),
    };
}

/// `ETH_DATA_LEN`.
pub const ETH_DATA_LEN: u32 = 1500;
/// `IGB_ETH_PKT_HDR_PAD`: `ETH_HLEN + ETH_FCS_LEN + 2 * VLAN_HLEN`.
pub const ETH_PKT_HDR_PAD: u32 = 14 + 4 + 2 * 4;
/// `IGB_MAX_FRAME_BUILD_SKB` (`IGB_RXBUFFER_1536 - NET_IP_ALIGN`, x86).
pub const MAX_FRAME_BUILD_SKB: u32 = 1536;
/// `IGB_DEFAULT_ITR`: dynamic conservative moderation.
pub const DEFAULT_ITR: u32 = 3;
/// `IGB_RX_PTHRESH` (12 on I354).
const fn rx_pthresh(mac: MacType) -> u32 {
    if matches!(mac, MacType::I354) { 12 } else { 8 }
}
/// `IGB_RX_HTHRESH`.
const RX_HTHRESH: u32 = 8;
/// `IGB_TX_PTHRESH` (20 on I354).
const fn tx_pthresh(mac: MacType) -> u32 {
    if matches!(mac, MacType::I354) { 20 } else { 8 }
}
/// `IGB_TX_HTHRESH`.
const TX_HTHRESH: u32 = 1;
/// `IGB_RX_WTHRESH`: 1 on an 82576 with MSI-X, else 4.
const fn rx_wthresh(mac: MacType, msix: bool) -> u32 {
    if matches!(mac, MacType::I82576) && msix {
        1
    } else {
        4
    }
}
/// `IGB_TX_WTHRESH`: 1 on an 82576 with MSI-X, else 16.
const fn tx_wthresh(mac: MacType, msix: bool) -> u32 {
    if matches!(mac, MacType::I82576) && msix {
        1
    } else {
        16
    }
}
/// `PCIE_DEVICE_CONTROL2_16ms`: completion timeout range 16 ms - 55 ms.
const PCIE_DEVICE_CONTROL2_16MS: u16 = 0x0005;
/// The RSS key used unless the caller supplies one. Linux fills it with
/// random bytes (`netdev_rss_key_fill()`); this is the Microsoft
/// verification key, so hashes are reproducible.
pub const DEFAULT_RSS_KEY: [u8; rss::KEY_BYTES] = eth::rss::MS_KEY;

/// Caller-supplied configuration (Linux module parameters, `igb_sw_init()`
/// and `igb_probe()` defaults).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// What `igb_pci_tbl` matched on.
    pub key: PciKey,
    /// The board table entry (before register-driven refinement).
    pub board: BoardInfo,
    /// Wait bounds (tests shorten them).
    pub timeouts: Timeouts,
    /// MTU in bytes (`netdev->mtu`, 1500).
    pub mtu: u32,
    /// Rx buffer size (`IGB_RXBUFFER_2048`; 3072 for large frames).
    pub rx_buffer_len: u32,
    /// `rx_itr_setting`/`tx_itr_setting` (`IGB_DEFAULT_ITR`, 3).
    pub itr_setting: u32,
    /// Requested flow control (`fc.requested_mode`); `None` takes the
    /// NVM's word (`e1000_fc_default`).
    pub fc: Option<FcMode>,
    /// Autonegotiate (vs. force `forced_speed_duplex`).
    pub autoneg: bool,
    /// Advertisement (`ADVERTISE_*` bits; 0 = everything the PHY can).
    pub autoneg_advertised: u16,
    /// Forced speed/duplex (`ADVERTISE_*` bit) when `autoneg` is off.
    pub forced_speed_duplex: u16,
    /// Interrupt mode (`IGB_FLAG_HAS_MSIX` when the caller enabled MSI-X).
    pub int_mode: IntMode,
    /// Deliver bad frames (`NETIF_F_RXALL`).
    pub rx_all: bool,
    /// Report RSS hashes (`NETIF_F_RXHASH`).
    pub rx_hash: bool,
    /// RSS queues in use (`adapter->rss_queues`, 1 here by default).
    pub rss_queues: u8,
    /// RSS hash key (`adapter->rss_key`).
    pub rss_key: [u8; rss::KEY_BYTES],
    /// Hash UDP over IPv4/IPv6 too (`IGB_FLAG_RSS_FIELD_IPV4_UDP`/`_IPV6_UDP`).
    pub rss_udp: (bool, bool),
}

impl Config {
    /// Linux's defaults for a device in `igb_pci_tbl`; `None` when the
    /// table does not bind it. `Config::for_pci(PciKey::read_from(cfg))`
    /// reads the key from configuration space.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        let board = quirks::board_for(key)?;
        Some(Self {
            key,
            board,
            timeouts: Timeouts::LINUX,
            mtu: ETH_DATA_LEN,
            rx_buffer_len: rx::DEFAULT_BUFFER_LEN,
            itr_setting: DEFAULT_ITR,
            fc: None,
            autoneg: true,
            autoneg_advertised: 0,
            forced_speed_duplex: 0,
            int_mode: if board.quirks.contains(Quirks::HAS_MSIX) {
                IntMode::MsiX
            } else {
                IntMode::Msi
            },
            rx_all: false,
            rx_hash: true,
            rss_queues: 1,
            rss_key: DEFAULT_RSS_KEY,
            rss_udp: (false, false),
        })
    }

    /// `adapter->max_frame_size = mtu + IGB_ETH_PKT_HDR_PAD`.
    #[must_use]
    pub const fn max_frame_size(&self) -> u32 {
        self.mtu + ETH_PKT_HDR_PAD
    }
}

/// Where the controller is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; registers only read.
    New,
    /// Reset and initialised; rings not configured.
    Reset,
    /// Rings configured and interrupts enabled.
    Up,
    /// Quiesced by [`Controller::down`].
    Down,
    /// A sequence failed; reset again.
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

/// Link state as the watchdog last saw it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LinkState {
    /// Carrier on.
    pub up: bool,
    /// Speed when up.
    pub speed: Option<Speed>,
    /// Duplex when up.
    pub duplex: Option<Duplex>,
    /// SmartSpeed downgraded the link.
    pub downgraded: bool,
}

/// What a watchdog tick found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkEvent {
    /// Nothing changed.
    NoChange,
    /// Link came up (`netif_carrier_on`).
    Up {
        /// Speed.
        speed: Speed,
        /// Duplex.
        duplex: Duplex,
    },
    /// Link went down (`netif_carrier_off`).
    Down,
}

/// Receive filtering request (`igb_set_rx_mode()`, `igb_vlan_mode()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxMode<'a> {
    /// `IFF_PROMISC`.
    pub promiscuous: bool,
    /// `IFF_ALLMULTI`.
    pub all_multicast: bool,
    /// Multicast addresses for the MTA.
    pub multicast: &'a [[u8; 6]],
    /// Secondary unicast addresses for the spare RARs.
    pub unicast: &'a [[u8; 6]],
    /// Hardware VLAN tag stripping (`NETIF_F_HW_VLAN_CTAG_RX`).
    pub vlan_strip: bool,
}

/// The igb controller: registers, the MAC/PHY/NVM components and the
/// control-path state. See the [crate docs](crate) for ownership.
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    board: BoardInfo,
    mac: Mac,
    phy: Phy,
    nvm: Nvm,
    sem: Semaphore,
    link: LinkState,
    state: State,
    phy_identified: bool,
    mac_read: bool,
    eims_enable_mask: u32,
    itr_val: u32,
    tx_timeout_factor: u8,
    pba_kb: u32,
    /// A gigabit link-up waiting for the partner.s receiver
    /// (`REMOTE_RX_STATUS`) since this instant.
    remote_rx_since: Option<Instant>,
    /// Accumulated hardware counters (`adapter->stats`).
    stats: HwStats,
}

impl<M: Mmio> Controller<M> {
    /// Attach: read `STATUS`, `CTRL_EXT`, `FWSM` and `EECD` to refine the
    /// board info (`igb_get_invariants_82575()`: medium, port, firmware)
    /// and size the NVM. Writes nothing.
    ///
    /// SerDes and SGMII ports (`CTRL_EXT.LINK_MODE` other than internal
    /// PHY) are [`Unsupported::SerdesLink`]: the PCS link setup and the SFP
    /// I2C probing are not implemented (README, known gaps).
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let status = regs.read(STATUS);
        if status.0 == u32::MAX {
            return Err(Error::Gone);
        }
        let ctrl_ext = regs.read(CTRL_EXT);
        let fwsm = regs.read(FWSM);
        let eecd = regs.read(EECD);
        // linux: igb_rd32(): a read of all ones, confirmed by a second
        // register reading all ones, is the device gone ("PCIe link lost"),
        // not a board to refine.
        if [ctrl_ext.0, fwsm.0, eecd.0].contains(&u32::MAX) && regs.read(STATUS).0 == u32::MAX {
            return Err(Error::Gone);
        }
        let board = cfg
            .board
            .refine(ctrl_ext, status, fwsm.get(regs::Fwsm::MODE));
        if board.media != MediaType::Copper || board.sgmii_active {
            return Err(Unsupported::SerdesLink.into());
        }
        let mac_type = board.mac;
        let t = &cfg.timeouts;
        let nvm = Nvm::probe(eecd, mac_type, board.func, t);
        let mut mac = Mac::new(mac_type, board.media);
        mac.autoneg = cfg.autoneg;
        mac.forced_speed_duplex = cfg.forced_speed_duplex;
        mac.fc.requested = cfg.fc;
        mac.arc_subsystem_valid = board.arc_subsystem_valid;
        let mut phy = Phy::new(
            mac_type,
            board.media,
            board.phy_swfw_mask(),
            board.func,
            t.mdic_ready,
        );
        phy.autoneg_advertised = cfg.autoneg_advertised;
        let sem = sem::semaphore(mac_type, nvm.word_size, t);
        Ok(Self {
            regs,
            cfg,
            board,
            mac,
            phy,
            nvm,
            sem,
            link: LinkState::default(),
            state: State::New,
            phy_identified: false,
            mac_read: false,
            eims_enable_mask: 0,
            itr_val: irq::initial_itr(cfg.itr_setting),
            tx_timeout_factor: 1,
            pba_kb: 0,
            remote_rx_since: None,
            stats: HwStats::default(),
        })
    }

    // ------------------------------------------------------------------
    // Accessors
    // ------------------------------------------------------------------

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The board info, refined from the device's registers.
    #[must_use]
    pub const fn board(&self) -> &BoardInfo {
        &self.board
    }
    /// Quirks in effect.
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.board.quirks
    }
    /// Wait bounds.
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// The MAC component.
    #[must_use]
    pub const fn mac(&self) -> &Mac {
        &self.mac
    }
    /// The PHY component.
    #[must_use]
    pub const fn phy(&self) -> &Phy {
        &self.phy
    }
    /// The NVM component.
    #[must_use]
    pub const fn nvm(&self) -> &Nvm {
        &self.nvm
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Link state.
    #[must_use]
    pub const fn link(&self) -> LinkState {
        self.link
    }
    /// Accumulated hardware counters ([`update_stats`](Self::update_stats)).
    #[must_use]
    pub const fn stats(&self) -> &HwStats {
        &self.stats
    }
    /// The register region (BAR0).
    pub fn mmio(&self) -> &M {
        &self.regs
    }
    /// A second register handle for a [`TxQueue`]/[`RxQueue`].
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }
    /// `adapter->max_frame_size`.
    #[must_use]
    pub const fn max_frame_size(&self) -> u32 {
        self.cfg.max_frame_size()
    }
    /// The Rx packet buffer size `igb_reset()` computed, in KiB.
    #[must_use]
    pub const fn pba_kb(&self) -> u32 {
        self.pba_kb
    }
    /// `tx_timeout_factor` for the caller's Tx hang timer (1, or 14 at 10 Mb/s).
    #[must_use]
    pub const fn tx_timeout_factor(&self) -> u8 {
        self.tx_timeout_factor
    }
    /// `adapter->eims_enable_mask` after [`configure_msix`](Self::configure_msix).
    #[must_use]
    pub const fn eims_enable_mask(&self) -> u32 {
        self.eims_enable_mask
    }
    /// The current queue-vector interval (`q_vector->itr_val`).
    #[must_use]
    pub const fn itr_val(&self) -> u32 {
        self.itr_val
    }
    /// The limits a [`TxQueue`] on hardware queue `index` needs: the 82575
    /// stamps its ring's index on context and data descriptors
    /// (`IGB_RING_FLAG_TX_CTX_IDX`).
    #[must_use]
    pub fn tx_limits(&self, index: u8) -> TxLimits {
        TxLimits {
            max_per_txd: MAX_DATA_PER_TXD,
            ctx_idx: self.board.mac.tx_ctx_idx().then_some(index),
        }
    }
    /// The options an [`RxQueue`] needs.
    #[must_use]
    pub fn rx_options(&self) -> RxOptions {
        RxOptions {
            buffer_len: self.cfg.rx_buffer_len,
            crc_stripped: true,
            accept_errors: self.cfg.rx_all,
            sctp_csum_quirk: self.board.mac.rx_sctp_csum_quirk(),
            rx_hash: self.cfg.rx_hash,
        }
    }
    /// Bytes of descriptor memory for `count` descriptors.
    #[must_use]
    pub const fn ring_bytes(count: u32) -> usize {
        count as usize * crate::wire::DESC_SIZE
    }

    #[inline(always)]
    fn hw<'a, H: Sleep + Diag + ?Sized>(regs: &'a M, t: &'a Timeouts, hal: &'a H) -> Hw<'a, H, M> {
        Hw::new(hal, regs, t)
    }

    // ------------------------------------------------------------------
    // Configuration space
    // ------------------------------------------------------------------

    /// The configuration-space half of `igb_set_pcie_completion_timeout()`:
    /// on a capability-version-2 device whose `GCR` completion timeout is
    /// unset, set PCIe `DEVICE_CONTROL2` to the 16-55 ms range. (The `GCR`
    /// half runs in every [`reset`](Self::reset).) Call before the first
    /// reset.
    pub fn init_pci<C: PciConfig + ?Sized>(&self, pci: &C) {
        let gcr = self.regs.read(GCR);
        if gcr.get(Gcr::CMPL_TMOUT) != 0 || !gcr.is_set(Gcr::CAP_VER2) {
            return;
        }
        if let Some(exp) = hw::pci::pcie::ExpCap::find(pci) {
            let off = hw::pci::pcie::PCI_EXP_DEVCTL2;
            exp.write16(pci, off, exp.read16(pci, off) | PCIE_DEVICE_CONTROL2_16MS);
        }
    }

    // ------------------------------------------------------------------
    // Reset
    // ------------------------------------------------------------------

    /// `igb_reset()`: packet buffer and flow-control thresholds, the MAC
    /// reset (`reset_hw`), `init_hw` (filters, link setup, counters), the
    /// default MAC filter and `VET`. On the first call also does the
    /// probe-time steps that touch the PHY (`igb_init_phy_params_82575()`:
    /// `CTRL_EXT.I2C_ENA`, PHY identification) and reads the MAC address
    /// between `reset_hw` and `init_hw` as `igb_probe()` does.
    pub async fn reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let r = self.reset_inner(hal).await;
        let to = if r.is_ok() {
            State::Reset
        } else {
            State::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    async fn reset_inner<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        {
            let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
            if hw.is_gone() {
                return Err(Error::Gone);
            }
        }
        if !self.phy_identified {
            self.init_phy_params(hal).await?;
            self.phy_identified = true;
        }
        let Self {
            regs,
            cfg,
            board,
            mac,
            phy,
            nvm,
            sem,
            ..
        } = self;
        let hw = Self::hw(regs, &cfg.timeouts, hal);
        let mac_type = mac.mac_type;
        let max_frame = cfg.max_frame_size();

        // Repartition Pba for greater than 9k mtu; to take effect CTRL.RST
        // is required.
        let mut pba = mac::pba_for(mac_type, hw.read(RXPBS).0);
        if mac_type == MacType::I82575 {
            // write Rx PBA so that hardware can report correct Tx PBA
            hw.write(PBA, pba);
            pba = mac::pba_82575(pba, hw.read(PBA) >> 16, max_frame);
            hw.write(PBA, pba);
        }
        // flow control settings: "the full Rx FIFO size minus one full Tx
        // plus one full Rx frame"
        let (high, low) = mac::fc_thresholds(pba, max_frame);
        mac.fc.high_water = high;
        mac.fc.low_water = low;
        mac.fc.pause_time = 0xFFFF;
        mac.fc.send_xon = true;
        if let Some(r) = mac.fc.requested {
            mac.fc.current = r;
        }
        self.pba_kb = pba;

        // Allow time for pending master requests to run
        let alt = Self::reset_hw(&hw, mac_type, nvm, sem).await?;
        if let Some(a) = alt {
            mac.rar_set(&hw, &a, 0)?;
        }
        if !self.mac_read {
            // igb_probe(): hw->mac.ops.read_mac_addr after reset_hw.
            let addr = Nvm::read_mac_addr_rar0(&hw)?;
            mac.perm_addr = addr;
            mac.addr = addr;
            self.mac_read = true;
        }
        hw.write(WUC, 0);
        if let Err(e) = Self::init_hw(&hw, board, mac, phy, nvm, sem).await {
            // igb_reset(): dev_err "Hardware Error" and carry on.
            log!(hal, Error, "hardware error: {e}");
            if matches!(e, Error::Gone) {
                return Err(e);
            }
        }
        // RAR registers were cleared during init_hw: recover the default
        // RAR entry (igb_set_default_mac_filter()).
        mac.rar_set_pool(&hw, &mac.addr, 0, Some(0))?;
        // Flow control settings reset on hardware reset, so guarantee flow
        // control is off when forcing speed.
        if !mac.autoneg {
            mac.force_mac_fc(&hw);
        }
        // igb_init_dmac(), EEE, PTP, thermal sensor: gaps (README).
        // Enable h/w to recognize an 802.1Q VLAN Ethernet packet
        hw.write(VET, regs::val::ETHERNET_IEEE_VLAN_TYPE);
        self.link = LinkState::default();
        self.eims_enable_mask = 0;
        Ok(())
    }

    /// `igb_init_phy_params_82575()`'s register work: clear
    /// `CTRL_EXT.I2C_ENA` (internal PHY), read the PHY id and classify it.
    async fn init_phy_params<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let Self {
            regs,
            cfg,
            board,
            phy,
            nvm,
            sem,
            mac,
            ..
        } = self;
        let hw = Self::hw(regs, &cfg.timeouts, hal);
        // E1000_CTRL_I2C_ENA is bit 25 of CTRL_EXT here (Linux applies the
        // CTRL name to the CTRL_EXT value).
        hw.modify(CTRL_EXT, |c| CtrlExt(c.0 & !(1 << 25)));
        phy.get_phy_id(&hw, sem, board.sgmii_active).await?;
        log!(
            hal,
            Info,
            "{} {:?} port {} PHY {:?} id {:#010x} rev {} NVM {:?} {} words quirks {:?}",
            cfg.key.id,
            mac.mac_type,
            board.func,
            phy.kind,
            phy.id,
            phy.revision,
            nvm.kind,
            nvm.word_size,
            board.quirks
        );
        Ok(())
    }

    /// `igb_reset_hw_82575()` / `igb_reset_hw_82580()`: quiesce DMA, mask
    /// interrupts, stop Rx/Tx, global reset, wait for the NVM auto-read,
    /// clear interrupts. Returns the alternate MAC address to install in
    /// `RAR[0]` (`igb_check_alt_mac_addr()`), if the NVM names one.
    async fn reset_hw<H: Sleep + Diag + ?Sized>(
        hw: &Hw<'_, H, M>,
        mac_type: MacType,
        nvm: &Nvm,
        sem: &mut Semaphore,
    ) -> Result<Option<[u8; 6]>> {
        // Prevent the PCI-E bus from sticking if there is no TLP connection
        // on the last TLP read/write transaction when MAC is reset.
        match Mac::disable_pcie_master(hw).await {
            Err(Error::Gone) => return Err(Error::Gone),
            Err(e) => log!(
                hw.hal,
                Debug,
                "PCI-E Master disable polling has failed: {e}"
            ),
            Ok(()) => {}
        }
        if mac_type < MacType::I82580 {
            // set the completion timeout for interface (82575 only does
            // this in reset_hw; 82580+ in init_hw via the same helper).
            let _ = Mac::set_pcie_completion_timeout(hw);
        }
        // Masking off all interrupts
        hw.write(IMC, Icr(u32::MAX));
        hw.write(RCTL, Rctl(0));
        hw.write(TCTL, Tctl(0).with(Tctl::PSP, 1));
        hw.flush();
        hw.sleep(hw.t.after_tx_rx_disable).await;
        // Issuing a global reset to MAC (DEV_RST is only used when another
        // function asked for a global device reset, which this driver
        // never does: global_device_reset = false).
        let ctrl = hw.read(CTRL);
        hw.write(CTRL, ctrl.with(Ctrl::RST, 1));
        hw.flush();
        match Mac::get_auto_rd_done(hw).await {
            Err(Error::Gone) => return Err(Error::Gone),
            // "When auto config read does not complete, do not return with
            // an error. This can happen in situations where there is no
            // eeprom and prevents getting link."
            Err(e) => log!(hw.hal, Debug, "Auto Read Done did not complete: {e}"),
            Ok(()) => {}
        }
        if mac_type >= MacType::I82580 {
            // clear global device reset status bit
            hw.write(STATUS, regs::Status(0).with(regs::Status::DEV_RST_SET, 1));
        } else if !Nvm::present(hw) {
            // igb_reset_init_script_82575(): the 82575 with no EEPROM.
            log!(hw.hal, Warn, "no EEPROM: 82575 init script not implemented");
        }
        // Clear any pending interrupt events.
        hw.write(IMC, Icr(u32::MAX));
        let _ = hw.read(ICR);
        if hw.is_gone() {
            return Err(Error::Gone);
        }
        // Install any alternate MAC address into RAR0
        nvm.check_alt_mac_addr(hw, sem).await
    }

    /// `igb_init_hw_82575()`: LEDs, VLAN filter, receive addresses, MTA,
    /// UTA, link setup, statistics.
    async fn init_hw<H: Sleep + Diag + ?Sized>(
        hw: &Hw<'_, H, M>,
        board: &BoardInfo,
        mac: &mut Mac,
        phy: &mut Phy,
        nvm: &Nvm,
        sem: &mut Semaphore,
    ) -> Result<()> {
        if mac.mac_type >= MacType::I82580 {
            let _ = Mac::set_pcie_completion_timeout(hw);
        }
        if mac.mac_type >= MacType::I210 && !crate::nvm::flash_present(hw.read(EECD)) {
            // igb_pll_workaround_i210() needs configuration-space writes
            // around a PHY reset; not implemented (README).
            log!(
                hw.hal,
                Warn,
                "flashless I210 PLL workaround not implemented"
            );
        }
        // Initialize identification LED; not fatal.
        match nvm.led_default(hw, sem, mac.media).await {
            Ok(data) => mac.id_led_init(hw, data),
            Err(e) => log!(hw.hal, Debug, "Error initializing identification LED: {e}"),
        }
        // Disabling VLAN filtering
        mac.clear_vfta(hw);
        // Setup the receive address
        mac.init_rx_addrs(hw);
        // Zero out the Multicast HASH table
        Mac::clear_mta(hw);
        // Zero out the Unicast HASH table
        mac.clear_uta(hw);
        // Setup link and flow control
        let r = Self::setup_link(hw, mac, phy, nvm, sem).await;
        // Clear all of the statistics registers (clear on read). "It is
        // important that we do this after we have tried to establish link
        // because the symbol error count will increment wildly if there is
        // no link."
        mac.clear_hw_cntrs(hw, board.sgmii_active);
        r
    }

    /// `igb_setup_link()`: flow control default from the NVM, the copper
    /// link setup, then the flow-control registers.
    async fn setup_link<H: Sleep + Diag + ?Sized>(
        hw: &Hw<'_, H, M>,
        mac: &mut Mac,
        phy: &mut Phy,
        nvm: &Nvm,
        sem: &mut Semaphore,
    ) -> Result<()> {
        // In the case of the phy reset being blocked, we already have a
        // link. We do not need to set it up again.
        if Phy::reset_blocked(hw) {
            return Ok(());
        }
        // If requested flow control is set to default, set flow control
        // based on the EEPROM flow control settings.
        let requested = match mac.fc.requested {
            Some(r) => r,
            None => nvm.default_fc(hw, sem).await?,
        };
        mac.fc.requested = Some(requested);
        mac.fc.current = requested;
        Self::setup_copper_link(hw, mac, phy, sem).await?;
        // Initialize the flow control address, type, and PAUSE timer
        // registers to their default values.
        mac.init_fc_regs(hw);
        Ok(())
    }

    /// `igb_setup_copper_link_82575()` + `igb_setup_copper_link()`.
    async fn setup_copper_link<H: Sleep + Diag + ?Sized>(
        hw: &Hw<'_, H, M>,
        mac: &mut Mac,
        phy: &mut Phy,
        sem: &mut Semaphore,
    ) -> Result<()> {
        hw.modify(CTRL, |c| {
            c.with(Ctrl::SLU, 1)
                .without(Ctrl::FRCSPD)
                .without(Ctrl::FRCDPX)
        });
        // Clear Go Link Disconnect bit on supported devices
        if matches!(
            mac.mac_type,
            MacType::I82580 | MacType::I350 | MacType::I210 | MacType::I211
        ) {
            hw.modify(PHPM, |p| p.without(Phpm::GO_LINKD));
        }
        match phy.kind {
            PhyKind::M88 | PhyKind::I210 => {
                if matches!(
                    phy.id,
                    phy::id::I347AT4_E
                        | phy::id::M88E1112_E
                        | phy::id::M88E1543_E
                        | phy::id::M88E1512_E
                        | phy::id::I210_I
                ) {
                    phy.setup_m88_gen2(hw, sem).await?;
                } else {
                    phy.setup_m88(hw, sem).await?;
                }
            }
            PhyKind::Igp3 => phy.setup_igp(hw, sem, mac.autoneg).await?,
            PhyKind::I82580 => phy.setup_82580(hw, sem).await?,
            PhyKind::Bcm54616 => {}
            PhyKind::Unknown | PhyKind::None => return Err(Fault::UnknownPhy { id: phy.id }.into()),
        }
        // igb_setup_copper_link()
        if mac.autoneg {
            // Setup autoneg and flow control advertisement and perform
            // autonegotiation.
            phy.copper_link_autoneg(hw, sem, mac.fc.current).await?;
        } else {
            // PHY will be set to 10H, 10F, 100H or 100F depending on user
            // settings.
            phy.force_speed_duplex(hw, sem, mac.forced_speed_duplex)
                .await?;
            mac.fc.current = FcMode::None;
        }
        // Check link status. Wait up to 100 microseconds for link to
        // become valid.
        let b = hw.t.copper_link_up;
        if phy.has_link(hw, sem, attempts(b), b.poll).await? {
            Mac::config_collision_dist(hw);
            Self::config_fc_after_link_up(hw, mac, phy, sem).await?;
        }
        Ok(())
    }

    /// `igb_config_fc_after_link_up()` for copper: once autoneg completes,
    /// resolve pause from our advertisement and the partner's, and program
    /// `CTRL.TFCE/RFCE`.
    async fn config_fc_after_link_up<H: Sleep + Diag + ?Sized>(
        hw: &Hw<'_, H, M>,
        mac: &mut Mac,
        phy: &Phy,
        sem: &mut Semaphore,
    ) -> Result<()> {
        let (complete, adv, lpa) = if mac.autoneg {
            // "Read the MII Status Register and check to see if AutoNeg has
            // completed. We read this twice because this reg has some
            // "sticky" (latched) bits."
            let _ = phy.read_reg(hw, sem, pr::STATUS).await?;
            let s = phy.read_reg(hw, sem, pr::STATUS).await?;
            if s & mii::SR_AUTONEG_COMPLETE == 0 {
                (false, 0, 0)
            } else {
                let adv = phy.read_reg(hw, sem, pr::AUTONEG_ADV).await?;
                let lpa = phy.read_reg(hw, sem, pr::LP_ABILITY).await?;
                (true, adv, lpa)
            }
        } else {
            (false, 0, 0)
        };
        mac.resolve_fc_after_link_up(hw, complete, adv, lpa);
        Ok(())
    }

    // ------------------------------------------------------------------
    // MAC address, NVM, PHY access
    // ------------------------------------------------------------------

    /// `igb_read_mac_addr_82575()`: install the NVM's alternate address
    /// if there is one, then read `RAR[0]`. Records `perm_addr` and `addr`.
    pub async fn read_mac_addr<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<[u8; 6]> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        if let Some(alt) = self.nvm.check_alt_mac_addr(&hw, &mut self.sem).await? {
            self.mac.rar_set(&hw, &alt, 0)?;
        }
        let addr = Nvm::read_mac_addr_rar0(&hw)?;
        // linux: igb_probe() refuses an address !is_valid_ether_addr()
        // ("Invalid MAC Address"); igb_rd32() has already reported the
        // all-ones RAR read of a removed device as "PCIe link lost".
        if !eth::MacAddr(addr).is_valid() {
            if hw.is_gone() {
                return Err(Error::Gone);
            }
            return Err(Fault::InvalidMacAddr { addr }.into());
        }
        self.mac.perm_addr = addr;
        self.mac.addr = addr;
        self.mac_read = true;
        Ok(addr)
    }

    /// The MAC address words of the NVM (what the hardware loaded into
    /// `RAR[0]` at reset), independent of the RAR contents.
    pub async fn read_mac_addr_from_nvm<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<[u8; 6]> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        let mut w = [0u16; 3];
        let off = crate::nvm::word::MAC_ADDR + crate::nvm::lan_func_offset(self.nvm.func);
        self.nvm.read(&hw, &mut self.sem, off, &mut w).await?;
        let mut a = [0u8; 6];
        for (i, x) in w.iter().enumerate() {
            a[2 * i] = *x as u8;
            a[2 * i + 1] = (*x >> 8) as u8;
        }
        Ok(a)
    }

    /// `igb_set_mac()`: a new station address in `RAR[0]` (with the PF
    /// pool, `igb_set_default_mac_filter()`).
    pub fn set_mac_addr<H: Sleep + Diag + ?Sized>(&mut self, hal: &H, addr: [u8; 6]) -> Result<()> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        self.mac.addr = addr;
        self.mac.rar_set_pool(&hw, &addr, 0, Some(0))
    }

    /// `hw->nvm.ops.validate` as `igb_probe()` calls it ("The NVM Checksum
    /// Is Not Valid"); I210/I211 without flash have no checksum.
    pub async fn validate_nvm_checksum<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        let r = self.nvm.validate_checksum(&hw, &mut self.sem).await;
        if r.is_err() {
            log!(hal, Error, "The NVM Checksum Is Not Valid");
        }
        r
    }

    /// Read NVM words (`hw->nvm.ops.read`).
    pub async fn read_nvm<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        offset: u16,
        data: &mut [u16],
    ) -> Result<()> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        self.nvm.read(&hw, &mut self.sem, offset, data).await
    }

    /// Read a PHY register (`igb_read_phy_reg()`).
    pub async fn read_phy<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        offset: u32,
    ) -> Result<u16> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        self.phy.read_reg(&hw, &mut self.sem, offset).await
    }

    /// Write a PHY register (`igb_write_phy_reg()`).
    pub async fn write_phy<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        offset: u32,
        data: u16,
    ) -> Result<()> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        self.phy.write_reg(&hw, &mut self.sem, offset, data).await
    }

    // ------------------------------------------------------------------
    // Hardware control (firmware handshake)
    // ------------------------------------------------------------------

    /// `igb_get_hw_control()`: `CTRL_EXT.DRV_LOAD`, telling firmware the
    /// driver has taken over.
    pub fn get_hw_control(&self) {
        self.regs.modify(CTRL_EXT, |c| c.with(CtrlExt::DRV_LOAD, 1));
    }

    /// `igb_release_hw_control()`.
    pub fn release_hw_control(&self) {
        self.regs.modify(CTRL_EXT, |c| c.without(CtrlExt::DRV_LOAD));
    }

    // ------------------------------------------------------------------
    // Rings
    // ------------------------------------------------------------------

    /// `igb_configure()` for one queue pair: hardware control, receive
    /// mode, `TCTL`, RSS, `RCTL`, the Tx ring (after disabling and
    /// settling), the default MAC filter and the Rx ring. The caller then
    /// posts Rx buffers (`refill` + `ring_doorbell`) and calls
    /// [`up`](Self::up). Several queues: call the building blocks in the
    /// same order ([`setup_tctl`](Self::setup_tctl), [`setup_mrqc`](Self::setup_mrqc),
    /// [`setup_rctl`](Self::setup_rctl), [`disable_tx_queues`](Self::disable_tx_queues),
    /// [`configure_tx_ring`](Self::configure_tx_ring) and
    /// [`configure_rx_ring`](Self::configure_rx_ring) per ring).
    pub async fn configure<H: Hal + ?Sized, D: hw::DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxQueue<M, D>,
        rx: &mut RxQueue<M, D>,
        mode: RxMode<'_>,
    ) -> Result<()> {
        // The rings' descriptors, zeroed by `TxQueue::new`/`RxQueue::new`,
        // are visible before the first register write (linux: wr32() is
        // writel(), whose wmb() orders the coherent memset of
        // igb_setup_{tx,rx}_resources() before it).
        hal.fence(Fence::DmaWrite);
        self.get_hw_control();
        self.set_rx_mode(hal, mode)?;
        // igb_setup_tx_mode() (I210 Qav), igb_restore_vlan(): gaps.
        self.setup_tctl(hal);
        self.setup_mrqc();
        self.setup_rctl(hal);
        self.disable_tx_queues(hal, core::iter::once(tx.index()))
            .await;
        self.configure_tx_ring(hal, tx);
        // igb_configure_rx(): the PF default MAC filter, then each ring.
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        self.mac.rar_set_pool(&hw, &self.mac.addr, 0, Some(0))?;
        self.configure_rx_ring(hal, rx)?;
        // igb_rx_fifo_flush_82575(): 82575 only, a gap.
        Ok(())
    }

    /// `igb_setup_tctl()`: disable queue 0 ("enabled by default on 82575
    /// and 82576"), then `TCTL` with `PSP`, `RTLC`, the collision
    /// threshold and distance, and `EN`.
    pub fn setup_tctl<H: Sleep + Diag + ?Sized>(&self, hal: &H) {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        hw.write(txdctl(0), Txdctl(0));
        let tctl = hw
            .read(TCTL)
            .with(Tctl::CT, regs::val::COLLISION_THRESHOLD)
            .with(Tctl::PSP, 1)
            .with(Tctl::RTLC, 1);
        Mac::config_collision_dist(&hw);
        let tctl = tctl
            .with(Tctl::COLD, regs::val::COLLISION_DISTANCE)
            .with(Tctl::EN, 1);
        hw.write(TCTL, tctl);
    }

    /// `igb_setup_mrqc()` without VFs: the RSS key, the default
    /// indirection table over `rss_queues`, `RXCSUM.PCSD` (and `CRCOFL` on
    /// 82576+), and `MRQC` in RSS mode ("so that an RSS hash is calculated
    /// per packet even if we are only using one queue").
    pub fn setup_mrqc(&self) {
        let table = rss::default_indir_table(self.cfg.rss_queues.max(1));
        rss::setup_mrqc(
            &self.regs,
            self.board.mac,
            &self.cfg.rss_key,
            &table,
            self.cfg.rss_udp.0,
            self.cfg.rss_udp.1,
        );
    }

    /// `igb_setup_rctl()`: `RCTL` with `EN`, `BAM`, the multicast offset,
    /// `SECRC`, `LPE`; queue 0 disabled "to prevent tail write w/o
    /// re-config"; `SBP`/`PMCF` for `rx_all`.
    pub fn setup_rctl<H: Sleep + Diag + ?Sized>(&self, hal: &H) {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        let mut rctl = hw
            .read(RCTL)
            .with(Rctl::MO, self.mac.mc_filter_type)
            .with(Rctl::LBM, 0)
            .with(Rctl::EN, 1)
            .with(Rctl::BAM, 1)
            .with(Rctl::RDMTS, 0)
            // enable stripping of CRC; newer features require that the HW
            // strips the CRC.
            .with(Rctl::SECRC, 1)
            // disable store bad packets and clear size bits.
            .without(Rctl::SBP)
            .with(Rctl::BSIZE, 0)
            // enable LPE to allow for reception of jumbo frames
            .with(Rctl::LPE, 1);
        hw.write(rxdctl(0), Rxdctl(0));
        if self.cfg.rx_all {
            rctl = rctl
                .with(Rctl::SBP, 1)
                .with(Rctl::BAM, 1)
                .with(Rctl::PMCF, 1)
                .without(Rctl::DPF)
                .without(Rctl::CFIEN);
        }
        hw.write(RCTL, rctl);
    }

    /// `igb_configure_tx()`'s first half: disable the given queues, flush,
    /// and let in-flight descriptor fetches settle.
    pub async fn disable_tx_queues<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        queues: impl Iterator<Item = u8>,
    ) {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        for q in queues {
            hw.write(txdctl(usize::from(q)), Txdctl(0));
        }
        hw.flush();
        hw.sleep(self.cfg.timeouts.queue_disable_settle).await;
    }

    /// `igb_configure_tx_ring()`: base, length, head and tail, the
    /// prefetch/host/write-back thresholds and `QUEUE_ENABLE`. Resets the
    /// queue's software state and sets its limits.
    pub fn configure_tx_ring<H: Hal + ?Sized, D: hw::DmaBuffer>(
        &self,
        hal: &H,
        tx: &mut TxQueue<M, D>,
    ) {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        let n = usize::from(tx.index());
        // Zero the descriptors and order them before the ring is handed
        // over (linux: the memset of igb_setup_tx_resources(), ordered by
        // the writel() of the first wr32()).
        tx.reset();
        hal.fence(Fence::DmaWrite);
        let base = tx.bus_addr().0;
        hw.write(tdlen(n), tx.len_bytes());
        hw.write(tdbal(n), base as u32);
        hw.write(tdbah(n), (base >> 32) as u32);
        hw.write(tdh(n), 0);
        hw.write(tdt(n), 0);
        tx.set_limits(self.tx_limits(tx.index()));
        let msix = self.cfg.int_mode == IntMode::MsiX;
        let mac = self.board.mac;
        let v = Txdctl(0)
            .with(Txdctl::PTHRESH, tx_pthresh(mac))
            .with(Txdctl::HTHRESH, TX_HTHRESH)
            .with(Txdctl::WTHRESH, tx_wthresh(mac, msix))
            .with(Txdctl::QUEUE_ENABLE, 1);
        hw.write(txdctl(n), v);
    }

    /// `igb_configure_rx_ring()` + `igb_setup_srrctl()` + `igb_set_vmolr()`:
    /// disable the queue, base, length, head and tail, `SRRCTL` (one
    /// advanced buffer of `rx_buffer_len`, timestamps on 82580+, drop
    /// enable with several queues and no Rx pause), the PF pool's `VMOLR`,
    /// thresholds and `QUEUE_ENABLE`. Resets the queue's software state
    /// and sets its options.
    pub fn configure_rx_ring<H: Hal + ?Sized, D: hw::DmaBuffer>(
        &self,
        hal: &H,
        rx: &mut RxQueue<M, D>,
    ) -> Result<()> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        let n = usize::from(rx.index());
        let mac = self.board.mac;
        let bsize = rx::bsizepkt(self.cfg.rx_buffer_len)
            .ok_or(Invalid::RxBufferSize(self.cfg.rx_buffer_len))?;
        rx.set_options(self.rx_options())?;
        // Zero the descriptors (so no stale DD is read back) and order
        // them before any register write (linux: igb_configure_rx_ring()
        // clears the first descriptor's write-back length before the
        // RXDCTL wr32(), whose writel() orders it).
        rx.reset();
        hal.fence(Fence::DmaWrite);
        // disable the queue
        hw.write(rxdctl(n), Rxdctl(0));
        let base = rx.bus_addr().0;
        hw.write(rdbal(n), base as u32);
        hw.write(rdbah(n), (base >> 32) as u32);
        hw.write(rdlen(n), rx.len_bytes());
        hw.write(rdh(n), 0);
        hw.write(rdt(n), 0);
        // igb_setup_srrctl()
        let mut s = Srrctl(0)
            .with(Srrctl::BSIZEHDR, rx::HDR_LEN >> 6)
            .with(Srrctl::BSIZEPKT, bsize)
            .with(Srrctl::DESCTYPE, Srrctl::DESCTYPE_ADV_ONEBUF);
        if mac >= MacType::I82580 {
            s = s.with(Srrctl::TIMESTAMP, 1);
        }
        if !self.mac.fc.current.rx_pause() && self.cfg.rss_queues > 1 {
            s = s.with(Srrctl::DROP_EN, 1);
        }
        hw.write(srrctl(n), s);
        // igb_set_vmolr(adapter, reg_idx & 0x7, true): 82576 and newer.
        if mac >= MacType::I82576 {
            let pool = n & 0x7;
            hw.modify(vmolr(pool), |v| {
                let mut v = v
                    .with(Vmolr::AUPE, 1)
                    .without(Vmolr::BAM)
                    .without(Vmolr::RSSE);
                if self.cfg.rss_queues > 1 && pool == 0 {
                    v = v.with(Vmolr::RSSE, 1);
                }
                if pool == 0 {
                    v = v.with(Vmolr::BAM, 1);
                }
                v
            });
        }
        let msix = self.cfg.int_mode == IntMode::MsiX;
        let v = Rxdctl(0)
            .with(Rxdctl::PTHRESH, rx_pthresh(mac))
            .with(Rxdctl::HTHRESH, RX_HTHRESH)
            .with(Rxdctl::WTHRESH, rx_wthresh(mac, msix))
            .with(Rxdctl::QUEUE_ENABLE, 1);
        hw.write(rxdctl(n), v);
        Ok(())
    }

    /// `igb_set_rx_mode()` + `igb_vlan_mode()` without VFs: promiscuous and
    /// all-multicast bits, the MTA, the spare RARs (unicast promiscuous
    /// when they run out), VLAN filtering on unless promiscuous or
    /// `rx_all`, `RLPML`, the PF pool's `VMOLR`/UTA on 82576-I350, and
    /// tag stripping.
    pub fn set_rx_mode<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        mode: RxMode<'_>,
    ) -> Result<()> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        let mac_type = self.board.mac;
        let mut rctl = Rctl(0);
        let mut vmolr_bits = Vmolr(0);
        if mode.promiscuous {
            rctl = rctl.with(Rctl::UPE, 1).with(Rctl::MPE, 1);
            vmolr_bits = vmolr_bits.with(Vmolr::MPME, 1);
            // enable use of UTA filter to force packets to default pool
            if mac_type == MacType::I82576 {
                vmolr_bits = vmolr_bits.with(Vmolr::ROPE, 1);
            }
        } else if mode.all_multicast {
            rctl = rctl.with(Rctl::MPE, 1);
            vmolr_bits = vmolr_bits.with(Vmolr::MPME, 1);
        } else {
            self.mac.update_mc_addr_list(&hw, mode.multicast);
            if !mode.multicast.is_empty() {
                vmolr_bits = vmolr_bits.with(Vmolr::ROMPE, 1);
            }
        }
        // igb_uc_sync(): secondary addresses from RAR[1] up; leftovers
        // cleared. Insufficient space -> unicast promiscuous.
        let spare = self.mac.rar_entry_count - 1;
        if mode.unicast.len() > spare {
            rctl = rctl.with(Rctl::UPE, 1);
            vmolr_bits = vmolr_bits.with(Vmolr::ROPE, 1);
        } else {
            for (i, a) in mode.unicast.iter().enumerate() {
                self.mac.rar_set_pool(&hw, a, i + 1, Some(0))?;
            }
            for i in mode.unicast.len() + 1..self.mac.rar_entry_count {
                hw.write(ral(i), 0);
                hw.write(rah(i), Rah(0));
            }
            hw.flush();
        }
        // enable VLAN filtering by default; disable it for modes that
        // require it (igb_vlan_promisc_enable() succeeding is modelled as
        // clearing VFE).
        if !(mode.promiscuous || self.cfg.rx_all) {
            rctl = rctl.with(Rctl::VFE, 1);
        }
        let keep = hw
            .read(RCTL)
            .without(Rctl::UPE)
            .without(Rctl::MPE)
            .without(Rctl::VFE);
        hw.write(RCTL, Rctl(rctl.0 | keep.0));
        let max_frame = self.cfg.max_frame_size();
        let rlpml = if max_frame <= MAX_FRAME_BUILD_SKB {
            MAX_FRAME_BUILD_SKB
        } else {
            regs::val::MAX_JUMBO_FRAME_SIZE
        };
        hw.write(RLPML, rlpml);
        if (MacType::I82576..=MacType::I350).contains(&mac_type) {
            self.mac.set_uta(&hw, vmolr_bits.is_set(Vmolr::ROPE));
            hw.modify(vmolr(0), |v| {
                let keep = v
                    .without(Vmolr::ROPE)
                    .without(Vmolr::MPME)
                    .without(Vmolr::ROMPE);
                Vmolr(keep.0 | vmolr_bits.0)
                    .with(Vmolr::RLPML, rlpml)
                    .with(Vmolr::LPE, 1)
            });
        }
        // igb_vlan_mode(): CTRL.VME, and the PF pool's STRVLAN on 82576+.
        hw.modify(CTRL, |c| c.with(Ctrl::VME, u32::from(mode.vlan_strip)));
        if mac_type >= MacType::I82576 {
            let reg = if mac_type == MacType::I350 {
                regs::dvmolr(0)
            } else {
                vmolr(0)
            };
            hw.modify(reg, |v| v.with(Vmolr::STRVLAN, u32::from(mode.vlan_strip)));
        }
        Ok(())
    }

    /// `igb_vlan_rx_add_vid()` / `igb_vlan_rx_kill_vid()` without VFs: set
    /// or clear a VLAN id in the filter table (`igb_vfta_set()`).
    pub fn set_vlan_filter<H: Sleep + Diag + ?Sized>(&self, hal: &H, vid: u16, on: bool) {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        let (index, _) = crate::mac::vfta_index(vid);
        let shadow = hw.read(vfta(index));
        let _ = self.mac.vfta_set(&hw, shadow, vid, on);
    }

    // ------------------------------------------------------------------
    // Up / down
    // ------------------------------------------------------------------

    /// `igb_up()` after `igb_configure()`: the MSI-X layout (or vector 0
    /// for queue pair 0), the queue vector's `EITR`, clear pending causes,
    /// enable interrupts, and ask the watchdog to look at the link.
    pub fn up<H: Diag + ?Sized>(&mut self, hal: &H) {
        if self.cfg.int_mode == IntMode::MsiX {
            self.configure_msix();
            self.assign_vector(1, Some(0), Some(0));
        } else {
            self.eims_enable_mask = 0;
            self.assign_vector(0, Some(0), Some(0));
        }
        // Clear any pending interrupts.
        let _ = self.regs.read(regs::TSICR);
        let _ = self.regs.read(ICR);
        self.irq_enable();
        self.mac.get_link_status = true;
        lifecycle::enter(hal, &mut self.state, State::Up);
    }

    /// `igb_down()` up to the reset: stop Rx and Tx, wait for them,
    /// mask interrupts, forget the link. Linux then calls `igb_reset()`;
    /// the caller does ([`reset`](Self::reset)) and resets its queues
    /// (`TxQueue::reset`, `RxQueue::reset`).
    pub async fn down<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
        // disable receives in the hardware
        hw.modify(RCTL, |r| r.without(Rctl::EN));
        // disable transmits in the hardware
        hw.modify(TCTL, |t| t.without(Tctl::EN));
        // flush both disables and wait for them to finish
        hw.flush();
        hw.sleep(self.cfg.timeouts.queue_disable_settle).await;
        self.irq_disable();
        self.link = LinkState::default();
        lifecycle::enter(hal, &mut self.state, State::Down);
    }

    // ------------------------------------------------------------------
    // Interrupts
    // ------------------------------------------------------------------

    /// `igb_configure_msix()`'s "other causes" vector: on the 82575
    /// `MSIXBM(0) = EIMS_OTHER` with `CTRL_EXT.PBA_CLR|EIAME|IRCA`; on the
    /// rest `GPIE` in MSI-X mode ("Turn on MSI-X capability first, or our
    /// settings won't stick") and `IVAR_MISC` pointing at vector 0.
    /// Queue vectors follow with [`assign_vector`](Self::assign_vector).
    pub fn configure_msix(&mut self) {
        let scheme = self.board.mac.ivar_scheme();
        match scheme {
            IvarScheme::Msixbm => {
                self.regs.modify(CTRL_EXT, |c| {
                    c.with(CtrlExt::PBA_CLR, 1)
                        .with(CtrlExt::EIAME, 1)
                        .with(CtrlExt::IRCA, 1)
                });
                self.regs
                    .write(irq::msixbm_reg(irq::OTHER_VECTOR), eicr::OTHER);
            }
            IvarScheme::ColumnMajor | IvarScheme::RowMajor => {
                self.regs.write(
                    GPIE,
                    Gpie(0)
                        .with(Gpie::MSIX_MODE, 1)
                        .with(Gpie::PBA, 1)
                        .with(Gpie::EIAME, 1)
                        .with(Gpie::NSICR, 1),
                );
                self.regs
                    .write(IVAR_MISC, u32::from(irq::OTHER_VECTOR | IVAR_VALID) << 8);
            }
        }
        self.eims_enable_mask = irq::eims_other(scheme);
    }

    /// `igb_assign_vector()`: route `rx`/`tx` hardware queues to MSI-X
    /// `vector` (`IVAR`, or `MSIXBM` on the 82575 where vector 0 without
    /// MSI-X also takes the other causes), add its bit to the enable mask,
    /// and program its `EITR`. Returns the vector's `EIMS` value.
    pub fn assign_vector(&mut self, vector: u8, rx: Option<u8>, tx: Option<u8>) -> u32 {
        let scheme = self.board.mac.ivar_scheme();
        let msix = self.cfg.int_mode == IntMode::MsiX;
        if scheme == IvarScheme::Msixbm {
            let bm = irq::msixbm_value(rx, tx, !msix && vector == 0);
            self.regs.write(irq::msixbm_reg(vector), bm);
        } else {
            for (q, is_tx) in [(rx, false), (tx, true)] {
                if let Some(q) = q
                    && let Some(e) = irq::ivar_entry(scheme, q, is_tx)
                {
                    irq::write_ivar(&self.regs, e, vector);
                }
            }
        }
        let eims = irq::eims_value(scheme, vector, rx, tx);
        if msix {
            self.eims_enable_mask |= eims;
        }
        // igb_write_itr() on the vector's first interrupt; written now.
        self.regs.write(
            eitr(usize::from(vector)),
            irq::eitr_value(self.board.mac, self.itr_val),
        );
        eims
    }

    /// `igb_irq_enable()`.
    pub fn irq_enable(&self) {
        if self.cfg.int_mode == IntMode::MsiX {
            let ims = Icr(0)
                .with(Icr::LSC, 1)
                .with(Icr::DOUTSYNC, 1)
                .with(Icr::DRSTA, 1);
            let m = self.eims_enable_mask;
            self.regs.modify(EIAC, |v| v | m);
            self.regs.modify(EIAM, |v| v | m);
            self.regs.write(EIMS, m);
            self.regs.write(IMS, ims);
        } else {
            let v = Icr(Icr::ENABLE_MASK.0).with(Icr::DRSTA, 1);
            self.regs.write(IMS, v);
            self.regs.write(IAM, v);
        }
    }

    /// `igb_irq_disable()`: only clear what was set ("the VFs are also
    /// mapped into these registers").
    pub fn irq_disable(&self) {
        if self.cfg.int_mode == IntMode::MsiX {
            let m = self.eims_enable_mask;
            self.regs.modify(EIAM, |v| v & !m);
            self.regs.write(EIMC, m);
            self.regs.modify(EIAC, |v| v & !m);
        }
        self.regs.write(IAM, Icr(0));
        self.regs.write(IMC, Icr(u32::MAX));
        let _ = self.regs.read(STATUS);
    }

    /// The interrupt context's handle: a register handle plus the
    /// interrupt mode and "other causes" bit fixed at attach. Its
    /// [`take_irq`](IrqHandle::take_irq) reads and acknowledges `ICR`
    /// without this controller; apply the result with
    /// [`on_irq`](Self::on_irq).
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle::new(
            self.regs.clone(),
            self.cfg.int_mode,
            irq::eims_other(self.board.mac.ivar_scheme()),
        )
    }

    /// Apply what [`IrqHandle::take_irq`] found (`igb_intr()` /
    /// `igb_msix_other()` after the read): a link change sets
    /// `get_link_status` so the next [`watchdog`](Self::watchdog) looks;
    /// the caller runs the watchdog now when this returns true.
    /// `reset_required` (`DRSTA`) asks for down, reset, configure, up.
    pub fn on_irq(&mut self, ev: IrqEvents) -> bool {
        if ev.link_change {
            self.mac.get_link_status = true;
        }
        ev.link_change
    }

    /// `igb_set_itr()`/`igb_update_ring_itr()` + `igb_write_itr()` for the
    /// queue vector at `vector`: feed this poll's traffic to the
    /// moderation algorithm and program the result. With
    /// `itr_setting` 1 or 3 only.
    pub fn update_itr(&mut self, vector: u8, rx: (u32, u32), tx: (u32, u32)) {
        if !matches!(self.cfg.itr_setting, 1 | 3) {
            return;
        }
        let link_1000 = self.link.speed == Some(Speed::M1000);
        let conservative = self.cfg.itr_setting == 3;
        if let Some(v) = irq::update_ring_itr(link_1000, rx.0, rx.1, tx.0, tx.1, conservative)
            && v != self.itr_val
        {
            self.itr_val = v;
            self.regs.write(
                eitr(usize::from(vector)),
                irq::eitr_value(self.board.mac, v),
            );
        }
    }

    /// `igb_watchdog_task()`'s "Cause software interrupt to ensure Rx ring
    /// is cleaned": `EICS` with every queue vector, or `ICS.RXDMT0`.
    pub fn poke_rx(&self) {
        if self.cfg.int_mode == IntMode::MsiX {
            let other = irq::eims_other(self.board.mac.ivar_scheme());
            self.regs.write(EICS, self.eims_enable_mask & !other);
        } else {
            self.regs.write(ICS, Icr(0).with(Icr::RXDMT0, 1));
        }
    }

    // ------------------------------------------------------------------
    // Link
    // ------------------------------------------------------------------

    /// `igb_has_link()` → `igb_check_for_link_82575()` →
    /// `igb_check_for_copper_link()`: when an interrupt (or `up`) set
    /// `get_link_status`, read the PHY; on link, record downshift, set the
    /// collision distance and resolve flow control.
    pub async fn has_link<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<bool> {
        let Self {
            regs,
            cfg,
            mac,
            phy,
            sem,
            ..
        } = self;
        let hw = Self::hw(regs, &cfg.timeouts, hal);
        if !mac.get_link_status {
            return Ok(true);
        }
        if hw.is_gone() {
            return Err(Error::Gone);
        }
        if !phy.has_link(&hw, sem, 1, Duration::ZERO).await? {
            return Ok(false);
        }
        mac.get_link_status = false;
        // Check if there was DownShift, must be checked immediately after
        // link-up.
        phy.check_downshift(&hw, sem).await?;
        // If we are forcing speed/duplex, then we simply return since we
        // have already determined whether we have link or not.
        if !mac.autoneg {
            return Ok(true);
        }
        Mac::config_collision_dist(&hw);
        let r = Self::config_fc_after_link_up(&hw, mac, phy, sem).await;
        hw::ignore(hal, crate::error::Wait::MdicReady, r);
        Ok(true)
    }

    /// The link half of `igb_watchdog_task()`, as a step the caller
    /// schedules: detect transitions; on link up read speed and duplex,
    /// note SmartSpeed downgrades and set the Tx timeout factor. Returns
    /// what changed and when to run again.
    ///
    /// Linux's task sleeps up to 2 s at gigabit for the partner's receiver
    /// (`PHY_1000T_STATUS.REMOTE_RX_STATUS`, only logged when it never
    /// comes). Here that wait is not held across the call: the link-up is
    /// reported as [`LinkEvent::NoChange`] with a deadline
    /// [`Timeouts::remote_rx`]`.poll` away until the partner is ready or
    /// the bound passes, then as [`LinkEvent::Up`]. Otherwise the next
    /// deadline is [`Timeouts::watchdog`] (2 s); an LSC interrupt
    /// ([`on_irq`](Self::on_irq) returning true) means "now".
    pub async fn watchdog<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<(LinkEvent, Instant)> {
        let t = self.cfg.timeouts;
        let link = self.has_link(hal).await?;
        let now = hal.now();
        let later = |d: Duration| now.saturating_add(d);
        if link && !self.link.up {
            let hw = Self::hw(&self.regs, &self.cfg.timeouts, hal);
            let (speed, duplex) = self.mac.get_speed_and_duplex(&hw);
            if speed == Speed::M1000 {
                // wait for Remote receiver status OK
                let since = *self.remote_rx_since.get_or_insert(now);
                match self
                    .phy
                    .read_reg(&hw, &mut self.sem, pr::STATUS_1000T)
                    .await
                {
                    Ok(d) if d & mii::SR_1000T_REMOTE_RX_STATUS == 0 => {
                        if now.since(since) < t.remote_rx.limit {
                            return Ok((LinkEvent::NoChange, later(t.remote_rx.poll)));
                        }
                        log!(hal, Error, "exceed max 2 second");
                    }
                    Ok(_) => {}
                    Err(Error::Gone) => return Err(Error::Gone),
                    Err(e) => log!(hal, Error, "read 1000Base-T Status Reg: {e}"),
                }
            }
            self.remote_rx_since = None;
            // The flow-control bits Linux reads for the message; a CTRL of
            // all ones (bit 1 is reserved) is a device that left after the
            // link check, not a link that came up.
            let ctrl = hw.read(CTRL);
            if ctrl.0 == u32::MAX {
                return Err(Error::Gone);
            }
            log!(
                hal,
                Info,
                "NIC Link is Up {} Mbps {} Duplex, Flow Control: {}",
                speed.mbps(),
                if duplex == Duplex::Full {
                    "Full"
                } else {
                    "Half"
                },
                match (ctrl.is_set(Ctrl::RFCE), ctrl.is_set(Ctrl::TFCE)) {
                    (true, true) => "RX/TX",
                    (true, false) => "RX",
                    (false, true) => "TX",
                    (false, false) => "None",
                }
            );
            if self.phy.speed_downgraded {
                log!(hal, Warn, "Link Speed was downgraded by SmartSpeed");
            }
            self.tx_timeout_factor = if speed == Speed::M10 { 14 } else { 1 };
            self.link = LinkState {
                up: true,
                speed: Some(speed),
                duplex: Some(duplex),
                downgraded: self.phy.speed_downgraded,
            };
            return Ok((LinkEvent::Up { speed, duplex }, later(t.watchdog)));
        }
        self.remote_rx_since = None;
        if !link && self.link.up {
            log!(hal, Info, "NIC Link is Down");
            self.link = LinkState::default();
            return Ok((LinkEvent::Down, later(t.watchdog)));
        }
        Ok((LinkEvent::NoChange, later(t.watchdog)))
    }

    // ------------------------------------------------------------------
    // Power
    // ------------------------------------------------------------------

    /// `igb_power_up_link()`: PHY hardware reset, clear `BMCR.PDOWN`, and
    /// set the link up again (`igb_setup_link()`).
    pub async fn power_up_link<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let Self {
            regs,
            cfg,
            mac,
            phy,
            nvm,
            sem,
            ..
        } = self;
        let hw = Self::hw(regs, &cfg.timeouts, hal);
        phy.hw_reset(&hw, sem).await?;
        phy.power_up(&hw, sem).await?;
        Self::setup_link(&hw, mac, phy, nvm, sem).await
    }

    /// `igb_power_down_phy_copper_82575()`: power the PHY down unless
    /// manageability pass-through or a firmware reset block needs it.
    pub async fn power_down_link<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let Self {
            regs,
            cfg,
            phy,
            sem,
            ..
        } = self;
        let hw = Self::hw(regs, &cfg.timeouts, hal);
        if !(Self::mng_pass_thru(&hw) || Phy::reset_blocked(&hw)) {
            phy.power_down(&hw, sem).await?;
        }
        Ok(())
    }

    /// `igb_enable_mng_pass_thru()`: firmware receives TCO traffic in a
    /// pass-through mode.
    fn mng_pass_thru<H: Sleep + Diag + ?Sized>(hw: &Hw<'_, H, M>) -> bool {
        let manc = hw.read(regs::MANC);
        if !manc.is_set(regs::Manc::RCV_TCO_EN) {
            return false;
        }
        // FWSM.MODE == E1000_MNG_IAMT_MODE (0x3) with SMBus off is
        // pass-through; firmware with ASF is too.
        let mode = hw.read(FWSM).get(regs::Fwsm::MODE);
        mode == 0x3 || (manc.is_set(regs::Manc::SMBUS_EN) && !manc.is_set(regs::Manc::ASF_EN))
    }

    /// The register half of `igb_update_stats()` (only with a link, as
    /// Linux): per-queue `RQDPC` (cleared by writing 0 on I210/I211, where
    /// it does not clear on read) and the clear-on-read counters,
    /// accumulated into [`stats`](Self::stats). `RXERRC`/`TNCRS` are read
    /// only when `CTRL_EXT.LINK_MODE` is the internal PHY (`TNCRS` not on
    /// I210/I211), the OS2BMC counters only when `MANC.EN_BMC2OS` is set.
    /// The derived interface counters are [`HwStats::net`].
    ///
    /// [`Error::Gone`] (and the counters untouched) if `STATUS` reads all
    /// ones before or after the reads: a counter block read while the
    /// device left is all ones, and adding it would corrupt every total
    /// (Linux's `pci_channel_offline()` check).
    // linux: igb_update_stats()
    pub fn update_stats(&mut self) -> Result<()> {
        use crate::stats::{BMC2OS, COPPER, TAIL, TNCRS, UPDATE};
        let gone = || self.regs.read(STATUS).0 == u32::MAX;
        if !self.link.up {
            return Ok(());
        }
        if gone() {
            return Err(Error::Gone);
        }
        let mac = self.board.mac;
        let read = |o| self.regs.read32(o);
        let mut s = self.stats;
        for i in 0..usize::from(self.cfg.rss_queues.max(1)) {
            let d = self.regs.read(regs::rqdpc(i));
            if mac.at_least(MacType::I210) {
                self.regs.write(regs::rqdpc(i), 0);
            }
            s.rqdpc += u64::from(d);
        }
        s.accumulate(UPDATE, read);
        // "read internal phy specific stats"
        let ctrl_ext = self.regs.read(CTRL_EXT);
        if ctrl_ext.get(CtrlExt::LINK_MODE) == CtrlExt::LINK_MODE_GMII {
            s.accumulate(COPPER, read);
            // "this stat has invalid values on i210/i211"
            if !matches!(mac, MacType::I210 | MacType::I211) {
                s.accumulate(TNCRS, read);
            }
        }
        s.accumulate(TAIL, read);
        if self.regs.read(regs::MANC).is_set(regs::Manc::EN_BMC2OS) {
            s.accumulate(BMC2OS, read);
        }
        if gone() {
            return Err(Error::Gone);
        }
        self.stats = s;
        Ok(())
    }

    /// `STATUS`, for callers that want a liveness check (`ICR` cannot be
    /// read without side effects).
    #[must_use]
    pub fn status(&self) -> regs::Status {
        self.regs.read(STATUS)
    }

    /// Mark the controller failed (the caller saw a Tx hang or `DRSTA`);
    /// the next step is [`reset`](Self::reset).
    pub fn mark_failed<H: Diag + ?Sized>(&mut self, hal: &H) {
        lifecycle::enter(hal, &mut self.state, State::Failed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_defaults_match_igb_sw_init() {
        let id = hw::PciId::new(quirks::VENDOR_INTEL, quirks::dev_id::I82576);
        let c = Config::for_pci(PciKey::new(id)).unwrap();
        assert_eq!(c.max_frame_size(), 1526);
        assert_eq!(c.itr_setting, 3);
        assert_eq!(c.int_mode, IntMode::MsiX);
        assert_eq!(c.rx_buffer_len, 2048);
        assert_eq!(c.board.mac, MacType::I82576);
        assert!(Config::for_pci(PciKey::new(hw::PciId::new(0x1b36, 0x10))).is_none());
    }

    #[test]
    fn thresholds_match_igb_h() {
        assert_eq!(
            (rx_pthresh(MacType::I82576), tx_pthresh(MacType::I354)),
            (8, 20)
        );
        assert_eq!(rx_wthresh(MacType::I82576, true), 1);
        assert_eq!(rx_wthresh(MacType::I82576, false), 4);
        assert_eq!(tx_wthresh(MacType::I350, true), 16);
    }
}
