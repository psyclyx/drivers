//! The control path: attach, reset, configuration, link, interrupts,
//! statistics (Linux `ixgbe_main.c`: `ixgbe_probe()`, `ixgbe_reset()`,
//! `ixgbe_configure()`, `ixgbe_configure_pb()`, `ixgbe_set_rx_mode()`,
//! `ixgbe_configure_tx()`, `ixgbe_setup_mtqc()`, `ixgbe_configure_tx_ring()`,
//! `ixgbe_configure_rx()`, `ixgbe_setup_rdrxctl()`, `ixgbe_set_rx_buffer_len()`,
//! `ixgbe_configure_rx_ring()`, `ixgbe_configure_srrctl()`, `ixgbe_up_complete()`,
//! `ixgbe_down()`, `ixgbe_setup_gpie()`, `ixgbe_configure_msix()`,
//! `ixgbe_service_task()` and its subtasks, `ixgbe_update_stats()`;
//! `ixgbe_common.c`: `ixgbe_init_hw_generic()`, `ixgbe_start_hw_generic()`,
//! `ixgbe_start_hw_gen2()`, `ixgbe_stop_adapter_generic()`,
//! `ixgbe_disable_pcie_primary()`, `ixgbe_clear_tx_pending()`,
//! `ixgbe_set_rxpba_generic()`; `ixgbe_82599.c`, `ixgbe_x540.c`,
//! `ixgbe_x550.c`: `ixgbe_reset_hw_82599()`, `ixgbe_reset_hw_X540()`,
//! `ixgbe_reset_hw_X550em()`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `ixgbe_probe()` up to `get_invariants` (register reads only) |
//! | [`Controller::reset`] | `ixgbe_reset()`: `init_hw` (`reset_hw` per MAC + `start_hw`) and the default MAC filter |
//! | [`Controller::validate_nvm_checksum`] / [`Controller::read_mac_addr`] | `eeprom.ops.validate_checksum` / the `perm_addr` checks of `ixgbe_probe()` |
//! | [`Controller::configure`] | `ixgbe_configure()` for one queue pair |
//! | [`Controller::up`] / [`Controller::down`] | `ixgbe_up_complete()` / `ixgbe_down()` without the reset |
//! | [`Controller::watchdog`] | `ixgbe_service_task()`: SFP detection and link configuration, link update |
//! | [`Controller::irq_handle`] → [`IrqHandle::take_irq`], then [`Controller::on_irq`] | `ixgbe_intr()` / `ixgbe_msix_other()` / `ixgbe_check_lsc()` |
//! | [`Controller::update_stats`] | `ixgbe_update_stats()` |
//!
//! Every `async fn` yields only through `Sleep::sleep`, inside a
//! labelled `hw::wait` or a loop counted by a `Bound`; every bound and
//! fixed delay is in [`Timeouts`]. Nothing sleeps on behalf of a timer:
//! the watchdog returns its next deadline.

use core::time::Duration;

use eth::Speed;
use hw::time::{ms, s, us};
use hw::{Bound, Diag, Fence, Hal, Instant, Mmio, PciKey, Sleep, lifecycle, log, wait};

use crate::ctx::Hw;
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::i2c::{I2c, I2cTiming};
use crate::irq::{
    self, Direction, EIAC_MSIX, ITR_20K, ITR_100K, IntMode, IrqEvents, IrqHandle, OTHER_EITR,
    eims_other_causes, eitr_value, ivar_entry, ivar_misc_entry, write_ivar,
};
use crate::link::{self, Autoc82599, LinkSpeeds, LinkStatus};
use crate::mac::{self, Mac};
use crate::mdio::Mdio;
use crate::nvm::{Nvm, word};
use crate::phy::{Phy, PhyType, run_init_sequence};
use crate::quirks::{self, BoardInfo, LinkKind, MacInfo, MacType, MediaType, Quirks};
use crate::regs::{
    self, AUTOC, AUTOC2, CTRL, CTRL_EXT, Ctrl, CtrlExt, DMATXCTL, EIAC, EICR, EIMC, EIMS, ESDP,
    FCTRL, Fctrl, GCR_EXT, GPIE, Gpie, HLREG0, Hlreg0, MHADD, MTQC, RDRXCTL, RFCTL, RSCDBU,
    RTTBCNRC, RTTDCS, RTTDQSEL, RXCTRL, Rdrxctl, Rxctrl, Rxdctl, SECRXCTRL, SECRXSTAT, STATUS,
    Srrctl, Status, Txdctl, VLNCTRL, Vlnctrl, eiam_ex, eicr, eimc_ex, eims_ex, eitr, psrtype,
    rdbah, rdbal, rdh, rdlen, rdt, rxdctl, rxpbsize, srrctl, tdbah, tdbal, tdh, tdlen, tdt, txdctl,
    val,
};
use crate::rss;
use crate::rx::{self, RxOptions, RxQueue};
use crate::sem::{Semaphore, gssr};
use crate::stats::{self, Stats};
use crate::tx::TxQueue;
use crate::wire::sfp::{SfpKind, SfpPolicy};

/// Every bounded wait and fixed delay of the control path, with Linux's
/// values, written as Linux's loop count times its per-iteration sleep.
/// Tests shorten them; kernels use [`Timeouts::LINUX`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `EERD.DONE`: `IXGBE_EERD_EEWR_ATTEMPTS` (100000) × `udelay(5)`.
    pub eerd_done: Bound,
    /// `SWSM.SMBI`/`SWESMBI`/`REGSMP`: 2000 × `usleep_range(50, 100)`.
    pub swsm: Bound,
    /// `SW_FW_SYNC` resource free: 200 × `usleep_range(5000, 10000)`.
    pub swfw_sync: Bound,
    /// After taking or releasing an X540+ resource: `usleep_range(5000, 6000)`.
    pub swfw_settle: Duration,
    /// `MSCA.MDI_COMMAND`: `IXGBE_MDIO_COMMAND_TIMEOUT` (100) × `udelay(10)`.
    pub mdi_command: Bound,
    /// `CTRL.GIO_DIS` to read set, then `STATUS.GIO` to clear:
    /// `IXGBE_PCI_PRIMARY_DISABLE_TIMEOUT` (800) × 100 µs each.
    pub gio: Bound,
    /// `CTRL.RST` to self-clear: 10 × `udelay(1)`.
    pub reset_done: Bound,
    /// After writing `CTRL.RST`: `usleep_range(1000, 1200)`.
    pub reset_assert: Duration,
    /// After stopping the queues in `ixgbe_stop_adapter_generic()`:
    /// `usleep_range(1000, 2000)`.
    pub stop_settle: Duration,
    /// `ixgbe_clear_tx_pending()`: the wait for a last completion
    /// (`usleep_range(3000, 6000)`).
    pub tx_pending_settle: Duration,
    /// `RXDCTL.ENABLE`: `IXGBE_MAX_RX_DESC_POLL` (10) × `usleep_range(1000, 2000)`.
    pub rx_queue_enable: Bound,
    /// `TXDCTL.ENABLE`: 10 × `usleep_range(1000, 2000)`.
    pub tx_queue_enable: Bound,
    /// `RXDCTL.ENABLE` clear on disable: 10 × `udelay(10)`.
    pub rx_queue_disable: Bound,
    /// `SECRXSTAT.SECRX_RDY`: `IXGBE_MAX_SECRX_POLL` (40) × `udelay(1000)`.
    pub sec_rx_ready: Bound,
    /// `ANLP1` autonegotiation state: 10 × `usleep_range(4000, 8000)`.
    pub an_state: Bound,
    /// `LINKS.KX_AN_COMP`: `IXGBE_AUTO_NEG_TIME` (45) × `msleep(100)`.
    pub kx_an_complete: Bound,
    /// After an `AUTOC` link setup: `msleep(50)` ("filter out noises").
    pub mac_link_settle: Duration,
    /// After the SFP init sequence: `eeprom.semaphore_delay` (10 ms).
    pub semaphore_delay: Duration,
    /// After enabling a multispeed module's laser: `msleep(100)`.
    pub laser_settle: Duration,
    /// `HICR.C`: `IXGBE_HI_COMMAND_TIMEOUT` (500) × `usleep_range(1000, 2000)`.
    pub host_if: Bound,
    /// The SFP I2C acknowledge: 10 × `udelay(1)`.
    pub i2c_ack: Bound,
    /// `SCL` to rise: `IXGBE_I2C_CLOCK_STRETCHING_TIMEOUT` (500) × 1 µs.
    pub i2c_clock: Bound,
    /// Between I2C attempts: `msleep(100)`.
    pub i2c_retry_pause: Duration,
    /// The I2C bit timings.
    pub i2c: I2cTiming,
    /// After disabling Rx queues in `ixgbe_down()`: `usleep_range(10000, 20000)`.
    pub down_settle: Duration,
    /// `IXGBE_TRY_LINK_TIMEOUT`: how long a pending link update keeps
    /// `LSC` masked (4 s).
    pub try_link: Duration,
    /// The service timer while a link update is pending: `HZ / 10`.
    pub service_fast: Duration,
    /// The service timer otherwise: `HZ * 2`.
    pub service: Duration,
    /// `IXGBE_SFP_POLL_JIFFIES`: between SFP identifications (2 s).
    pub sfp_poll: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        eerd_done: Bound::new(us(100_000 * 5), us(5)),
        swsm: Bound::new(us(2000 * 50), us(50)),
        swfw_sync: Bound::new(ms(200 * 5), ms(5)),
        swfw_settle: ms(5),
        mdi_command: Bound::new(us(100 * 10), us(10)),
        gio: Bound::new(us(800 * 100), us(100)),
        reset_done: Bound::new(us(10), us(1)),
        reset_assert: ms(1),
        stop_settle: ms(1),
        tx_pending_settle: ms(3),
        rx_queue_enable: Bound::new(ms(10), ms(1)),
        tx_queue_enable: Bound::new(ms(10), ms(1)),
        rx_queue_disable: Bound::new(us(100), us(10)),
        sec_rx_ready: Bound::new(ms(40), ms(1)),
        an_state: Bound::new(ms(40), ms(4)),
        kx_an_complete: Bound::new(ms(45 * 100), ms(100)),
        mac_link_settle: ms(50),
        semaphore_delay: ms(10),
        laser_settle: ms(100),
        host_if: Bound::new(ms(500), ms(1)),
        i2c_ack: Bound::new(us(10), us(1)),
        i2c_clock: Bound::new(us(500), us(1)),
        i2c_retry_pause: ms(100),
        i2c: I2cTiming::LINUX,
        down_settle: ms(10),
        try_link: s(4),
        service_fast: ms(100),
        service: s(2),
        sfp_poll: s(2),
    };
}

/// Retry counts Linux hard-codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `IXGBE_SFP_DETECT_RETRIES`: I2C attempts for the identifier byte
    /// while no module is known.
    pub sfp_detect: u32,
}

impl Retries {
    /// Linux's values.
    pub const LINUX: Self = Self { sfp_detect: 2 };
}

/// `ETH_DATA_LEN`.
pub const ETH_DATA_LEN: u32 = 1500;
/// `ETH_HLEN + ETH_FCS_LEN`.
pub const ETH_OVERHEAD: u32 = 14 + 4;
/// `ETH_FRAME_LEN + ETH_FCS_LEN`: the least `MHADD.MFS` Linux programs.
pub const MIN_MAX_FRAME: u32 = 1514 + 4;
/// The RSS key used unless the caller supplies one. Linux fills it with
/// random bytes (`netdev_rss_key_fill()`); this is the Microsoft
/// verification key, so hashes are reproducible.
pub const DEFAULT_RSS_KEY: [u8; rss::KEY_SIZE] = eth::rss::MS_KEY;

/// Caller-supplied configuration (Linux module parameters,
/// `ixgbe_sw_init()` and `ixgbe_probe()` defaults).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// What `ixgbe_pci_tbl` matched on.
    pub key: PciKey,
    /// The board the id selects.
    pub board: BoardInfo,
    /// Wait bounds and delays.
    pub timeouts: Timeouts,
    /// Retry counts.
    pub retries: Retries,
    /// MTU (`netdev->mtu`, 1500).
    pub mtu: u32,
    /// Rx buffer size (`IXGBE_RXBUFFER_2K`; 3K for larger frames).
    pub rx_buffer_len: u32,
    /// How the caller wired interrupts.
    pub int_mode: IntMode,
    /// Queue pairs in use (`ring_feature[RING_F_RSS].indices`), one per
    /// queue vector.
    pub rss_queues: u16,
    /// RSS hash key (`adapter->rss_key`).
    pub rss_key: [u8; rss::KEY_SIZE],
    /// Hash UDP over IPv4/IPv6 (`IXGBE_FLAG2_RSS_FIELD_IPV4_UDP`/`_IPV6_UDP`).
    pub rss_udp: (bool, bool),
    /// Deliver bad frames (`NETIF_F_RXALL`).
    pub rx_all: bool,
    /// Report checksum verdicts (`NETIF_F_RXCSUM`).
    pub rx_csum: bool,
    /// Report RSS hashes (`NETIF_F_RXHASH`).
    pub rx_hash: bool,
    /// Speeds to advertise on copper (`phy.autoneg_advertised`); empty:
    /// every supported speed but 2.5G/5G (`ixgbe_non_sfp_link_config()`:
    /// "remove NBASE-T speeds ... broken network switches").
    pub advertise: LinkSpeeds,
    /// The `allow_unsupported_sfp` module parameter.
    pub allow_unsupported_sfp: bool,
}

impl Config {
    /// Linux's defaults for a device in `ixgbe_pci_tbl`; `None` when the
    /// table does not bind it (or binds it to the 82598).
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        let board = quirks::board_for(key)?;
        Some(Self {
            key,
            board,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
            mtu: ETH_DATA_LEN,
            rx_buffer_len: rx::DEFAULT_BUFFER_LEN,
            int_mode: IntMode::MsiX,
            rss_queues: 1,
            rss_key: DEFAULT_RSS_KEY,
            rss_udp: (false, false),
            rx_all: false,
            rx_csum: true,
            rx_hash: true,
            advertise: LinkSpeeds::NONE,
            allow_unsupported_sfp: false,
        })
    }

    /// `ixgbe_set_rx_buffer_len()`'s `max_frame`: `mtu + ETH_HLEN +
    /// ETH_FCS_LEN`, at least a standard frame.
    #[must_use]
    pub const fn max_frame_size(&self) -> u32 {
        let f = self.mtu + ETH_OVERHEAD;
        if f < MIN_MAX_FRAME { MIN_MAX_FRAME } else { f }
    }
}

/// Where the controller is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; registers only read.
    New,
    /// Reset and started; rings not configured.
    Reset,
    /// Rings configured, interrupts on.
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

/// What the driver learned from the device at run time (never from the
/// PCI id): kept apart from [`Config`] and the quirks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// `bus.lan_id`: `STATUS.LAN_ID`.
    pub lan_id: u8,
    /// `bus.func`: the LAN id, swapped when `FACTPS.LFS` says so.
    pub func: u8,
    /// `IXGBE_FLAGS_DOUBLE_RESET_REQUIRED`: primary disable timed out.
    pub double_reset: bool,
    /// The NVM's device capabilities word (`IXGBE_DEVICE_CAPS`).
    pub device_caps: u16,
    /// Firmware runs the link state machine (82599 LESM).
    pub lesm: bool,
    /// The last reset's `CTRL.RST` never self-cleared (Linux logs
    /// "Reset polling failed to complete" and goes on).
    pub reset_incomplete: bool,
}

/// Link state as the watchdog last saw it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LinkState {
    /// Carrier on.
    pub up: bool,
    /// Speed when up.
    pub speed: Option<Speed>,
}

/// What a watchdog tick found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkEvent {
    /// Nothing changed.
    NoChange,
    /// Link came up (`netif_carrier_on`).
    Up {
        /// Speed (`None`: `IXGBE_LINK_SPEED_UNKNOWN`).
        speed: Option<Speed>,
    },
    /// Link went down.
    Down,
}

/// Receive filtering request (`ixgbe_set_rx_mode()`).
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
    /// VLAN filtering (`NETIF_F_HW_VLAN_CTAG_FILTER`).
    pub vlan_filter: bool,
}

/// The ixgbe controller: registers, the semaphore, NVM, PHY and filter
/// components and the control-path state. See the [crate docs](crate).
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    info: MacInfo,
    sem: Semaphore,
    nvm: Nvm,
    phy: Phy,
    mac: Mac,
    autoc: Autoc82599,
    detected: Detected,
    link: LinkState,
    state: State,
    /// `IXGBE_FLAG_NEED_LINK_UPDATE`.
    need_link_update: bool,
    /// `adapter->link_check_timeout`, from the first look after the flag.
    link_check_since: Option<Instant>,
    /// `IXGBE_FLAG2_SEARCH_FOR_SFP`.
    sfp_search: bool,
    /// `IXGBE_FLAG2_SFP_NEEDS_RESET`.
    sfp_needs_reset: bool,
    /// `IXGBE_FLAG_NEED_LINK_CONFIG`.
    need_link_config: bool,
    /// `adapter->sfp_poll_time`.
    sfp_poll_at: Option<Instant>,
    /// The non-queue `EIMS` mask (`ixgbe_irq_enable()`'s).
    eims_other: u32,
    stats: Stats,
}

impl<M: Mmio> Controller<M> {
    /// Attach: read `STATUS` (port), `FACTPS` (port swap) and `EEC` (NVM
    /// size). Writes nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        if quirks::is_82598(cfg.key) {
            return Err(Unsupported::Mac82598.into());
        }
        let info = cfg.board.info();
        let status = regs.read(STATUS);
        if status.is_all_ones() {
            return Err(Error::Gone);
        }
        let eec = regs.read(info.regs.eec);
        let factps = regs.read(info.regs.factps);
        if (eec.is_all_ones() || factps == u32::MAX) && regs.read(STATUS).is_all_ones() {
            return Err(Error::Gone);
        }
        let t = &cfg.timeouts;
        // linux: ixgbe_set_lan_id_multi_port_pcie()
        let lan_id = status.get(Status::LAN_ID) as u8;
        let func = if factps & regs::FACTPS_LFS != 0 {
            lan_id ^ 1
        } else {
            lan_id
        };
        let sem = Semaphore::new(info.sem, info.regs);
        let nvm = Nvm::probe(eec, &info, t);
        let phy_mask = if lan_id == 0 {
            gssr::PHY0_SM
        } else {
            gssr::PHY1_SM
        };
        let mdio = Mdio {
            addr: 0,
            cycle: t.mdi_command,
            semaphore_mask: phy_mask,
        };
        let i2c = I2c {
            layout: info.i2c,
            timing: t.i2c,
            ack: t.i2c_ack,
            clock: t.i2c_clock,
            retries: info.i2c_retries,
            detect_retries: cfg.retries.sfp_detect,
            retry_pause: t.i2c_retry_pause,
        };
        let mut phy = Phy::new(mdio, i2c);
        if matches!(cfg.board.media, MediaType::Backplane | MediaType::Cx4) {
            phy.kind = PhyType::None;
        }
        let eims_other = eims_other_causes(info.eims_extra, true);
        Ok(Self {
            regs,
            cfg,
            info,
            sem,
            nvm,
            phy,
            mac: Mac::new(info.rar_entries, info.mcft_size),
            autoc: Autoc82599::default(),
            detected: Detected {
                lan_id,
                func,
                ..Detected::default()
            },
            link: LinkState::default(),
            state: State::New,
            need_link_update: false,
            link_check_since: None,
            sfp_search: false,
            sfp_needs_reset: false,
            need_link_config: false,
            sfp_poll_at: None,
            eims_other,
            stats: Stats::default(),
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
    /// The board.
    #[must_use]
    pub const fn board(&self) -> &BoardInfo {
        &self.cfg.board
    }
    /// The MAC's row.
    #[must_use]
    pub const fn info(&self) -> &MacInfo {
        &self.info
    }
    /// Quirks in effect.
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.cfg.board.quirks
    }
    /// What was learned from the device.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The NVM component.
    #[must_use]
    pub const fn nvm(&self) -> &Nvm {
        &self.nvm
    }
    /// The PHY component (and the SFP module, once identified).
    #[must_use]
    pub const fn phy(&self) -> &Phy {
        &self.phy
    }
    /// The filter component (`mac.addr`, `mac.perm_addr`).
    #[must_use]
    pub const fn mac(&self) -> &Mac {
        &self.mac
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
    /// Accumulated counters.
    #[must_use]
    pub const fn stats(&self) -> &Stats {
        &self.stats
    }
    /// The register region (BAR0).
    pub fn mmio(&self) -> &M {
        &self.regs
    }
    /// A second register handle for a queue or an [`IrqHandle`].
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }
    /// Is `LSC` armed (no link update pending)? An interrupt owner
    /// passes it to [`IrqHandle::rearm_other`].
    #[must_use]
    pub const fn lsc_armed(&self) -> bool {
        !self.need_link_update
    }
    /// The largest ring this MAC takes.
    #[must_use]
    pub const fn max_ring(&self) -> u32 {
        self.info.max_ring
    }
    /// Bytes of descriptor memory for `count` descriptors.
    #[must_use]
    pub const fn ring_bytes(count: u32) -> usize {
        count as usize * crate::wire::DESC_SIZE
    }
    /// The options an [`RxQueue`] needs.
    #[must_use]
    pub const fn rx_options(&self) -> RxOptions {
        RxOptions {
            buffer_len: self.cfg.rx_buffer_len,
            accept_errors: self.cfg.rx_all,
            rx_csum: self.cfg.rx_csum,
            udp_zero_csum_err: self.info.udp_zero_csum_err,
            rx_hash: self.cfg.rx_hash,
        }
    }

    #[inline(always)]
    fn hw<'a, H: Sleep + Diag + ?Sized>(
        regs: &'a M,
        t: &'a Timeouts,
        info: &'a MacInfo,
        hal: &'a H,
    ) -> Hw<'a, H, M> {
        Hw::new(hal, regs, t, info)
    }

    fn sfp_policy(&self) -> SfpPolicy {
        SfpPolicy {
            allow_any: self.detected.device_caps & word::DEVICE_CAPS_ALLOW_ANY_SFP != 0,
            allow_unsupported: self.cfg.allow_unsupported_sfp,
        }
    }

    fn ten_meg_capable(&self) -> bool {
        matches!(
            self.cfg.board.device,
            quirks::dev_id::X550EM_A_1G_T | quirks::dev_id::X550EM_A_1G_T_L
        )
    }

    // ------------------------------------------------------------------
    // Reset
    // ------------------------------------------------------------------

    /// `ixgbe_reset()`: `init_hw` (the MAC's `reset_hw`, then `start_hw`),
    /// then the default MAC filter. On the first call also reads what
    /// probe reads from the NVM (device capabilities, the 82599 LESM
    /// state). An SFP cage without a module is not an error (Linux
    /// `-ENOENT`); a module Linux refuses is.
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
        if self.state == State::New {
            self.probe_nvm(hal).await?;
        }
        // "clear all SFP and link config related flags"
        self.sfp_search = false;
        self.sfp_needs_reset = false;
        self.need_link_config = false;
        self.reset_hw(hal).await?;
        self.start_hw(hal).await?;
        let Self {
            regs,
            cfg,
            info,
            mac,
            ..
        } = self;
        let hw = Self::hw(regs, &cfg.timeouts, info, hal);
        // ixgbe_mac_set_default_filter()
        mac.set_rar(&hw, 0, &mac.addr, Some(0))?;
        self.link = LinkState::default();
        Ok(())
    }

    /// What `ixgbe_probe()` and `get_invariants` read from the NVM once.
    async fn probe_nvm<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let Self {
            regs,
            cfg,
            info,
            sem,
            nvm,
            detected,
            autoc,
            ..
        } = self;
        let hw = Self::hw(regs, &cfg.timeouts, info, hal);
        // linux: ixgbe_get_device_caps_generic()'s status is ignored by
        // every caller.
        let caps = nvm.device_caps(&hw, sem).await;
        if let Err(Error::Gone) = caps {
            return Err(Error::Gone);
        }
        detected.device_caps = *caps.as_ref().unwrap_or(&0);
        hw::ignore(hal, Wait::EerdDone, caps);
        if info.mac == MacType::I82599 {
            detected.lesm = nvm.lesm_enabled(&hw, sem).await?;
            autoc.lesm = detected.lesm;
        }
        Ok(())
    }

    /// The MAC's `reset_hw`: stop the adapter, flush pending Tx if a
    /// double reset is due, initialise the PHY or module, the
    /// `CTRL.RST`/`LNK_RST` (twice when primary disable failed), the
    /// per-MAC aftermath, the permanent address and the receive
    /// addresses.
    async fn reset_hw<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.stop_adapter(hal).await?;
        self.clear_tx_pending(hal).await;
        self.init_phy(hal).await?;
        let Self {
            regs,
            cfg,
            info,
            sem,
            phy,
            mac,
            autoc,
            detected,
            ..
        } = self;
        let hw = Self::hw(regs, &cfg.timeouts, info, hal);
        let t = &cfg.timeouts;
        let r = info.reset;
        let phy_mask = phy.mdio.semaphore_mask;
        let curr_lms = hw.read(AUTOC);
        detected.reset_incomplete = false;
        loop {
            // "Needs to be SW reset if link is up."
            let bit = if r.link_reset_when_down && !link::check_link(&hw, false).is_ok_and(|l| l.up)
            {
                Ctrl::LNK_RST
            } else {
                Ctrl::RST
            };
            if r.under_phy_semaphore {
                sem.acquire(&hw, phy_mask).await?;
            }
            let ctrl = hw.read(CTRL);
            if ctrl.is_all_ones() {
                return Err(Error::Gone);
            }
            hw.write(CTRL, ctrl.with(bit, 1));
            hw.flush();
            if r.under_phy_semaphore {
                sem.release(&hw, phy_mask).await;
            }
            hw.sleep(t.reset_assert).await;
            let done = wait::until(hal, Wait::ResetDone, t.reset_done, || {
                let c = hw.read(CTRL);
                if c.is_all_ones() {
                    return Some(Err(Error::Gone));
                }
                (c.0 & Ctrl::RST_MASK == 0).then_some(Ok(()))
            })
            .await;
            match done {
                Ok(Ok(())) => {}
                Ok(Err(e)) => return Err(e),
                Err(_) => {
                    // linux: "Reset polling failed to complete." (-EIO,
                    // returned at the end).
                    detected.reset_incomplete = true;
                }
            }
            hw.sleep(r.settle).await;
            // "Double resets are required for recovery from certain error
            // conditions."
            if detected.double_reset {
                detected.double_reset = false;
                continue;
            }
            break;
        }
        if let Some(pb) = r.rxpbsize0 {
            hw.write(rxpbsize(0), pb);
        }
        if r.restore_autoc {
            let a = hw.read(AUTOC);
            let mut a2 = hw.read(AUTOC2);
            if a.is_all_ones() {
                return Err(Error::Gone);
            }
            // "Enable link if disabled in NVM"
            if a2 & regs::autoc2::LINK_DISABLE_MASK != 0 {
                a2 &= !regs::autoc2::LINK_DISABLE_MASK;
                hw.write(AUTOC2, a2);
                hw.flush();
            }
            match autoc.orig {
                None => autoc.orig = Some((a, a2)),
                Some((orig, orig2)) => {
                    let _ = curr_lms;
                    if a != orig {
                        autoc.write(&hw, sem, orig).await?;
                    }
                    if a2 & regs::autoc2::UPPER_MASK != orig2 & regs::autoc2::UPPER_MASK {
                        let v =
                            (a2 & !regs::autoc2::UPPER_MASK) | (orig2 & regs::autoc2::UPPER_MASK);
                        hw.write(AUTOC2, v);
                    }
                }
            }
        }
        // "Store the permanent mac address"
        mac.perm_addr = mac::read_rar0(&hw);
        mac.rar_entries = info.rar_entries;
        mac.init_rx_addrs(&hw)?;
        if hw.is_gone() {
            return Err(Error::Gone);
        }
        if detected.reset_incomplete {
            return Err(Error::Timeout {
                waiting_for: Wait::ResetDone,
                timeout: hw::error::Timeout::new(t.reset_done.limit),
            });
        }
        Ok(())
    }

    /// `ixgbe_stop_adapter_generic()`: Rx off, interrupts masked and
    /// cleared, every Tx queue flushed and every Rx queue disabled, then
    /// the PCIe primary disable.
    async fn stop_adapter<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let Self {
            regs, cfg, info, ..
        } = self;
        let hw = Self::hw(regs, &cfg.timeouts, info, hal);
        if hw.is_gone() {
            return Err(Error::Gone);
        }
        disable_rx(&hw);
        hw.write(EIMC, eicr::CLEAR_MASK);
        let _ = hw.read(EICR);
        for i in 0..usize::from(info.max_queues) {
            hw.write(txdctl(i), Txdctl(0).with(Txdctl::SWFLSH, 1));
        }
        for i in 0..usize::from(info.max_queues) {
            hw.modify(rxdctl(i), |r| {
                r.without(Rxdctl::ENABLE).with(Rxdctl::SWFLSH, 1)
            });
        }
        hw.flush();
        hw.sleep(cfg.timeouts.stop_settle).await;
        self.disable_pcie_primary(hal).await
    }

    /// `ixgbe_disable_pcie_primary()`: set `CTRL.GIO_DIS`, wait for it to
    /// read back, then for `STATUS.GIO` to clear. Either timing out asks
    /// for a double reset (Linux's configuration-space poll of the
    /// transaction-pending bit is a gap: README).
    async fn disable_pcie_primary<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let Self {
            regs,
            cfg,
            info,
            detected,
            ..
        } = self;
        let hw = Self::hw(regs, &cfg.timeouts, info, hal);
        let t = &cfg.timeouts;
        // "Always set this bit to ensure any future transactions are blocked"
        hw.write(CTRL, Ctrl(0).with(Ctrl::GIO_DIS, 1));
        match wait::bit(
            hal,
            Wait::GioDisable,
            hw.regs,
            CTRL,
            Ctrl::GIO_DIS,
            true,
            t.gio,
        )
        .await
        {
            Ok(_) => {}
            Err(hw::Waited::Gone { .. }) => return Err(Error::Gone),
            Err(_) => {
                // "GIO disable did not set - requesting resets"
                detected.double_reset = true;
                return Ok(());
            }
        }
        let s = hw.read(STATUS);
        if s.is_all_ones() {
            return Err(Error::Gone);
        }
        if !s.is_set(Status::GIO) {
            return Ok(());
        }
        match wait::bit(
            hal,
            Wait::GioPending,
            hw.regs,
            STATUS,
            Status::GIO,
            false,
            t.gio,
        )
        .await
        {
            Ok(_) => Ok(()),
            Err(hw::Waited::Gone { .. }) => Err(Error::Gone),
            Err(_) => {
                // "GIO Primary Disable bit didn't clear - requesting resets"
                detected.double_reset = true;
                Ok(())
            }
        }
    }

    /// `ixgbe_clear_tx_pending()`: before a double reset, put the MAC in
    /// loopback, let a last completion arrive, and clear the PCIe
    /// transaction-layer buffers.
    async fn clear_tx_pending<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) {
        if !self.detected.double_reset {
            return;
        }
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        let hlreg0 = hw.read(HLREG0);
        hw.write(HLREG0, hlreg0.with(Hlreg0::LPBK, 1));
        hw.flush();
        hw.sleep(self.cfg.timeouts.tx_pending_settle).await;
        let gcr_ext = hw.read(GCR_EXT);
        hw.write(GCR_EXT, gcr_ext | val::GCR_EXT_BUFFERS_CLEAR);
        hw.flush();
        hw.sleep(us(20)).await;
        hw.write(GCR_EXT, gcr_ext);
        hw.write(HLREG0, hlreg0);
    }

    /// `phy.ops.init` / `phy.ops.identify` before the MAC reset: on an
    /// SFP board identify the module (no module is fine) and run its
    /// init sequence when it is new.
    async fn init_phy<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if !matches!(
            self.cfg.board.media,
            MediaType::Fiber | MediaType::FiberQsfp
        ) {
            return Ok(());
        }
        match self.identify_sfp(hal).await {
            Ok(()) => {}
            Err(Error::Device(Fault::SfpNotPresent)) => return Ok(()),
            Err(e) => return Err(e),
        }
        if self.phy.sfp_setup_needed && self.cfg.board.link == LinkKind::Sfp82599 {
            self.setup_sfp(hal).await?;
            self.phy.sfp_setup_needed = false;
        }
        Ok(())
    }

    async fn identify_sfp<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.cfg.board.media == MediaType::FiberQsfp {
            return Err(Unsupported::Qsfp.into());
        }
        let policy = self.sfp_policy();
        let lan = self.detected.lan_id;
        let Self {
            regs,
            cfg,
            info,
            sem,
            phy,
            ..
        } = self;
        let hw = Self::hw(regs, &cfg.timeouts, info, hal);
        let m = phy.identify_sfp(&hw, sem, lan, policy).await?;
        log!(
            hal,
            Debug,
            "SFP+ module type {} vendor {:?} multispeed {}",
            m.sfp_type(),
            m.vendor,
            m.multispeed
        );
        Ok(())
    }

    /// `ixgbe_setup_sfp_modules_82599()`: for a known module, the NVM's
    /// init sequence into `CORECTL` under `MAC_CSR_SM`, then "Restart DSP
    /// and set SFI mode" (`AUTOC` = the NVM's `AUTOC` with 10G serial).
    async fn setup_sfp<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let Some(module) = self.phy.sfp else {
            return Ok(());
        };
        let Some(kind) = module.kind else {
            return Ok(());
        };
        let Self {
            regs,
            cfg,
            info,
            sem,
            nvm,
            autoc,
            ..
        } = self;
        let hw = Self::hw(regs, &cfg.timeouts, info, hal);
        let ty = kind.init_kind().sfp_type(module.lan);
        let data = nvm.sfp_init_sequence(&hw, sem, ty).await?;
        let n = run_init_sequence(&hw, sem, nvm, data).await?;
        log!(hal, Debug, "SFP init sequence: {n} CORECTL words");
        let orig = autoc.orig.map_or_else(|| hw.read(AUTOC), |(a, _)| a);
        let target = orig.with(regs::Autoc::LMS, regs::Autoc::LMS_10G_SERIAL);
        autoc.write(&hw, sem, target).await
    }

    /// `start_hw`: identify a copper PHY, clear the VLAN filter table and
    /// the counters, set no-snoop disable, and (gen2) clear the Tx rate
    /// limiters. Flow control setup is a gap (README).
    async fn start_hw<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.cfg.board.media == MediaType::Copper && self.phy.kind == PhyType::Unknown {
            let Self {
                regs,
                cfg,
                info,
                sem,
                phy,
                ..
            } = self;
            let hw = Self::hw(regs, &cfg.timeouts, info, hal);
            // linux keeps whatever it found (the X550's internal PHY masks to
            // no known id and is `ixgbe_phy_cu_unknown`).
            phy.identify_copper(&hw, sem).await?;
        }
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        mac::clear_vfta(&hw);
        clear_hw_cntrs(&hw);
        hw.modify(CTRL_EXT, |c| c.with(CtrlExt::NS_DIS, 1));
        hw.flush();
        if self.info.gen2_start {
            for i in 0..u32::from(self.info.max_queues) {
                hw.write(RTTDQSEL, i);
                hw.write(RTTBCNRC, 0);
            }
            hw.flush();
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // NVM and addresses
    // ------------------------------------------------------------------

    /// `eeprom.ops.validate_checksum` as `ixgbe_probe()` calls it ("The
    /// EEPROM Checksum Is Not Valid"). Returns the checksum.
    pub async fn validate_nvm_checksum<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<u16> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        let r = self.nvm.validate_checksum(&hw, &self.sem).await;
        if let Err(e) = &r {
            log!(hal, Error, "The EEPROM Checksum Is Not Valid: {e}");
        }
        r
    }

    /// Read NVM words (`eeprom.ops.read_buffer`).
    pub async fn read_nvm<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        offset: u16,
        data: &mut [u16],
    ) -> Result<()> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        self.nvm.read(&hw, &self.sem, offset, data).await
    }

    /// The permanent address (`mac.perm_addr`, read from `RAR[0]` by the
    /// reset), checked as `ixgbe_probe()` does ("invalid MAC address").
    pub fn read_mac_addr<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<[u8; 6]> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        let addr = self.mac.perm_addr;
        if !eth::MacAddr(addr).is_valid() {
            if hw.is_gone() {
                return Err(Error::Gone);
            }
            return Err(Fault::InvalidMacAddr { addr }.into());
        }
        self.mac.addr = addr;
        Ok(addr)
    }

    /// `ixgbe_set_mac()`: a new station address in `RAR[0]`.
    pub fn set_mac_addr<H: Sleep + Diag + ?Sized>(&mut self, hal: &H, addr: [u8; 6]) -> Result<()> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        self.mac.addr = addr;
        self.mac.set_rar(&hw, 0, &addr, Some(0))
    }

    /// Read a clause-45 PHY register (`phy.ops.read_reg`), copper only.
    pub async fn read_phy<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        dev: u8,
        reg: u16,
    ) -> Result<u16> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        self.phy.mdio.read(&hw, &self.sem, dev, reg).await
    }

    /// Read a byte of the SFP module's EEPROM (`phy.ops.read_i2c_eeprom`).
    pub async fn read_sfp_byte<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        offset: u8,
    ) -> Result<u8> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        self.phy
            .i2c
            .read_byte(
                &hw,
                &self.sem,
                self.phy.mdio.semaphore_mask,
                sff::addr::A0,
                offset,
                false,
            )
            .await
    }

    /// `ixgbe_get_module_info()`: whether the module's EEPROM is the
    /// SFF-8079 page alone or SFF-8472's two pages (bytes 94 and 92 of
    /// `0xA0`, diagnostics required), so a caller knows how much of it
    /// [`read_sfp_byte`](Self::read_sfp_byte) may dump.
    pub async fn module_info<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<sff::Module> {
        let rev = self.read_sfp_byte(hal, sff::byte::SFF_8472_COMP).await?;
        let mode = self.read_sfp_byte(hal, sff::byte::DIAG_MON_TYPE).await?;
        if mode & sff::diag::ADDRESS_CHANGE != 0 {
            // linux: e_err "Address change required to access page 0xA2"
            log!(
                hal,
                Warn,
                "SFP needs an address change to reach page 0xA2; not supported"
            );
        }
        Ok(sff::module_info(rev, mode, sff::DdmPolicy::Required))
    }

    // ------------------------------------------------------------------
    // Hardware control
    // ------------------------------------------------------------------

    /// `ixgbe_get_hw_control()`: `CTRL_EXT.DRV_LOAD`.
    pub fn get_hw_control(&self) {
        self.regs.modify(CTRL_EXT, |c| c.with(CtrlExt::DRV_LOAD, 1));
    }

    /// `ixgbe_release_hw_control()`.
    pub fn release_hw_control(&self) {
        self.regs.modify(CTRL_EXT, |c| c.without(CtrlExt::DRV_LOAD));
    }

    // ------------------------------------------------------------------
    // Configure
    // ------------------------------------------------------------------

    /// `ixgbe_configure()` for one queue pair: packet buffers, receive
    /// mode, the VLAN 0 filter, the Tx unit and ring, the Rx unit and
    /// ring. The caller then posts Rx buffers (`refill` + `ring_doorbell`)
    /// and calls [`up`](Self::up). Several queues: the building blocks in
    /// the same order ([`configure_pb`](Self::configure_pb),
    /// [`set_rx_mode`](Self::set_rx_mode), [`configure_tx`](Self::configure_tx),
    /// [`configure_tx_ring`](Self::configure_tx_ring) per ring,
    /// [`configure_rx`](Self::configure_rx),
    /// [`configure_rx_ring`](Self::configure_rx_ring) per ring,
    /// [`enable_rx`](Self::enable_rx)).
    pub async fn configure<H: Hal + ?Sized, D: hw::DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxQueue<M, D>,
        rx: &mut RxQueue<M, D>,
        mode: RxMode<'_>,
    ) -> Result<()> {
        // The rings' descriptors, zeroed by `TxQueue::new`/`RxQueue::new`,
        // are visible before the first register write (linux: the
        // writel() of the first IXGBE_WRITE_REG orders the memset of
        // ixgbe_setup_{tx,rx}_resources()).
        hal.fence(Fence::DmaWrite);
        self.configure_pb();
        self.set_rx_mode(hal, mode)?;
        // ixgbe_restore_vlan(): VLAN 0 is always in the table.
        self.set_vlan_filter(hal, 0, true);
        self.configure_tx();
        self.configure_tx_ring(hal, tx).await?;
        self.configure_rx(hal);
        self.configure_rx_ring(hal, rx, mode.vlan_strip).await?;
        self.enable_rx(hal).await
    }

    /// `ixgbe_configure_pb()` → `ixgbe_set_rxpba_generic()` with one
    /// packet buffer and no flow-director headroom: all of `rx_pb_size`
    /// to buffer 0, the Tx buffer and its threshold, the rest zero.
    pub fn configure_pb(&self) {
        let rx = self.info.rx_pb_size_kb << val::RXPBSIZE_SHIFT;
        self.regs.write(rxpbsize(0), rx);
        for i in 1..8 {
            self.regs.write(rxpbsize(i), 0);
        }
        let tx = val::TXPBSIZE_MAX;
        self.regs.write(regs::TXPBSIZE.at(0, 4), tx);
        self.regs
            .write(regs::TXPBTHRESH.at(0, 4), tx / 1024 - val::TXPKT_SIZE_MAX);
        for i in 1..8 {
            self.regs.write(regs::TXPBSIZE.at(i, 4), 0);
            self.regs.write(regs::TXPBTHRESH.at(i, 4), 0);
        }
    }

    /// `ixgbe_set_rx_mode()` without VFs: `FCTRL` (`BAM`, `DPF`, `PMCF`
    /// always; `UPE`/`MPE` for promiscuous, all-multicast or overflowing
    /// filters; `SBP` for `rx_all`), the PF pool's `VMOLR`, the secondary
    /// unicast addresses, the multicast table, tag stripping per queue and
    /// VLAN filtering.
    pub fn set_rx_mode<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        mode: RxMode<'_>,
    ) -> Result<()> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        let mut fctrl = hw
            .read(FCTRL)
            .without(Fctrl::UPE)
            .without(Fctrl::MPE)
            .with(Fctrl::BAM, 1)
            .with(Fctrl::DPF, 1)
            .with(Fctrl::PMCF, 1);
        let mut vmolr = val::VMOLR_BAM | val::VMOLR_AUPE;
        if mode.promiscuous {
            fctrl = fctrl.with(Fctrl::UPE, 1).with(Fctrl::MPE, 1);
            vmolr |= val::VMOLR_MPE;
        } else if mode.all_multicast {
            fctrl = fctrl.with(Fctrl::MPE, 1);
            vmolr |= val::VMOLR_MPE;
        }
        if !self.mac.write_uc_addr_list(&hw, mode.unicast)? {
            fctrl = fctrl.with(Fctrl::UPE, 1);
            vmolr |= val::VMOLR_ROPE;
        }
        self.mac.update_mc_addr_list(&hw, mode.multicast);
        if !mode.multicast.is_empty() {
            vmolr |= val::VMOLR_ROMPE;
        }
        let keep =
            hw.read(regs::VMOLR.at(0, 4)) & !(val::VMOLR_MPE | val::VMOLR_ROMPE | val::VMOLR_ROPE);
        hw.write(regs::VMOLR.at(0, 4), keep | vmolr);
        if self.cfg.rx_all {
            fctrl = fctrl
                .with(Fctrl::SBP, 1)
                .with(Fctrl::BAM, 1)
                .with(Fctrl::PMCF, 1)
                .without(Fctrl::DPF);
        }
        hw.write(FCTRL, fctrl);
        // ixgbe_vlan_promisc_disable() / _enable()
        let filter = mode.vlan_filter && !mode.promiscuous;
        hw.modify(VLNCTRL, |v| {
            if filter {
                v.with(Vlnctrl::VFE, 1).without(Vlnctrl::CFIEN)
            } else {
                v.without(Vlnctrl::VFE)
            }
        });
        Ok(())
    }

    /// `ixgbe_vlan_rx_add_vid()` / `_kill_vid()` without VFs: the `VFTA`
    /// bit (the `VLVF` pool filters are SR-IOV's).
    pub fn set_vlan_filter<H: Sleep + Diag + ?Sized>(&self, hal: &H, vid: u16, on: bool) {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        mac::set_vfta(&hw, vid, on);
    }

    /// `ixgbe_configure_tx()`'s unit half: `ixgbe_setup_mtqc()` (the
    /// arbiter off around `MTQC` = 64 queues, one packet buffer) and
    /// `DMATXCTL.TE` ("must be before Tx queues are enabled").
    pub fn configure_tx(&self) {
        let rttdcs = self.regs.read(RTTDCS) | val::RTTDCS_ARBDIS;
        self.regs.write(RTTDCS, rttdcs);
        self.regs.write(MTQC, val::MTQC_64Q_1PB);
        self.regs.write(RTTDCS, rttdcs & !val::RTTDCS_ARBDIS);
        self.regs.modify(DMATXCTL, |v| v | val::DMATXCTL_TE);
    }

    /// `ixgbe_configure_tx_ring()`: disable, base, length, head and tail,
    /// `TXDCTL` (`WTHRESH` 8 above 100K interrupts/s, `HTHRESH` 1,
    /// `PTHRESH` 32, `ENABLE`), and the wait for the enable (only logged
    /// when it times out, as Linux does). Zeroes the ring's descriptors
    /// first and orders them before the enable.
    pub async fn configure_tx_ring<H: Hal + ?Sized, D: hw::DmaBuffer>(
        &self,
        hal: &H,
        tx: &mut TxQueue<M, D>,
    ) -> Result<()> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        let n = usize::from(tx.index());
        if n >= usize::from(self.info.max_queues) {
            return Err(Invalid::QueueIndex(tx.index()).into());
        }
        tx.reset();
        hal.fence(Fence::DmaWrite);
        hw.write(txdctl(n), Txdctl(0));
        hw.flush();
        let base = tx.bus_addr().0;
        hw.write(tdbal(n), base as u32);
        hw.write(tdbah(n), (base >> 32) as u32);
        hw.write(tdlen(n), tx.len_bytes());
        hw.write(tdh(n), 0);
        hw.write(tdt(n), 0);
        let wthresh = if ITR_20K < ITR_100K { 1 } else { 8 };
        let v = Txdctl(0)
            .with(Txdctl::ENABLE, 1)
            .with(Txdctl::WTHRESH, wthresh)
            .with(Txdctl::HTHRESH, 1)
            .with(Txdctl::PTHRESH, 32);
        hw.write(txdctl(n), v);
        hw.sleep(self.cfg.timeouts.tx_queue_enable.poll).await;
        let r = wait::bit(
            hal,
            Wait::TxQueueEnable,
            &self.regs,
            txdctl(n),
            Txdctl::ENABLE,
            true,
            self.cfg.timeouts.tx_queue_enable,
        )
        .await;
        match r {
            Err(hw::Waited::Gone { .. }) => Err(Error::Gone),
            // linux: hw_dbg("Could not enable Tx Queue %d")
            r => {
                hw::ignore(hal, Wait::TxQueueEnable, r);
                Ok(())
            }
        }
    }

    /// `ixgbe_configure_rx()`'s unit half before the rings: Rx off,
    /// `PSRTYPE`, `RDRXCTL`, `RFCTL` (RSC and NFS filtering off), RSS
    /// (`ixgbe_setup_mrqc()`), `MHADD.MFS` and `HLREG0.JUMBOEN`
    /// (`ixgbe_set_rx_buffer_len()`).
    pub fn configure_rx<H: Sleep + Diag + ?Sized>(&self, hal: &H) {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        disable_rx(&hw);
        // ixgbe_setup_psrtype()
        let mut ps = val::PSRTYPE_DEFAULT;
        let q = self.cfg.rss_queues;
        if q > 3 {
            ps |= 2 << 29;
        } else if q > 1 {
            ps |= 1 << 29;
        }
        hw.write(psrtype(0), ps);
        // ixgbe_setup_rdrxctl() on 82599+
        hw.modify(RSCDBU, |v| v | val::RSCDBU_RSCACKDIS);
        hw.modify(RDRXCTL, |r| {
            r.without(Rdrxctl::RSCFRSTSIZE)
                .with(Rdrxctl::RSCACKC, 1)
                .with(Rdrxctl::FCOE_WRFIX, 1)
                .with(Rdrxctl::CRCSTRIP, 1)
        });
        hw.modify(RFCTL, |v| {
            v | val::RFCTL_RSC_DIS | val::RFCTL_NFSW_DIS | val::RFCTL_NFSR_DIS
        });
        self.setup_mrqc();
        // ixgbe_set_rx_buffer_len()
        let max_frame = self.cfg.max_frame_size();
        let mhadd = hw.read(MHADD);
        if mhadd >> val::MHADD_MFS_SHIFT != max_frame {
            hw.write(
                MHADD,
                (mhadd & 0xFFFF) | (max_frame << val::MHADD_MFS_SHIFT),
            );
        }
        hw.modify(HLREG0, |h| h.with(Hlreg0::JUMBOEN, 1));
    }

    /// `ixgbe_setup_mrqc()` without DCB or SR-IOV: the key, the default
    /// table over `rss_queues` (128 entries, 512 on X550+) and `MRQC`.
    pub fn setup_mrqc(&self) {
        let table = rss::default_table(self.cfg.rss_queues);
        rss::setup(
            &self.regs,
            &self.cfg.rss_key,
            &table,
            self.info.reta_entries,
            self.cfg.rss_udp,
        );
    }

    /// `ixgbe_configure_rx_ring()` + `ixgbe_configure_srrctl()`: disable
    /// the queue, base, length, head and tail, `SRRCTL` (one advanced
    /// buffer, the header size, `DROP_EN` with several queues and no Tx
    /// pause), `RLPML` cleared where it exists, tag stripping, `ENABLE`,
    /// and the wait for it (logged only, as Linux). Zeroes the ring first.
    pub async fn configure_rx_ring<H: Hal + ?Sized, D: hw::DmaBuffer>(
        &self,
        hal: &H,
        rx: &mut RxQueue<M, D>,
        vlan_strip: bool,
    ) -> Result<()> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        let n = usize::from(rx.index());
        if n >= usize::from(self.info.max_queues) {
            return Err(Invalid::QueueIndex(rx.index()).into());
        }
        let bsize = rx::bsizepkt(self.cfg.rx_buffer_len)
            .ok_or(Invalid::RxBufferSize(self.cfg.rx_buffer_len))?;
        rx.set_options(self.rx_options())?;
        rx.reset();
        hal.fence(Fence::DmaWrite);
        let mut rxd = hw.read(rxdctl(n)).without(Rxdctl::ENABLE);
        hw.write(rxdctl(n), rxd);
        hw.flush();
        let base = rx.bus_addr().0;
        hw.write(rdbal(n), base as u32);
        hw.write(rdbah(n), (base >> 32) as u32);
        hw.write(rdlen(n), rx.len_bytes());
        // "Force flushing of IXGBE_RDLEN to prevent MDD"
        hw.flush();
        hw.write(rdh(n), 0);
        hw.write(rdt(n), 0);
        let mut s = Srrctl(0)
            .with(Srrctl::BSIZEHDR, rx::HDR_SIZE >> 6)
            .with(Srrctl::BSIZEPKT, bsize)
            .with(Srrctl::DESCTYPE, Srrctl::DESCTYPE_ADV_ONEBUF);
        // ixgbe_set_rx_drop_en(): several queues and no Tx pause (flow
        // control is not configured, so never).
        if self.cfg.rss_queues > 1 {
            s = s.with(Srrctl::DROP_EN, 1);
        }
        hw.write(srrctl(n), s);
        if self.info.rlpml {
            rxd = rxd.without(Rxdctl::RLPML).without(Rxdctl::RLPML_EN);
        }
        // ixgbe_vlan_strip_enable() / _disable(): per queue on 82599+.
        rxd = rxd.with(Rxdctl::VME, u32::from(vlan_strip));
        hw.write(rxdctl(n), rxd.with(Rxdctl::ENABLE, 1));
        // ixgbe_rx_desc_queue_enable()
        hw.sleep(self.cfg.timeouts.rx_queue_enable.poll).await;
        let r = wait::bit(
            hal,
            Wait::RxQueueEnable,
            &self.regs,
            rxdctl(n),
            Rxdctl::ENABLE,
            true,
            self.cfg.timeouts.rx_queue_enable,
        )
        .await;
        match r {
            Err(hw::Waited::Gone { .. }) => Err(Error::Gone),
            // linux: e_err("RXDCTL.ENABLE on Rx queue %d not set within the polling period")
            r => {
                hw::ignore(hal, Wait::RxQueueEnable, r);
                Ok(())
            }
        }
    }

    /// `hw->mac.ops.enable_rx_dma(hw, rxctrl | RXEN)`: on the 82599 with
    /// the security Rx path quiesced around it
    /// (`ixgbe_enable_rx_dma_82599()`).
    pub async fn enable_rx<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        let secrx = self.info.mac == MacType::I82599;
        if secrx {
            // ixgbe_disable_rx_buff_generic()
            hw.modify(SECRXCTRL, |v| v | val::SECRXCTRL_RX_DIS);
            let r = wait::until(
                hal,
                Wait::SecRxReady,
                self.cfg.timeouts.sec_rx_ready,
                || {
                    let v = hw.read(SECRXSTAT);
                    if v == u32::MAX {
                        return Some(Err(Error::Gone));
                    }
                    (v & val::SECRXSTAT_SECRX_RDY != 0).then_some(Ok(()))
                },
            )
            .await;
            match r {
                Ok(r) => r?,
                // "Rx unit being enabled before security path fully
                // disabled. Continuing with init."
                Err(w) => hw::ignore(hal, Wait::SecRxReady, Err::<(), _>(w)),
            }
        }
        hw.modify(RXCTRL, |r| r.with(Rxctrl::RXEN, 1));
        if secrx {
            hw.modify(SECRXCTRL, |v| v & !val::SECRXCTRL_RX_DIS);
            hw.flush();
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // Up / down
    // ------------------------------------------------------------------

    /// `ixgbe_up_complete()`: hardware control, `GPIE`, the vector layout
    /// (queue pair `i` on vector `i`, other causes on the next; or vector
    /// 0 for legacy/MSI), the laser of a multispeed module, link
    /// configuration (SFP: the watchdog's detection subtasks; otherwise
    /// `ixgbe_non_sfp_link_config()`), clear `EICR`, interrupts on, ask
    /// the watchdog to look, `PFRSTD`.
    pub async fn up<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.get_hw_control();
        self.setup_gpie();
        let queues = self.cfg.rss_queues.max(1);
        if self.cfg.int_mode == IntMode::MsiX {
            for v in 0..queues {
                self.assign_vector(v, Some(v), Some(v))?;
            }
            self.configure_msix_other(queues);
        } else {
            // ixgbe_configure_msi_and_legacy()
            self.assign_vector(0, Some(0), Some(0))?;
        }
        if self.cfg.board.quirks.contains(Quirks::SFP_CAGE) {
            self.enable_tx_laser(hal).await;
            // ixgbe_sfp_link_config(): the service task identifies and
            // configures the module.
            self.sfp_search = true;
            self.sfp_needs_reset = true;
            self.sfp_poll_at = None;
        } else {
            let r = self.non_sfp_link_config(hal).await;
            match r {
                Err(Error::Gone) => return Err(Error::Gone),
                Err(e) => log!(hal, Error, "link_config FAILED {e}"),
                Ok(()) => {}
            }
        }
        // "clear any pending interrupts, may auto mask"
        let _ = self.regs.read(EICR);
        self.need_link_update = true;
        self.link_check_since = None;
        self.irq_enable(true);
        self.regs.modify(CTRL_EXT, |c| c.with(CtrlExt::PFRSTD, 1));
        lifecycle::enter(hal, &mut self.state, State::Up);
        Ok(())
    }

    /// `ixgbe_enable_tx_laser_multispeed_fiber()`: a multispeed module's
    /// laser on (`ESDP.SDP3` low) and 100 ms to settle.
    async fn enable_tx_laser<H: Sleep + Diag + ?Sized>(&self, hal: &H) {
        if !self.phy.sfp.is_some_and(|m| m.multispeed) || self.info.mac != MacType::I82599 {
            return;
        }
        self.regs.modify(ESDP, |e| e & !val::ESDP_SDP3);
        let _ = self.regs.read(STATUS);
        hal.sleep(self.cfg.timeouts.laser_settle).await;
    }

    /// `ixgbe_non_sfp_link_config()`: the advertised speeds (or every
    /// capability but 2.5G/5G) through the board's link setup.
    async fn non_sfp_link_config<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        match self.cfg.board.link {
            LinkKind::CopperPhy => {
                let Self {
                    regs,
                    cfg,
                    info,
                    sem,
                    phy,
                    ..
                } = self;
                let hw = Self::hw(regs, &cfg.timeouts, info, hal);
                let speed = if cfg.advertise.is_empty() {
                    phy.copper_speeds(&hw, sem)
                        .await?
                        .without(LinkSpeeds::G5)
                        .without(LinkSpeeds::G2_5)
                } else {
                    cfg.advertise
                };
                phy.setup_copper_link(&hw, sem, speed).await
            }
            LinkKind::Autoc82599 if self.cfg.board.media == MediaType::Copper => {
                // The 82599 T3 LOM's TN1010 has its own link routines.
                Err(Unsupported::ExternalPhy { id: self.phy.id }.into())
            }
            LinkKind::Autoc82599 => {
                let Self {
                    regs,
                    cfg,
                    info,
                    sem,
                    autoc,
                    ..
                } = self;
                let hw = Self::hw(regs, &cfg.timeouts, info, hal);
                let orig = autoc.orig.map_or_else(|| hw.read(AUTOC), |(a, _)| a);
                let (caps, _) =
                    link::autoc_capabilities(orig, None, false).map_err(Error::Device)?;
                let speed = if cfg.advertise.is_empty() {
                    caps
                } else {
                    cfg.advertise
                };
                let up = link::check_link(&hw, false)?.up;
                autoc.setup_mac_link(&hw, sem, speed, None, false, up).await
            }
            LinkKind::Sfp82599 => Ok(()),
            LinkKind::X550em => Err(Unsupported::X550emLink.into()),
        }
    }

    /// `ixgbe_down()` up to the reset: Rx off, every configured Rx queue
    /// disabled (and waited for), interrupts off, every Tx queue flushed,
    /// the Tx DMA engine off. Linux then resets; the caller does
    /// ([`reset`](Self::reset)) and resets its queues.
    pub async fn down<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        disable_rx(&hw);
        let queues = usize::from(self.cfg.rss_queues.max(1));
        for i in 0..queues {
            // ixgbe_disable_rx_queue()
            hw.modify(rxdctl(i), |r| {
                r.without(Rxdctl::ENABLE).with(Rxdctl::SWFLSH, 1)
            });
            let r = wait::bit(
                hal,
                Wait::RxQueueDisable,
                &self.regs,
                rxdctl(i),
                Rxdctl::ENABLE,
                false,
                self.cfg.timeouts.rx_queue_disable,
            )
            .await;
            hw::ignore(hal, Wait::RxQueueDisable, r);
        }
        hw.sleep(self.cfg.timeouts.down_settle).await;
        self.irq_disable();
        for i in 0..queues {
            hw.write(txdctl(i), Txdctl(0).with(Txdctl::SWFLSH, 1));
        }
        hw.modify(DMATXCTL, |v| v & !val::DMATXCTL_TE);
        self.link = LinkState::default();
        self.need_link_update = false;
        lifecycle::enter(hal, &mut self.state, State::Down);
    }

    // ------------------------------------------------------------------
    // Interrupts
    // ------------------------------------------------------------------

    /// `ixgbe_setup_gpie()`: MSI-X mode, PBA support, other-clear disable
    /// and auto-mask with MSI-X (`EIAM_EX` all ones), `EIAM` on the queue
    /// causes otherwise; the MAC's SDP enables.
    pub fn setup_gpie(&self) {
        let mut g = Gpie(0);
        if self.cfg.int_mode == IntMode::MsiX {
            g = g
                .with(Gpie::MSIX_MODE, 1)
                .with(Gpie::PBA_SUPPORT, 1)
                .with(Gpie::OCD, 1)
                .with(Gpie::EIAME, 1);
            self.regs.write(eiam_ex(0), u32::MAX);
            self.regs.write(eiam_ex(1), u32::MAX);
        } else {
            self.regs.write(regs::EIAM, eicr::RTX_QUEUE);
        }
        self.regs.write(GPIE, Gpie(g.0 | self.info.gpie_sdp));
    }

    /// `ixgbe_set_ivar()` for a queue vector: route `rx`/`tx` (hardware
    /// queue indices) to MSI-X `vector` and program its `EITR` with the
    /// initial interval (`ixgbe_write_eitr()`).
    pub fn assign_vector(&mut self, vector: u16, rx: Option<u16>, tx: Option<u16>) -> Result<()> {
        if vector >= self.info.msix_vectors {
            return Err(Invalid::VectorIndex(vector).into());
        }
        for (q, dir) in [(rx, Direction::Rx), (tx, Direction::Tx)] {
            if let Some(q) = q {
                if q >= self.info.max_queues {
                    return Err(Invalid::QueueIndex(q).into());
                }
                write_ivar(&self.regs, ivar_entry(q as u8, dir), vector as u8);
            }
        }
        let itr = if rx.is_some() { ITR_20K } else { irq::ITR_12K };
        self.regs.write(eitr(usize::from(vector)), eitr_value(itr));
        Ok(())
    }

    /// `ixgbe_configure_msix()`'s tail: the other causes on `vector`, its
    /// `EITR` (1950), and `EIAC` for every queue vector.
    pub fn configure_msix_other(&mut self, vector: u16) {
        write_ivar(&self.regs, ivar_misc_entry(1), vector as u8);
        self.regs.write(eitr(usize::from(vector)), OTHER_EITR);
        self.regs.write(EIAC, EIAC_MSIX);
    }

    /// `ixgbe_irq_enable()`: the non-queue causes (`LSC` unless a link
    /// update is pending) and, with `queues`, every queue vector.
    pub fn irq_enable(&self, queues: bool) {
        let m = if self.need_link_update && self.link_check_since.is_some() {
            self.eims_other & !eicr::LSC
        } else {
            self.eims_other
        };
        self.regs.write(EIMS, m);
        if queues {
            self.regs.write(eims_ex(0), u32::MAX);
            self.regs.write(eims_ex(1), u32::MAX);
        }
    }

    /// `ixgbe_irq_disable()` on 82599+: mask the non-queue causes and
    /// every queue vector.
    pub fn irq_disable(&self) {
        self.regs.write(EIMC, 0xFFFF_0000);
        self.regs.write(eimc_ex(0), u32::MAX);
        self.regs.write(eimc_ex(1), u32::MAX);
        let _ = self.regs.read(STATUS);
    }

    /// The interrupt context's handle (register handle, mode, MAC and the
    /// non-queue mask fixed now).
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle::new(
            self.regs.clone(),
            self.cfg.int_mode,
            self.info.mac,
            self.eims_other,
        )
    }

    /// Apply what [`IrqHandle::take_irq`] found: a link change asks the
    /// watchdog to look (`ixgbe_check_lsc()`), a module event to search
    /// for the module (`ixgbe_check_sfp_event()`). Returns true when the
    /// caller should run the watchdog now. `reset_required` (ECC) asks
    /// for down, reset, configure, up.
    pub fn on_irq(&mut self, ev: IrqEvents) -> bool {
        if ev.link_change {
            self.need_link_update = true;
            self.link_check_since = None;
        }
        if ev.module_change && self.cfg.board.quirks.contains(Quirks::SFP_CAGE) {
            self.sfp_needs_reset = true;
            self.sfp_search = true;
            self.sfp_poll_at = None;
        }
        if ev.multispeed {
            self.need_link_config = true;
        }
        ev.link_change || ev.module_change || ev.multispeed
    }

    // ------------------------------------------------------------------
    // Watchdog (the service task)
    // ------------------------------------------------------------------

    /// One run of `ixgbe_service_task()`'s link half, as a step the caller
    /// schedules: SFP detection (`ixgbe_sfp_detection_subtask()`, at most
    /// every `sfp_poll`), SFP link configuration
    /// (`ixgbe_sfp_link_config_subtask()`), then the link update
    /// (`ixgbe_watchdog_update_link()`: `LINKS`; `LSC` re-armed once the
    /// link is up or `try_link` passed) and the carrier transition.
    /// Returns what changed and when to run again (100 ms while a link
    /// update is pending, 2 s otherwise).
    pub async fn watchdog<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<(LinkEvent, Instant)> {
        let t = self.cfg.timeouts;
        // ixgbe_service_task(): "if (ixgbe_removed(...))" nothing more.
        if self.regs.read(STATUS).is_all_ones() {
            return Err(Error::Gone);
        }
        if self.sfp_search || self.sfp_needs_reset {
            self.sfp_detection(hal).await?;
        }
        if self.need_link_config {
            self.sfp_link_config(hal).await?;
        }
        let now = hal.now();
        let mut status = LinkStatus {
            up: self.link.up,
            speed: self.link.speed,
        };
        if self.need_link_update {
            let since = *self.link_check_since.get_or_insert(now);
            let hw = Self::hw(&self.regs, &t, &self.info, hal);
            status = link::check_link(&hw, self.ten_meg_capable())?;
            if status.up || now.since(since) >= t.try_link {
                self.need_link_update = false;
                self.regs.write(EIMS, eicr::LSC);
                // IXGBE_WRITE_FLUSH; ixgbe_read_reg() notices a removed device.
                if self.regs.read(STATUS).is_all_ones() {
                    return Err(Error::Gone);
                }
            }
        }
        let next = now.saturating_add(if self.need_link_update {
            t.service_fast
        } else {
            t.service
        });
        let ev = if status.up && !self.link.up {
            log!(
                hal,
                Info,
                "NIC Link is Up {}, Flow Control: None",
                status.speed.map_or(0, Speed::mbps)
            );
            LinkEvent::Up {
                speed: status.speed,
            }
        } else if !status.up && self.link.up {
            log!(hal, Info, "NIC Link is Down");
            LinkEvent::Down
        } else {
            LinkEvent::NoChange
        };
        self.link = if status.up {
            LinkState {
                up: true,
                speed: status.speed,
            }
        } else {
            LinkState::default()
        };
        Ok((ev, next))
    }

    /// `ixgbe_sfp_detection_subtask()`.
    async fn sfp_detection<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let now = hal.now();
        if self.sfp_poll_at.is_some_and(|at| at > now) {
            return Ok(());
        }
        self.sfp_poll_at = Some(now.saturating_add(self.cfg.timeouts.sfp_poll));
        match self.identify_sfp(hal).await {
            Ok(()) => {}
            Err(Error::Device(Fault::SfpNotPresent)) => {
                // "If no cable is present, then we need to reset the next
                // time we find a good cable."
                self.sfp_needs_reset = true;
                return Ok(());
            }
            Err(Error::Gone) => return Err(Error::Gone),
            Err(e) => {
                log!(hal, Error, "unsupported SFP+ module: {e}");
                return Ok(());
            }
        }
        if !self.sfp_needs_reset {
            return Ok(());
        }
        self.sfp_needs_reset = false;
        // "A module may be identified correctly, but the EEPROM may not
        // have support for that module."
        if self.cfg.board.link == LinkKind::Sfp82599 {
            match self.setup_sfp(hal).await {
                Ok(()) => {}
                Err(Error::Gone) => return Err(Error::Gone),
                Err(e) => {
                    log!(hal, Error, "SFP+ setup failed: {e}");
                    return Ok(());
                }
            }
        }
        self.need_link_config = true;
        log!(
            hal,
            Info,
            "detected SFP+: {}",
            self.phy.sfp.map_or(0xFFFF, |m| m.sfp_type())
        );
        Ok(())
    }

    /// `ixgbe_sfp_link_config_subtask()`: the highest capable speed
    /// (10G when it does not autonegotiate) through
    /// `ixgbe_setup_mac_link_82599()`, waiting for autonegotiation.
    async fn sfp_link_config<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.need_link_config = false;
        if self.cfg.board.link != LinkKind::Sfp82599 {
            return Ok(());
        }
        let module = self.phy.sfp;
        let kind: Option<SfpKind> = module.and_then(|m| m.kind);
        let multispeed = module.is_some_and(|m| m.multispeed);
        let Self {
            regs,
            cfg,
            info,
            sem,
            autoc,
            ..
        } = self;
        let hw = Self::hw(regs, &cfg.timeouts, info, hal);
        let orig = autoc.orig.map_or_else(|| hw.read(AUTOC), |(a, _)| a);
        let (cap, autoneg) =
            link::autoc_capabilities(orig, kind, multispeed).map_err(Error::Device)?;
        let speed = if !autoneg && cap.contains(LinkSpeeds::G10) {
            LinkSpeeds::G10
        } else {
            LinkSpeeds(cap.0 & (LinkSpeeds::G10.0 | LinkSpeeds::G1.0))
        };
        let r = autoc
            .setup_mac_link(&hw, sem, speed, kind, multispeed, true)
            .await;
        self.need_link_update = true;
        self.link_check_since = None;
        match r {
            Err(Error::Gone) => Err(Error::Gone),
            Err(e) => {
                log!(hal, Error, "SFP+ link setup: {e}");
                Ok(())
            }
            Ok(()) => Ok(()),
        }
    }

    /// `ixgbe_check_mac_link_generic()` now, without the watchdog's
    /// bookkeeping.
    pub fn check_link<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<LinkStatus> {
        let hw = Self::hw(&self.regs, &self.cfg.timeouts, &self.info, hal);
        link::check_link(&hw, self.ten_meg_capable())
    }

    // ------------------------------------------------------------------
    // Statistics
    // ------------------------------------------------------------------

    /// The register half of `ixgbe_update_stats()`: `CRCERRS`, the
    /// per-packet-buffer `MPC` and priority flow counters, the per-queue
    /// counters, `GPRC` less the missed packets ("work around hardware
    /// counting issue"), the octet and flow-control block, the tail, and
    /// the error counters Linux reads elsewhere. [`Error::Gone`] (counters
    /// untouched) if `STATUS` reads all ones before or after.
    pub fn update_stats(&mut self) -> Result<()> {
        let gone = || self.regs.read(STATUS).is_all_ones();
        if gone() {
            return Err(Error::Gone);
        }
        let rd = |o: usize| self.regs.read32(o);
        let mut s = self.stats;
        s.crcerrs += u64::from(rd(regs::stats::CRCERRS));
        let mut missed = 0u64;
        for (i, m) in s.mpc.iter_mut().enumerate() {
            let mpc = u64::from(rd(regs::stats::mpc(i)));
            missed += mpc;
            *m += mpc;
        }
        for i in 0..16 {
            s.qptc[i] += u64::from(rd(regs::stats::qptc(i)));
            s.qprc[i] += u64::from(rd(regs::stats::qprc(i)));
            s.qbtc[i] += u64::from(rd(regs::stats::qbtc_l(i)));
            let _ = rd(regs::stats::qbtc_h(i));
            s.qbrc[i] += u64::from(rd(regs::stats::qbrc_l(i)));
            let _ = rd(regs::stats::qbrc_h(i));
        }
        s.gprc = (s.gprc + u64::from(rd(regs::stats::GPRC))).saturating_sub(missed);
        for i in 0..16 {
            s.rx_no_dma_resources += u64::from(rd(regs::stats::qprdc(i)));
        }
        intel_eth::stats::accumulate(&mut s, stats::OCTETS, rd);
        intel_eth::stats::accumulate(&mut s, stats::TAIL, rd);
        intel_eth::stats::accumulate(&mut s, stats::EXTRA, rd);
        if gone() {
            return Err(Error::Gone);
        }
        self.stats = s;
        Ok(())
    }

    /// `STATUS`, for a liveness check.
    #[must_use]
    pub fn status(&self) -> Status {
        self.regs.read(STATUS)
    }

    /// Mark the controller failed (a Tx hang, an ECC error); the next
    /// step is [`reset`](Self::reset).
    pub fn mark_failed<H: Diag + ?Sized>(&mut self, hal: &H) {
        lifecycle::enter(hal, &mut self.state, State::Failed);
    }
}

/// `ixgbe_disable_rx_generic()`: clear `RXCTRL.RXEN`.
fn disable_rx<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) {
    let r = hw.read(RXCTRL);
    if r.is_set(Rxctrl::RXEN) && !r.is_all_ones() {
        hw.write(RXCTRL, r.without(Rxctrl::RXEN));
    }
}

/// `ixgbe_clear_hw_cntrs_generic()` for 82599+: read every counter once.
fn clear_hw_cntrs<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) {
    use crate::regs::stats as r;
    let rd = |o: usize| {
        let _ = hw.regs.read32(o);
    };
    for o in [r::CRCERRS, r::ILLERRC, r::ERRBC, r::MSPDC] {
        rd(o);
    }
    for i in 0..8 {
        rd(r::mpc(i));
    }
    for o in [
        r::MLFC,
        r::MRFC,
        r::RLEC,
        r::LXONTXC,
        r::LXOFFTXC,
        r::LXONRXCNT,
        r::LXOFFRXCNT,
        r::PRC64,
        r::PRC127,
        r::PRC255,
        r::PRC511,
        r::PRC1023,
        r::PRC1522,
        r::GPRC,
        r::BPRC,
        r::MPRC,
        r::GPTC,
        r::GORCL,
        r::GORCH,
        r::GOTCL,
        r::GOTCH,
        r::RUC,
        r::RFC,
        r::ROC,
        r::RJC,
        r::MNGPRC,
        r::MNGPDC,
        r::MNGPTC,
        r::TORL,
        r::TORH,
        r::TPR,
        r::TPT,
        r::PTC64,
        r::PTC127,
        r::PTC255,
        r::PTC511,
        r::PTC1023,
        r::PTC1522,
        r::MPTC,
        r::BPTC,
    ] {
        rd(o);
    }
    for i in 0..16 {
        for o in [
            r::qprc(i),
            r::qptc(i),
            r::qbrc_l(i),
            r::qbrc_h(i),
            r::qbtc_l(i),
            r::qbtc_h(i),
            r::qprdc(i),
        ] {
            rd(o);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::dev_id;

    #[test]
    fn config_defaults_follow_ixgbe_sw_init() {
        let key = |d| PciKey::new(hw::PciId::new(quirks::VENDOR_INTEL, d));
        let c = Config::for_pci(key(dev_id::I82599_SFP)).unwrap();
        assert_eq!(c.max_frame_size(), 1518);
        assert_eq!(
            (c.rx_buffer_len, c.int_mode, c.rss_queues),
            (2048, IntMode::MsiX, 1)
        );
        assert!(Config::for_pci(key(0x10B6)).is_none(), "82598 is not ours");
        assert!(Config::for_pci(PciKey::new(hw::PciId::new(0x1af4, 0x1000))).is_none());
        let mut j = c;
        j.mtu = 9000;
        assert_eq!(j.max_frame_size(), 9018);
        assert_eq!(Timeouts::LINUX.swfw_sync.limit, ms(1000));
    }
}
