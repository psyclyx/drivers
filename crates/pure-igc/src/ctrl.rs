//! The control path: probe, reset, configuration, interrupts, the link
//! watchdog, power, statistics (Linux `igc_main.c`: `igc_probe()`,
//! `igc_reset()`, `igc_power_up_link()`, `igc_get_hw_control()`,
//! `igc_release_hw_control()`, `igc_configure()`,
//! `igc_configure_tx_ring()`, `igc_configure_rx_ring()`,
//! `igc_setup_mrqc()`, `igc_setup_rctl()`, `igc_setup_tctl()`,
//! `igc_set_rx_mode()`, `igc_add_mac_filter()`, `igc_del_mac_filter()`,
//! `igc_set_mac()`, `igc_vlan_mode()`, `igc_up()`, `igc_down()`,
//! `igc_configure_msix()`, `igc_assign_vector()`, `igc_irq_enable()`,
//! `igc_irq_disable()`, `igc_intr()`, `igc_intr_msi()`,
//! `igc_msix_other()`, `igc_ring_irq_enable()`, `igc_has_link()`,
//! `igc_watchdog_task()`, `igc_update_stats()`, `igc_disable_tx_ring_hw()`;
//! `igc_base.c`: `igc_reset_hw_base()`, `igc_init_hw_base()`,
//! `igc_setup_copper_link_base()`, `igc_init_phy_params_base()`,
//! `igc_rx_fifo_flush_base()`, `igc_power_down_phy_copper_base()`;
//! `igc_mac.c`: `igc_setup_link()`, `igc_check_for_copper_link()`,
//! `igc_config_fc_after_link_up()`; `igc_phy.c`: `igc_setup_copper_link()`;
//! `igc_tsn.c`: `igc_tsn_disable_offload()`).
//!
//! Every `async fn` yields only through `Hal::sleep`; every bound is in
//! [`Timeouts`].
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `igc_probe()` up to `get_invariants` (register reads only) |
//! | [`Controller::init_pci`] | `pci_disable_link_state(pdev, PCIE_LINK_STATE_L1_2)` on I226 |
//! | [`Controller::probe`] | the hardware half of `igc_probe()`: PHY params, `reset_hw`, NVM checksum, MAC address, `RXPBS`/`TXPBS`, `igc_reset()`, `DRV_LOAD`, EEE off |
//! | [`Controller::reset`] | `igc_reset()` |
//! | [`Controller::configure`] | `igc_configure()` for one queue pair |
//! | [`Controller::up`] / [`Controller::down`] | `igc_up()` after `igc_configure()` / `igc_down()` up to its reset |
//! | [`Controller::watchdog`] | the link half of `igc_watchdog_task()` |
//! | [`Controller::handle_icr`] | the top of `igc_intr()` / `igc_intr_msi()` / `igc_msix_other()` |

use core::time::Duration;

use pure_hw::{Hal, Instant, Mmio, PciConfig, PciId, log};

use crate::eee::{self, EeeAdvertise, EeeStatus};
use crate::error::{Error, Invalid, Wait};
use crate::hw::Hw;
pub use crate::hw::Timeouts;
use crate::irq::{self, IntMode, IrqEvents, LatencyRange};
use crate::mac::{Duplex, FcMode, FilterType, Mac, Speed};
use crate::nvm::{Nvm, is_valid_ether_addr};
use crate::phy::{ForcedSpeedDuplex, Phy, advertise, mii, reg as pr};
use crate::quirks::{self, BoardInfo, Quirks};
use crate::regs::{
    self, CTRL, CTRL_EXT, Ctrl, CtrlExt, DTXMXPKTSZ, EECD, EEER, EIAC, EIAM, EICS, EIMC, EIMS,
    Eeer, GPIE, GTXOFFSET, Gpie, IAM, ICR, ICS, IMC, IMS, IVAR_MISC, Icr, MANC, MAX_QUEUES,
    QBVCYCLET, QBVCYCLET_S, RAR_ENTRIES, RCTL, RETX_CTL, RFCTL, RLPML, RXPBS, Rah, Rctl, Rxdctl,
    STATUS, Srrctl, TCTL, TQAVCTRL, TXARB, TXPBS, Tctl, Txdctl, VET, eitr, endqt, rah, ral, rdbah,
    rdbal, rdh, rdlen, rdt, rqdpc, rxdctl, srrctl, stats as sreg, stqt, tdbah, tdbal, tdh, tdlen,
    tdt, txdctl, txqctl, val,
};
use crate::rss;
use crate::rx::{self, RxOptions, RxQueue};
use crate::sem::Semaphore;
use crate::stats::HwStats;
use crate::tx::TxQueue;

/// `ETH_DATA_LEN`.
pub const ETH_DATA_LEN: u32 = 1500;
/// `ETH_MIN_MTU`.
pub const MIN_MTU: u32 = 68;
/// `MAX_STD_JUMBO_FRAME_SIZE`: the largest MTU.
pub const MAX_MTU: u32 = 9216;
/// `ETH_HLEN + ETH_FCS_LEN + VLAN_HLEN` (`igc_sw_init()`).
pub const FRAME_OVERHEAD: u32 = 14 + 4 + 4;
/// `IGC_MAX_FRAME_BUILD_SKB` with 4 KiB pages on x86-64
/// (`SKB_WITH_OVERHEAD(2048) - IGC_SKB_PAD - IGC_TS_HDR_LEN`): the
/// `RLPML` for standard frames.
pub const MAX_FRAME_BUILD_SKB: u32 = 1648;
/// `IGC_DEFAULT_ITR`: dynamic conservative moderation.
pub const DEFAULT_ITR: u32 = 3;
/// `IGC_RXDCTL_PTHRESH`.
const RX_PTHRESH: u32 = 8;
/// `IGC_RXDCTL_HTHRESH`.
const RX_HTHRESH: u32 = 8;
/// `IGC_RXDCTL_WTHRESH`.
const RX_WTHRESH: u32 = 4;
/// `igc_configure_tx_ring()`'s `PTHRESH(8) | HTHRESH(1) | WTHRESH(16)`.
const TX_PTHRESH: u32 = 8;
const TX_HTHRESH: u32 = 1;
const TX_WTHRESH: u32 = 16;
/// `PCI_EXT_CAP_ID_L1SS`.
const PCI_EXT_CAP_ID_L1SS: u16 = 0x1E;
/// `PCI_L1SS_CTL1`.
const PCI_L1SS_CTL1: u16 = 0x08;
/// `PCI_L1SS_CTL1_PCIPM_L1_2 | PCI_L1SS_CTL1_ASPM_L1_2`.
const PCI_L1SS_CTL1_L1_2: u32 = 0x1 | 0x4;
/// The RSS key used unless the caller gives one. Linux fills it with
/// random bytes (`netdev_rss_key_fill()`); this is the Microsoft
/// verification key, so hashes are reproducible.
pub const DEFAULT_RSS_KEY: [u8; rss::KEY_BYTES] = [
    0x6d, 0x5a, 0x56, 0xda, 0x25, 0x5b, 0x0e, 0xc2, 0x41, 0x67, 0x25, 0x3d, 0x43, 0xa3, 0x8f, 0xb0,
    0xd0, 0xca, 0x2b, 0xcb, 0xae, 0x7b, 0x30, 0xb4, 0x77, 0xcb, 0x2d, 0xa3, 0x80, 0x30, 0xf2, 0x0c,
    0x6a, 0x42, 0xb7, 0x3b, 0xbe, 0xac, 0x01, 0xfa,
];

/// Caller-supplied configuration (`igc_sw_init()` and `igc_probe()`
/// defaults, ethtool knobs).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The PCI identity.
    pub pci_id: PciId,
    /// The `igc_pci_tbl` row and per-id flags.
    pub board: BoardInfo,
    /// Wait bounds.
    pub timeouts: Timeouts,
    /// MTU (68..=9216).
    pub mtu: u32,
    /// Rx buffer size (`IGC_RXBUFFER_2048`).
    pub rx_buffer_len: u32,
    /// `rx_itr_setting`/`tx_itr_setting` (`IGC_DEFAULT_ITR`).
    pub itr_setting: u32,
    /// Requested flow control (`igc_fc_default` resolves to full).
    pub fc: FcMode,
    /// Autonegotiate (`mac.autoneg_enabled`).
    pub autoneg: bool,
    /// Advertisement (`ADVERTISE_*`; `igc_probe()` sets 0xAF).
    pub autoneg_advertised: u16,
    /// Forced speed/duplex when `autoneg` is off.
    pub forced_speed_duplex: ForcedSpeedDuplex,
    /// Interrupt mode.
    pub int_mode: IntMode,
    /// Deliver bad frames (`NETIF_F_RXALL`).
    pub rx_all: bool,
    /// Report RSS hashes (`NETIF_F_RXHASH`).
    pub rx_hash: bool,
    /// Report checksum verdicts (`NETIF_F_RXCSUM`).
    pub rx_csum: bool,
    /// Strip VLAN tags (`NETIF_F_HW_VLAN_CTAG_RX`, on by default).
    pub vlan_strip: bool,
    /// RSS queues (`adapter->rss_queues`, 1..=4).
    pub rss_queues: u8,
    /// RSS key.
    pub rss_key: [u8; rss::KEY_BYTES],
    /// Hash UDP over IPv4 / IPv6 (`IGC_FLAG_RSS_FIELD_IPV4_UDP`/`_IPV6_UDP`).
    pub rss_udp: (bool, bool),
    /// Energy Efficient Ethernet (`dev_spec._base.eee_enable`; `igc_probe()`
    /// turns it off: "Disable EEE for internal PHY devices").
    pub eee: bool,
}

impl Config {
    /// [`for_pci`](Self::for_pci) with the id read from configuration space.
    pub fn for_pci_config<C: PciConfig + ?Sized>(cfg: &C) -> Result<Self, Error> {
        Self::for_pci(PciId::read_from(cfg))
    }

    /// Linux's defaults for a device in `igc_pci_tbl`.
    pub fn for_pci(pci_id: PciId) -> Result<Self, Error> {
        let board = quirks::board_for(pci_id).ok_or(Invalid::UnknownDevice(pci_id))?;
        Ok(Self {
            pci_id,
            board,
            timeouts: Timeouts::LINUX,
            mtu: ETH_DATA_LEN,
            rx_buffer_len: rx::DEFAULT_BUFFER_LEN,
            itr_setting: DEFAULT_ITR,
            fc: FcMode::Default,
            autoneg: true,
            autoneg_advertised: advertise::ALL_2500,
            forced_speed_duplex: ForcedSpeedDuplex::Full100,
            int_mode: IntMode::MsiX,
            rx_all: false,
            rx_hash: true,
            rx_csum: true,
            vlan_strip: true,
            rss_queues: 1,
            rss_key: DEFAULT_RSS_KEY,
            rss_udp: (false, false),
            eee: false,
        })
    }

    /// `adapter->max_frame_size = mtu + ETH_HLEN + ETH_FCS_LEN + VLAN_HLEN`.
    #[must_use]
    pub const fn max_frame_size(&self) -> u32 {
        self.mtu + FRAME_OVERHEAD
    }

    /// Reject what Linux's knobs would.
    pub fn validate(&self) -> Result<(), Error> {
        if !(MIN_MTU..=MAX_MTU).contains(&self.mtu) {
            return Err(Invalid::Mtu(self.mtu).into());
        }
        if self.rss_queues == 0 || usize::from(self.rss_queues) > MAX_QUEUES {
            return Err(Invalid::RssQueues(self.rss_queues).into());
        }
        if rx::bsizepkt(self.rx_buffer_len).is_none() {
            return Err(Invalid::RxBufferSize(self.rx_buffer_len).into());
        }
        if self.autoneg && self.autoneg_advertised & advertise::ALL_2500 == 0 {
            return Err(Invalid::SpeedDuplex(self.autoneg_advertised).into());
        }
        Ok(())
    }
}

/// Where the controller is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; registers only read.
    New,
    /// Probed or reset; rings not configured.
    Reset,
    /// Configured and interrupts enabled.
    Up,
    /// Quiesced by [`Controller::down`].
    Down,
    /// A sequence failed; reset again.
    Failed,
}

/// Link state as the watchdog last reported it (`netif_carrier_ok`,
/// `link_speed`, `link_duplex`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LinkState {
    /// Carrier on.
    pub up: bool,
    /// Speed when up.
    pub speed: Option<Speed>,
    /// Duplex when up.
    pub duplex: Option<Duplex>,
}

/// What a watchdog tick found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkEvent {
    /// Nothing changed.
    NoChange,
    /// Carrier on.
    Up {
        /// Speed.
        speed: Speed,
        /// Duplex.
        duplex: Duplex,
    },
    /// Carrier off. If a Tx queue still has work
    /// ([`TxQueue::has_pending_work`]), Linux schedules a reset ("We've
    /// lost link, so the controller stops DMA").
    Down,
}

/// Receive filtering (`igc_set_rx_mode()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxMode<'a> {
    /// `IFF_PROMISC`.
    pub promiscuous: bool,
    /// `IFF_ALLMULTI`.
    pub all_multicast: bool,
    /// Multicast addresses for the MTA.
    pub multicast: &'a [[u8; 6]],
    /// Secondary unicast addresses (`__dev_uc_sync` → `igc_uc_sync`).
    pub unicast: &'a [[u8; 6]],
}

/// The I225/I226 controller: registers, the MAC/PHY/NVM components and
/// control-path state. See the [crate docs](crate) for ownership.
pub struct Controller<H: Hal> {
    regs: H::Mmio,
    cfg: Config,
    mac: Mac,
    phy: Phy,
    nvm: Nvm,
    sem: Semaphore,
    link: LinkState,
    state: State,
    eee_enabled: bool,
    eims_enable_mask: u32,
    eims_other: u32,
    itr_val: u32,
    itr_ranges: (LatencyRange, LatencyRange),
    tx_timeout_factor: u8,
    /// `IGC_FLAG_NEED_LINK_UPDATE` with `link_check_timeout`.
    link_check_since: Option<Instant>,
    stats: HwStats,
}

impl<H: Hal> Controller<H> {
    /// Attach: read `STATUS` and `EECD` (the function number, the NVM
    /// geometry and flash presence; `igc_init_nvm_params_base()` fails a
    /// read of all ones with `-ENXIO`). Writes nothing.
    pub fn new(regs: H::Mmio, cfg: Config) -> Result<Self, Error> {
        cfg.validate()?;
        let status = regs.read(STATUS);
        let eecd = regs.read(EECD);
        if status.0 == u32::MAX || eecd.0 == u32::MAX {
            return Err(Error::ControllerGone);
        }
        let nvm = Nvm::probe(eecd);
        let mut mac = Mac::new();
        mac.autoneg = cfg.autoneg;
        mac.forced_speed_duplex = cfg.forced_speed_duplex;
        mac.fc.requested_mode = cfg.fc;
        mac.fc.current_mode = cfg.fc;
        let mut phy = Phy::new();
        phy.autoneg_advertised = cfg.autoneg_advertised;
        Ok(Self {
            regs,
            cfg,
            mac,
            phy,
            nvm,
            sem: Semaphore::new(nvm.word_size),
            link: LinkState::default(),
            state: State::New,
            eee_enabled: cfg.eee,
            eims_enable_mask: 0,
            eims_other: 0,
            itr_val: irq::initial_itr(cfg.itr_setting),
            itr_ranges: (LatencyRange::Lowest, LatencyRange::Lowest),
            tx_timeout_factor: 1,
            link_check_since: None,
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
    /// The board.
    #[must_use]
    pub const fn board(&self) -> &BoardInfo {
        &self.cfg.board
    }
    /// The per-id flags.
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.cfg.board.quirks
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
    /// The semaphore state.
    #[must_use]
    pub const fn semaphore(&self) -> &Semaphore {
        &self.sem
    }
    /// Lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The link as last reported.
    #[must_use]
    pub const fn link(&self) -> LinkState {
        self.link
    }
    /// Accumulated hardware counters.
    #[must_use]
    pub const fn stats(&self) -> &HwStats {
        &self.stats
    }
    /// EEE enabled?
    #[must_use]
    pub const fn eee_enabled(&self) -> bool {
        self.eee_enabled
    }
    /// BAR0.
    pub fn mmio(&self) -> &H::Mmio {
        &self.regs
    }
    /// A second register handle for a [`TxQueue`]/[`RxQueue`].
    pub fn mmio_handle(&self) -> H::Mmio
    where
        H::Mmio: Clone,
    {
        self.regs.clone()
    }
    /// `adapter->max_frame_size`.
    #[must_use]
    pub const fn max_frame_size(&self) -> u32 {
        self.cfg.max_frame_size()
    }
    /// `adapter->eims_enable_mask`.
    #[must_use]
    pub const fn eims_enable_mask(&self) -> u32 {
        self.eims_enable_mask
    }
    /// The queue vector's interval (`q_vector->itr_val`).
    #[must_use]
    pub const fn itr_val(&self) -> u32 {
        self.itr_val
    }
    /// `tx_timeout_factor` (14 at 10 Mb/s, else 1).
    #[must_use]
    pub const fn tx_timeout_factor(&self) -> u8 {
        self.tx_timeout_factor
    }
    /// When to run the watchdog next: 1 s while debouncing a link change
    /// (`IGC_FLAG_NEED_LINK_UPDATE`), else 2 s.
    #[must_use]
    pub const fn next_watchdog(&self) -> Duration {
        if self.link_check_since.is_some() {
            Duration::from_secs(1)
        } else {
            Duration::from_secs(2)
        }
    }
    /// The options an [`RxQueue`] needs.
    #[must_use]
    pub const fn rx_options(&self) -> RxOptions {
        RxOptions {
            buffer_len: self.cfg.rx_buffer_len,
            accept_errors: self.cfg.rx_all,
            rx_csum: self.cfg.rx_csum,
            rx_hash: self.cfg.rx_hash,
            vlan_strip: self.cfg.vlan_strip,
        }
    }
    /// Bytes of descriptor memory for `count` descriptors.
    #[must_use]
    pub const fn ring_bytes(count: u32) -> usize {
        count as usize * crate::wire::DESC_SIZE
    }

    // ------------------------------------------------------------------
    // Configuration space
    // ------------------------------------------------------------------

    /// What `igc_probe()` does to configuration space: on I226, "Disable
    /// ASPM L1.2 on I226 devices to avoid packet loss"
    /// (`pci_disable_link_state(pdev, PCIE_LINK_STATE_L1_2)`): clear the
    /// PCI-PM and ASPM L1.2 enables in this function's L1 PM Substates
    /// capability. The upstream port's half belongs to the caller's PCIe
    /// core (`Quirks::DISABLE_ASPM_L1_2` tells it). Returns whether
    /// anything was written.
    pub fn init_pci<C: PciConfig + ?Sized>(&self, pci: &C) -> bool {
        if !self.quirks().contains(Quirks::DISABLE_ASPM_L1_2) {
            return false;
        }
        let Some(cap) = find_ext_capability(pci, PCI_EXT_CAP_ID_L1SS) else {
            return false;
        };
        let off = cap + PCI_L1SS_CTL1;
        let v = pci.read32(off);
        if v & PCI_L1SS_CTL1_L1_2 == 0 {
            return false;
        }
        pci.write32(off, v & !PCI_L1SS_CTL1_L1_2);
        true
    }

    // ------------------------------------------------------------------
    // Probe and reset
    // ------------------------------------------------------------------

    /// The hardware half of `igc_probe()`, in Linux's order:
    /// `igc_init_phy_params_base()` (a PHY reset "Several people have
    /// reported firmware leaving the PHY's page select register set to
    /// something other than the default", the id, a link check),
    /// `reset_hw` ("before reading the NVM, reset the controller"), the
    /// NVM checksum when flash is present, the MAC address
    /// (`platform_mac` first, as `eth_platform_get_mac_address()`, else
    /// `RAR[0]`), the packet buffer split, `igc_reset()`, `DRV_LOAD`, and
    /// EEE off. Returns the station address.
    pub async fn probe(
        &mut self,
        hal: &H,
        platform_mac: Option<[u8; 6]>,
    ) -> Result<[u8; 6], Error> {
        let r = self.probe_inner(hal, platform_mac).await;
        self.state = if r.is_ok() {
            State::Reset
        } else {
            State::Failed
        };
        r
    }

    async fn probe_inner(
        &mut self,
        hal: &H,
        platform_mac: Option<[u8; 6]>,
    ) -> Result<[u8; 6], Error> {
        {
            let Self {
                regs,
                cfg,
                mac,
                phy,
                sem,
                ..
            } = self;
            let hw = Hw::new(hal, regs, &cfg.timeouts);
            if hw.is_gone() {
                return Err(Error::ControllerGone);
            }
            // igc_init_phy_params_base(): a failed PHY reset fails
            // get_invariants and with it the probe.
            if let Err(e) = phy.hw_reset(&hw, sem).await {
                log!(hal, Debug, "igc: Error resetting the PHY: {e}");
                return Err(e);
            }
            phy.get_phy_id(&hw, sem).await?;
            let _ = Self::check_for_copper_link(&hw, mac, phy, sem, false).await;
            Self::reset_hw(&hw).await?;
        }
        if self.nvm.flash {
            self.validate_nvm_checksum(hal).await?;
        }
        let addr = if let Some(a) = platform_mac {
            a
        } else {
            let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
            Nvm::read_mac_addr_rar0(&hw)
        };
        self.mac.perm_addr = addr;
        self.mac.addr = addr;
        if !is_valid_ether_addr(&addr) {
            log!(hal, Error, "igc: Invalid MAC Address");
            return Err(Error::InvalidMacAddress(addr));
        }
        {
            let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
            // configure RXPBSIZE and TXPBSIZE
            hw.write(RXPBS, val::RXPBSIZE_EXP_BMC_DEFAULT);
            hw.write(TXPBS, val::TXPBSIZE_DEFAULT);
        }
        self.reset_inner(hal).await?;
        self.get_hw_control(hal);
        // "Disable EEE for internal PHY devices"
        self.eee_enabled = false;
        {
            let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
            eee::set_eee(&hw, false, EeeAdvertise::NONE);
        }
        let fw = {
            let Self {
                regs,
                cfg,
                phy,
                sem,
                ..
            } = self;
            let hw = Hw::new(hal, regs, &cfg.timeouts);
            phy.fw_version(&hw, sem).await.unwrap_or(0)
        };
        log!(
            hal,
            Info,
            "igc: {} {:?} PHY {:#010x} rev {} fw {:#06x} NVM {} words{} quirks {:?} MAC {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
            self.cfg.pci_id,
            self.cfg.board.family,
            self.phy.id,
            self.phy.revision,
            fw,
            self.nvm.word_size,
            if self.nvm.flash { " flash" } else { "" },
            self.cfg.board.quirks,
            addr[0],
            addr[1],
            addr[2],
            addr[3],
            addr[4],
            addr[5]
        );
        Ok(addr)
    }

    /// `igc_reset()`: flow-control thresholds for the 34 KiB buffer,
    /// `reset_hw`, `init_hw` (address filters, link setup, counters), EEE
    /// per configuration, power the PHY down unless the interface is up,
    /// `VET`, and the TSN registers back to their idle defaults
    /// (`igc_tsn_reset()` → `igc_tsn_disable_offload()`).
    pub async fn reset(&mut self, hal: &H) -> Result<(), Error> {
        let r = self.reset_inner(hal).await;
        self.state = match (&r, self.state) {
            (Err(_), _) => State::Failed,
            (Ok(()), State::Up) => State::Up,
            (Ok(()), _) => State::Reset,
        };
        r
    }

    async fn reset_inner(&mut self, hal: &H) -> Result<(), Error> {
        let running = self.state == State::Up;
        let eee_enabled = self.eee_enabled;
        let Self {
            regs,
            cfg,
            mac,
            phy,
            sem,
            ..
        } = self;
        let hw = Hw::new(hal, regs, &cfg.timeouts);
        if hw.is_gone() {
            return Err(Error::ControllerGone);
        }
        let (high, low) = crate::mac::fc_thresholds(val::PBA_34K, cfg.max_frame_size());
        mac.fc.high_water = high;
        mac.fc.low_water = low;
        mac.fc.pause_time = 0xFFFF;
        mac.fc.send_xon = true;
        mac.fc.current_mode = mac.fc.requested_mode;
        Self::reset_hw(&hw).await?;
        if let Err(e) = Self::init_hw(&hw, mac, phy, sem).await {
            log!(hal, Error, "igc: Error on hardware initialization: {e}");
            if e == Error::ControllerGone {
                return Err(e);
            }
        }
        // Re-establish EEE setting
        eee::set_eee(&hw, eee_enabled, EeeAdvertise::ALL);
        if !running {
            Self::power_down_phy(&hw, mac, phy, sem).await?;
        }
        // Enable HW to recognize an 802.1Q VLAN Ethernet packet
        hw.write(VET, val::ETHERNET_IEEE_VLAN_TYPE);
        // igc_ptp_reset(): PTP is a gap (README).
        Self::tsn_disable_offload(&hw, cfg.board.quirks);
        self.link = LinkState::default();
        self.link_check_since = None;
        self.eims_enable_mask = 0;
        Ok(())
    }

    /// `igc_reset_hw_base()`: quiesce DMA (a stuck master is logged, not
    /// fatal), mask interrupts, stop Rx/Tx, settle, global reset, wait for
    /// the NVM auto-read (logged, not fatal: "This can happen in
    /// situations where there is no eeprom and prevents getting link"),
    /// clear interrupts.
    async fn reset_hw(hw: &Hw<'_, H>) -> Result<(), Error> {
        match Mac::disable_pcie_master(hw).await {
            Err(Error::ControllerGone) => return Err(Error::ControllerGone),
            Err(e) => log!(
                hw.hal,
                Debug,
                "igc: PCI-E Master disable polling has failed: {e}"
            ),
            Ok(()) => {}
        }
        // Masking off all interrupts
        hw.write(IMC, Icr(u32::MAX));
        hw.write(RCTL, Rctl(0));
        hw.write(TCTL, Tctl(0).with(Tctl::PSP, 1));
        hw.flush();
        hw.sleep(hw.t.after_tx_rx_disable).await;
        let ctrl = hw.read(CTRL);
        // Issuing a global reset to MAC
        hw.write(CTRL, ctrl.with(Ctrl::RST, 1));
        match Mac::get_auto_rd_done(hw).await {
            Err(Error::ControllerGone) => return Err(Error::ControllerGone),
            Err(e) => log!(hw.hal, Debug, "igc: Auto Read Done did not complete: {e}"),
            Ok(()) => {}
        }
        // Clear any pending interrupt events.
        hw.write(IMC, Icr(u32::MAX));
        let _ = hw.read(ICR);
        if hw.is_gone() {
            return Err(Error::ControllerGone);
        }
        Ok(())
    }

    /// `igc_init_hw_base()`.
    async fn init_hw(
        hw: &Hw<'_, H>,
        mac: &mut Mac,
        phy: &mut Phy,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        mac.init_rx_addrs(hw);
        // Zero out the Multicast HASH table (the UTA has no registers to
        // zero: uta_reg_count is 0 on igc)
        Mac::clear_mta(hw);
        let r = Self::setup_link(hw, mac, phy, sem).await;
        // "It is important that we do this after we have tried to
        // establish link because the symbol error count will increment
        // wildly if there is no link."
        Mac::clear_hw_cntrs(hw);
        r
    }

    /// `igc_setup_link()`.
    async fn setup_link(
        hw: &Hw<'_, H>,
        mac: &mut Mac,
        phy: &mut Phy,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        // "In the case of the phy reset being blocked, we already have a
        // link. We do not need to set it up again."
        if Phy::reset_blocked(hw) {
            return Ok(());
        }
        // "If requested flow control is set to default, set flow control
        // to both 'rx' and 'tx' pause frames."
        if mac.fc.requested_mode == FcMode::Default {
            mac.fc.requested_mode = FcMode::Full;
        }
        mac.fc.current_mode = mac.fc.requested_mode;
        Self::setup_copper_link(hw, mac, phy, sem).await?;
        mac.init_fc_regs(hw);
        Ok(())
    }

    /// `igc_setup_copper_link_base()` + `igc_setup_copper_link()`.
    async fn setup_copper_link(
        hw: &Hw<'_, H>,
        mac: &mut Mac,
        phy: &mut Phy,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        let mut ctrl = hw
            .read(CTRL)
            .without(Ctrl::FRCSPD)
            .without(Ctrl::FRCDPX)
            .with(Ctrl::SPEED, 0)
            .without(Ctrl::FD)
            .with(Ctrl::SLU, 1);
        if mac.autoneg {
            hw.write(CTRL, ctrl);
            phy.copper_link_autoneg(hw, sem, mac.fc.current_mode)
                .await?;
        } else {
            let f = mac.forced_speed_duplex;
            ctrl = ctrl
                .with(Ctrl::FRCSPD, 1)
                .with(Ctrl::FRCDPX, 1)
                .with(
                    Ctrl::SPEED,
                    if f.is_100() {
                        Ctrl::SPEED_100
                    } else {
                        Ctrl::SPEED_10
                    },
                )
                .with(Ctrl::FD, u32::from(!f.is_half()));
            hw.write(CTRL, ctrl);
            phy.force_speed_duplex(hw, sem, f).await?;
        }
        mac.get_link_status = true;
        // "Check link status. Wait up to 100 microseconds for link to
        // become valid."
        let t = hw.t;
        let n = Timeouts::attempts(t.copper_link_up, t.copper_link_poll);
        if phy.has_link(hw, sem, n, t.copper_link_poll).await? {
            log!(hw.hal, Debug, "igc: Valid link established!!!");
            Mac::config_collision_dist(hw);
            Self::config_fc_after_link_up(hw, mac, phy, sem).await?;
        } else {
            log!(hw.hal, Debug, "igc: Unable to establish link!!!");
        }
        Ok(())
    }

    /// `igc_config_fc_after_link_up()`.
    async fn config_fc_after_link_up(
        hw: &Hw<'_, H>,
        mac: &mut Mac,
        phy: &Phy,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        let (complete, adv, lpa) = if mac.autoneg {
            // "We read this twice because this reg has some "sticky"
            // (latched) bits."
            let _ = phy.read_reg(hw, sem, pr::STATUS).await?;
            let s = phy.read_reg(hw, sem, pr::STATUS).await?;
            if s & mii::SR_AUTONEG_COMPLETE == 0 {
                log!(
                    hw.hal,
                    Debug,
                    "igc: Copper PHY and Auto Neg has not completed."
                );
                (false, 0, 0)
            } else {
                let adv = phy.read_reg(hw, sem, pr::AUTONEG_ADV).await?;
                let lpa = phy.read_reg(hw, sem, pr::LP_ABILITY).await?;
                (true, adv, lpa)
            }
        } else {
            (false, 0, 0)
        };
        let (_, duplex) = Mac::get_speed_and_duplex(hw);
        if let Some(m) = mac.resolve_after_link_up(complete, adv, lpa, duplex) {
            Mac::log_fc(hw, m);
            mac.force_mac_fc(hw)?;
        }
        Ok(())
    }

    /// `igc_check_for_copper_link()`: on `get_link_status`, poll the PHY
    /// once; on link, clear the flag, set the collision distance and
    /// resolve flow control; then the LTR thresholds for what was found.
    async fn check_for_copper_link(
        hw: &Hw<'_, H>,
        mac: &mut Mac,
        phy: &Phy,
        sem: &mut Semaphore,
        eee_enabled: bool,
    ) -> Result<bool, Error> {
        let mut link = false;
        if mac.get_link_status {
            link = phy.has_link(hw, sem, 1, Duration::ZERO).await?;
            if link {
                mac.get_link_status = false;
                // igc_check_downshift(): not supported, nothing to read.
                Mac::config_collision_dist(hw);
                if let Err(e) = Self::config_fc_after_link_up(hw, mac, phy, sem).await {
                    if e == Error::ControllerGone {
                        return Err(e);
                    }
                    log!(hw.hal, Debug, "igc: Error configuring flow control: {e}");
                }
            }
        }
        // "Now that we are aware of our link settings, we can set the LTR
        // thresholds."
        let speed = link.then(|| Mac::get_speed_and_duplex(hw).0);
        let _ = eee::set_ltr(hw, speed, eee_enabled);
        Ok(link)
    }

    /// `igc_power_down_phy_copper_base()`: "If the management interface is
    /// not enabled, then power down".
    async fn power_down_phy(
        hw: &Hw<'_, H>,
        mac: &Mac,
        phy: &Phy,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        let pass_thru = crate::mac::mng_pass_thru(
            mac.asf_firmware_present,
            mac.arc_subsystem_valid,
            hw.read(MANC),
            hw.read(regs::FWSM),
            hw.read(regs::FACTPS),
        );
        if !(pass_thru || Phy::reset_blocked(hw)) {
            match phy.power_down(hw, sem).await {
                Err(Error::ControllerGone) => return Err(Error::ControllerGone),
                Err(e) => log!(hw.hal, Debug, "igc: PHY power down failed: {e}"),
                Ok(()) => {}
            }
        }
        Ok(())
    }

    /// `igc_tsn_disable_offload()`: the transmit scheduler back to plain
    /// strict priority (what `igc_reset()` leaves when no TSN feature is
    /// on). Qbv, launch time, CBS and frame preemption are gaps.
    fn tsn_disable_offload(hw: &Hw<'_, H>, quirks: Quirks) {
        hw.write(GTXOFFSET, 0);
        hw.write(TXPBS, val::TXPBSIZE_DEFAULT);
        hw.write(DTXMXPKTSZ, val::DTXMXPKTSZ_DEFAULT);
        hw.modify(RXPBS, |r| {
            (r & !val::RXPBS_SIZES_MASK) | val::RXPBSIZE_EXP_BMC_DEFAULT
        });
        if quirks.contains(Quirks::I226) {
            // igc_tsn_restore_retx_default()
            hw.modify(RETX_CTL, |r| r & val::RETX_CTL_WATERMARK_MASK);
        }
        hw.modify(TQAVCTRL, |t| t & !val::TQAVCTRL_TSN_BITS);
        for i in 0..MAX_QUEUES {
            hw.write(txqctl(i), 0);
            hw.write(stqt(i), 0);
            hw.write(endqt(i), val::NSEC_PER_SEC);
            hw.modify(txdctl(i), |t| t.without(Txdctl::PRIORITY));
        }
        hw.write(QBVCYCLET_S, 0);
        hw.write(QBVCYCLET, val::NSEC_PER_SEC);
        hw.modify(TXARB, |t| (t & !val::TXARB_PRIO_MASK) | val::TXARB_DEFAULT);
    }

    // ------------------------------------------------------------------
    // Firmware handshake, MAC address, NVM and PHY access
    // ------------------------------------------------------------------

    /// `igc_get_hw_control()`: `CTRL_EXT.DRV_LOAD`.
    pub fn get_hw_control(&self, hal: &H) {
        let _ = hal;
        self.regs.modify(CTRL_EXT, |c| c.with(CtrlExt::DRV_LOAD, 1));
    }

    /// `igc_release_hw_control()`: "Let firmware take over control of h/w".
    pub fn release_hw_control(&self, hal: &H) {
        let _ = hal;
        if self.regs.read(STATUS).0 == u32::MAX {
            return;
        }
        self.regs.modify(CTRL_EXT, |c| c.without(CtrlExt::DRV_LOAD));
    }

    /// `igc_set_mac()`: a new station address in the default filter.
    pub fn set_mac_addr(&mut self, hal: &H, addr: [u8; 6]) -> Result<(), Error> {
        if !is_valid_ether_addr(&addr) {
            return Err(Error::InvalidMacAddress(addr));
        }
        self.mac.addr = addr;
        self.set_default_mac_filter(hal);
        Ok(())
    }

    /// `igc_set_default_mac_filter()`.
    fn set_default_mac_filter(&self, hal: &H) {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        let _ = Mac::set_mac_filter(&hw, 0, FilterType::Dst, &self.mac.addr, None);
    }

    /// `igc_find_mac_filter()`.
    fn find_mac_filter(&self, ty: FilterType, addr: [u8; 6]) -> Option<usize> {
        let (lo, hi) = crate::mac::rar_words(&addr);
        (0..RAR_ENTRIES).find(|&i| {
            let h = self.regs.read(rah(i));
            h.is_set(Rah::AV)
                && (h.get(Rah::ASEL) & 1 == 1) == matches!(ty, FilterType::Src)
                && h.get(Rah::RAH) == hi.get(Rah::RAH)
                && self.regs.read(ral(i)) == lo
        })
    }

    /// `igc_add_mac_filter()`: update the entry matching `addr`, or take
    /// the first without `AV`. `Error::Config` when all 16 are in use.
    pub fn add_mac_filter(
        &self,
        hal: &H,
        ty: FilterType,
        addr: &[u8; 6],
        queue: Option<u8>,
    ) -> Result<usize, Error> {
        let index = match self.find_mac_filter(ty, *addr) {
            Some(i) => i,
            None => (0..RAR_ENTRIES)
                .find(|&i| !self.regs.read(rah(i)).is_set(Rah::AV))
                .ok_or(Error::Config("no free MAC address filter"))?,
        };
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        Mac::set_mac_filter(&hw, index, ty, addr, queue)?;
        Ok(index)
    }

    /// `igc_del_mac_filter()`: the default filter (index 0) only loses its
    /// queue assignment.
    pub fn del_mac_filter(&self, hal: &H, ty: FilterType, addr: &[u8; 6]) {
        let Some(index) = self.find_mac_filter(ty, *addr) else {
            return;
        };
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        if index == 0 {
            let _ = Mac::set_mac_filter(&hw, 0, ty, addr, None);
        } else {
            let _ = Mac::clear_mac_filter(&hw, index);
        }
    }

    /// `nvm.ops.validate` as `igc_probe()` calls it.
    pub async fn validate_nvm_checksum(&mut self, hal: &H) -> Result<(), Error> {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        let r = self.nvm.validate_checksum(&hw, &mut self.sem).await;
        if r.is_err() {
            log!(hal, Error, "igc: The NVM Checksum Is Not Valid");
        }
        r
    }

    /// Read NVM words (`nvm.ops.read`).
    pub async fn read_nvm(&mut self, hal: &H, offset: u16, data: &mut [u16]) -> Result<(), Error> {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        self.nvm.read(&hw, &mut self.sem, offset, data).await
    }

    /// Write shadow-RAM words (`nvm.ops.write`); commit with
    /// [`update_nvm_checksum`](Self::update_nvm_checksum).
    pub async fn write_nvm(&mut self, hal: &H, offset: u16, data: &[u16]) -> Result<(), Error> {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        self.nvm.write(&hw, &mut self.sem, offset, data).await
    }

    /// `nvm.ops.update`: recompute the checksum and commit to flash.
    pub async fn update_nvm_checksum(&mut self, hal: &H) -> Result<(), Error> {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        self.nvm.update_checksum(&hw, &mut self.sem).await
    }

    /// Read a PHY register (`igc_read_phy_reg()`; MMD in the high half).
    pub async fn read_phy(&mut self, hal: &H, offset: u32) -> Result<u16, Error> {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        self.phy.read_reg(&hw, &mut self.sem, offset).await
    }

    /// Write a PHY register.
    pub async fn write_phy(&mut self, hal: &H, offset: u32, data: u16) -> Result<(), Error> {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        self.phy.write_reg(&hw, &mut self.sem, offset, data).await
    }

    /// `igc_read_phy_fw_version()`.
    pub async fn phy_fw_version(&mut self, hal: &H) -> Result<u16, Error> {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        self.phy.fw_version(&hw, &mut self.sem).await
    }

    // ------------------------------------------------------------------
    // Rings and filters
    // ------------------------------------------------------------------

    /// `igc_configure()` for one queue pair: `DRV_LOAD`, receive mode,
    /// VLAN mode, `TCTL`, RSS, `RCTL`, the default MAC filter, the rings,
    /// and `igc_rx_fifo_flush_base()`. The caller then posts Rx buffers
    /// (`refill` + `ring_doorbell`, which is `igc_configure()`'s
    /// `igc_alloc_rx_buffers()`) and calls [`up`](Self::up). More queues:
    /// the same building blocks per ring.
    pub async fn configure(
        &mut self,
        hal: &H,
        tx: &mut TxQueue<H>,
        rx: &mut RxQueue<H>,
        mode: RxMode<'_>,
    ) -> Result<(), Error> {
        self.get_hw_control(hal);
        self.set_rx_mode(hal, mode);
        self.vlan_mode(hal, self.cfg.vlan_strip);
        self.setup_tctl(hal);
        self.setup_mrqc(hal);
        self.setup_rctl(hal);
        self.set_default_mac_filter(hal);
        self.configure_tx_ring(hal, tx);
        self.configure_rx_ring(hal, rx)?;
        self.rx_fifo_flush(hal).await
    }

    /// `igc_setup_tctl()`: queue 0 off ("could be enabled by default"),
    /// `TCTL` with `PSP`, `RTLC`, the collision threshold, `EN`.
    pub fn setup_tctl(&self, hal: &H) {
        let _ = hal;
        self.regs.write(txdctl(0), Txdctl(0));
        self.regs.modify(TCTL, |t| {
            t.with(Tctl::CT, val::COLLISION_THRESHOLD)
                .with(Tctl::PSP, 1)
                .with(Tctl::RTLC, 1)
                .with(Tctl::EN, 1)
        });
    }

    /// `igc_setup_mrqc()`.
    pub fn setup_mrqc(&self, hal: &H) {
        let _ = hal;
        let table = rss::default_indir_table(self.cfg.rss_queues);
        rss::setup_mrqc(
            &self.regs,
            &self.cfg.rss_key,
            &table,
            self.cfg.rss_udp.0,
            self.cfg.rss_udp.1,
        );
    }

    /// `igc_setup_rctl()`: `EN`, `BAM`, the multicast offset, `SECRC`,
    /// `LPE`, no loopback, no `SBP`; queue 0 off "to prevent tail write
    /// w/o re-config"; `SBP | BAM | PMCF` without `DPF`/`CFIEN` for
    /// `rx_all`.
    pub fn setup_rctl(&self, hal: &H) {
        let _ = hal;
        let mut rctl = self
            .regs
            .read(RCTL)
            .with(Rctl::MO, self.mac.mc_filter_type)
            .with(Rctl::LBM, 0)
            .with(Rctl::EN, 1)
            .with(Rctl::BAM, 1)
            .with(Rctl::RDMTS, 0)
            .with(Rctl::SECRC, 1)
            .without(Rctl::SBP)
            .with(Rctl::SZ, 0)
            .with(Rctl::LPE, 1);
        self.regs.write(rxdctl(0), Rxdctl(0));
        if self.cfg.rx_all {
            rctl = rctl
                .with(Rctl::SBP, 1)
                .with(Rctl::BAM, 1)
                .with(Rctl::PMCF, 1)
                .without(Rctl::DPF)
                .without(Rctl::CFIEN);
        }
        self.regs.write(RCTL, rctl);
    }

    /// `igc_vlan_mode()`: `CTRL.VME`.
    pub fn vlan_mode(&self, hal: &H, strip: bool) {
        let _ = hal;
        self.regs
            .modify(CTRL, |c| c.with(Ctrl::VME, u32::from(strip)));
    }

    /// `igc_configure_tx_ring()`: queue off and flushed, length, base, head
    /// and tail, thresholds and `QUEUE_ENABLE`. Resets the queue.
    pub fn configure_tx_ring(&self, hal: &H, tx: &mut TxQueue<H>) {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        let n = usize::from(tx.index());
        hw.write(txdctl(n), Txdctl(0));
        hw.flush();
        let base = tx.bus_addr().0;
        hw.write(tdlen(n), tx.len_bytes());
        hw.write(tdbal(n), base as u32);
        hw.write(tdbah(n), (base >> 32) as u32);
        hw.write(tdh(n), 0);
        hw.write(tdt(n), 0);
        tx.reset();
        hw.write(
            txdctl(n),
            Txdctl(0)
                .with(Txdctl::PTHRESH, TX_PTHRESH)
                .with(Txdctl::HTHRESH, TX_HTHRESH)
                .with(Txdctl::WTHRESH, TX_WTHRESH)
                .with(Txdctl::QUEUE_ENABLE, 1),
        );
    }

    /// `igc_configure_rx_ring()`: queue off, base, length, head and tail,
    /// `SRRCTL` (one advanced buffer of `rx_buffer_len`, 256-byte header
    /// size), thresholds, `QUEUE_ENABLE`. Resets the queue and sets its
    /// options.
    pub fn configure_rx_ring(&self, hal: &H, rx: &mut RxQueue<H>) -> Result<(), Error> {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        let n = usize::from(rx.index());
        let bsize = rx::bsizepkt(self.cfg.rx_buffer_len)
            .ok_or(Invalid::RxBufferSize(self.cfg.rx_buffer_len))?;
        rx.set_options(self.rx_options())?;
        hw.write(rxdctl(n), Rxdctl(0));
        let base = rx.bus_addr().0;
        hw.write(rdbal(n), base as u32);
        hw.write(rdbah(n), (base >> 32) as u32);
        hw.write(rdlen(n), rx.len_bytes());
        hw.write(rdh(n), 0);
        hw.write(rdt(n), 0);
        rx.reset();
        hw.modify(srrctl(n), |s| {
            s.with(Srrctl::BSIZEHDR, rx::HDR_LEN / 64)
                .with(Srrctl::BSIZEPKT, bsize)
                .with(Srrctl::DESCTYPE, Srrctl::DESCTYPE_ADV_ONEBUF)
        });
        hw.write(
            rxdctl(n),
            Rxdctl(0)
                .with(Rxdctl::PTHRESH, RX_PTHRESH)
                .with(Rxdctl::HTHRESH, RX_HTHRESH)
                .with(Rxdctl::WTHRESH, RX_WTHRESH)
                .with(Rxdctl::QUEUE_ENABLE, 1),
        );
        Ok(())
    }

    /// `igc_disable_tx_ring_hw()`: clear `QUEUE_ENABLE`, set `SWFLUSH`
    /// (`igc_down()` does this for every ring after its reset).
    pub fn disable_tx_ring_hw(&self, hal: &H, index: u8) {
        let _ = hal;
        self.regs.modify(txdctl(usize::from(index)), |t| {
            t.without(Txdctl::QUEUE_ENABLE).with(Txdctl::SWFLUSH, 1)
        });
    }

    /// `igc_set_rx_mode()`: promiscuous/all-multicast bits, the MTA, the
    /// secondary unicast filters (unicast promiscuous when they do not
    /// fit), `RLPML`. Removing a secondary address is
    /// [`del_mac_filter`](Self::del_mac_filter) (`igc_uc_unsync`).
    pub fn set_rx_mode(&mut self, hal: &H, mode: RxMode<'_>) {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        let mut rctl = Rctl(0);
        if mode.promiscuous {
            rctl = rctl.with(Rctl::UPE, 1).with(Rctl::MPE, 1);
        } else if mode.all_multicast {
            rctl = rctl.with(Rctl::MPE, 1);
        } else {
            self.mac.update_mc_addr_list(&hw, mode.multicast);
        }
        for a in mode.unicast {
            if self.add_mac_filter(hal, FilterType::Dst, a, None).is_err() {
                rctl = rctl.with(Rctl::UPE, 1);
            }
        }
        let keep = hw.read(RCTL).without(Rctl::UPE).without(Rctl::MPE);
        hw.write(RCTL, Rctl(rctl.0 | keep.0));
        let rlpml = if self.cfg.max_frame_size() <= MAX_FRAME_BUILD_SKB {
            MAX_FRAME_BUILD_SKB
        } else {
            val::MAX_JUMBO_FRAME_SIZE
        };
        hw.write(RLPML, rlpml);
    }

    /// `igc_rx_fifo_flush_base()`: "disable IPv6 options as per hardware
    /// errata" always; with manageability receiving TCO traffic, also
    /// flush whatever came in as Rx was enabled ("there is likely some bad
    /// data at the start of the fifo"): stop the queues, accept nothing
    /// for 2 ms with the receiver on, restore, and clear the error
    /// counters the flush bumped.
    pub async fn rx_fifo_flush(&self, hal: &H) -> Result<(), Error> {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        let t = hw.t;
        let rfctl = hw.read(RFCTL) | val::RFCTL_IPV6_EX_DIS;
        hw.write(RFCTL, rfctl);
        if !hw.read(MANC).is_set(regs::Manc::RCV_TCO_EN) {
            return Ok(());
        }
        let mut saved = [Rxdctl(0); MAX_QUEUES];
        for (i, s) in saved.iter_mut().enumerate() {
            *s = hw.read(rxdctl(i));
            hw.write(rxdctl(i), s.without(Rxdctl::QUEUE_ENABLE));
        }
        let stopped = hw
            .wait(
                Wait::RxQueueDisable,
                t.rx_queue_disable,
                t.rx_queue_disable_poll,
                || {
                    let any =
                        (0..MAX_QUEUES).any(|i| hw.read(rxdctl(i)).is_set(Rxdctl::QUEUE_ENABLE));
                    (!any).then_some(())
                },
            )
            .await;
        if let Err(e) = stopped {
            log!(hal, Debug, "igc: Queue disable timed out after 10ms ({e})");
        }
        hw.write(RFCTL, rfctl & !val::RFCTL_LEF);
        let rlpml = hw.read(RLPML);
        hw.write(RLPML, 0);
        let rctl = hw.read(RCTL);
        let temp = rctl.without(Rctl::EN).without(Rctl::SBP).with(Rctl::LPE, 1);
        hw.write(RCTL, temp);
        hw.write(RCTL, temp.with(Rctl::EN, 1));
        hw.flush();
        hw.sleep(t.rx_fifo_flush).await;
        for (i, s) in saved.iter().enumerate() {
            hw.write(rxdctl(i), *s);
        }
        hw.write(RCTL, rctl);
        hw.flush();
        hw.write(RLPML, rlpml);
        hw.write(RFCTL, rfctl);
        // "Flush receive errors generated by workaround"
        let _ = hw.regs.read32(sreg::ROC);
        let _ = hw.regs.read32(sreg::RNBC);
        let _ = hw.regs.read32(sreg::MPC);
        Ok(())
    }

    // ------------------------------------------------------------------
    // Up / down, interrupts
    // ------------------------------------------------------------------

    /// `igc_up()` after `igc_configure()`: the MSI-X layout (vector 0 for
    /// other causes, vector 1 for queue pair 0) or vector 0 for the pair,
    /// clear pending causes, enable interrupts, ask the watchdog to look.
    pub fn up(&mut self, hal: &H) {
        if self.cfg.int_mode == IntMode::MsiX {
            self.configure_msix(hal);
        } else {
            self.assign_vector(hal, 0, Some(0), Some(0));
        }
        // Clear any pending interrupts.
        let _ = self.regs.read(ICR);
        self.irq_enable(hal);
        self.mac.get_link_status = true;
        self.state = State::Up;
    }

    /// `igc_configure_msix()` for one queue pair: `GPIE` in MSI-X mode
    /// ("Turn on MSI-X capability first, or our settings won't stick. And
    /// it will take days to debug."), `IVAR_MISC` → vector 0, queue pair 0
    /// → vector 1.
    pub fn configure_msix(&mut self, hal: &H) {
        self.eims_enable_mask = 0;
        self.regs.write(
            GPIE,
            Gpie(0)
                .with(Gpie::MSIX_MODE, 1)
                .with(Gpie::PBA, 1)
                .with(Gpie::EIAME, 1)
                .with(Gpie::NSICR, 1),
        );
        self.eims_other = irq::eims_value(irq::OTHER_VECTOR);
        self.regs
            .write(IVAR_MISC, irq::ivar_misc(irq::OTHER_VECTOR));
        self.eims_enable_mask |= self.eims_other;
        self.assign_vector(hal, 1, Some(0), Some(0));
        let _ = self.regs.read(STATUS);
    }

    /// `igc_assign_vector()`: route the queues to `vector` in `IVAR`, add
    /// its bit to the enable mask, program its `EITR` (Linux defers that
    /// to the vector's first interrupt). Returns the vector's `EIMS` value.
    pub fn assign_vector(&mut self, hal: &H, vector: u8, rx: Option<u8>, tx: Option<u8>) -> u32 {
        let _ = hal;
        if let Some(q) = rx {
            irq::write_ivar(&self.regs, irq::ivar_entry(q, false), vector);
        }
        if let Some(q) = tx {
            irq::write_ivar(&self.regs, irq::ivar_entry(q, true), vector);
        }
        let eims = irq::eims_value(vector);
        self.eims_enable_mask |= eims;
        self.regs
            .write(eitr(usize::from(vector)), irq::eitr_value(self.itr_val));
        eims
    }

    /// `igc_irq_enable()`.
    pub fn irq_enable(&self, hal: &H) {
        let _ = hal;
        if self.cfg.int_mode == IntMode::MsiX {
            let m = self.eims_enable_mask;
            self.regs.modify(EIAC, |v| v | m);
            self.regs.modify(EIAM, |v| v | m);
            self.regs.write(EIMS, m);
            self.regs.write(
                IMS,
                Icr(0)
                    .with(Icr::LSC, 1)
                    .with(Icr::DOUTSYNC, 1)
                    .with(Icr::DRSTA, 1),
            );
        } else {
            let v = Icr::ENABLE_MASK.with(Icr::DRSTA, 1);
            self.regs.write(IMS, v);
            self.regs.write(IAM, v);
        }
    }

    /// `igc_irq_disable()`.
    pub fn irq_disable(&self, hal: &H) {
        let _ = hal;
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

    /// `igc_down()` up to its reset: receiver off, transmitter off, settle,
    /// interrupts off, the debounce flag cleared, counters recorded, link
    /// forgotten. Linux then runs `igc_reset()` and
    /// `igc_disable_tx_ring_hw()` on each ring: the caller calls
    /// [`reset`](Self::reset), [`disable_tx_ring_hw`](Self::disable_tx_ring_hw)
    /// and resets its queues.
    pub async fn down(&mut self, hal: &H) {
        let gone = self.regs.read(STATUS).0 == u32::MAX;
        if !gone {
            self.regs.modify(RCTL, |r| r.without(Rctl::EN));
            self.regs.modify(TCTL, |t| t.without(Tctl::EN));
            let _ = self.regs.read(STATUS);
            hal.sleep(self.cfg.timeouts.queue_disable_settle).await;
            self.irq_disable(hal);
        }
        self.link_check_since = None;
        self.update_stats(hal);
        self.link = LinkState::default();
        self.state = State::Down;
    }

    /// Read `ICR` (read-to-clear; with `IAM` it masks the causes) and apply
    /// the top of `igc_intr()` / `igc_intr_msi()` / `igc_msix_other()`: a
    /// link change sets `get_link_status`. On a shared legacy line a clear
    /// `INT_ASSERTED` means "not ours" (`IRQ_NONE`).
    pub fn handle_icr(&mut self, hal: &H) -> IrqEvents {
        let _ = hal;
        let ev = irq::decode_icr(self.regs.read(ICR));
        if self.cfg.int_mode == IntMode::Legacy && !ev.asserted {
            return IrqEvents::default();
        }
        if ev.link_change {
            self.mac.get_link_status = true;
        }
        ev
    }

    /// Re-arm the other-causes vector (`igc_msix_other()`'s
    /// `wr32(IGC_EIMS, adapter->eims_other)`).
    pub fn rearm_other(&self, hal: &H) {
        let _ = hal;
        self.regs.write(EIMS, self.eims_other);
    }

    /// Re-arm a queue vector after its poll (`igc_ring_irq_enable()`).
    pub fn rearm_queue(&self, hal: &H, eims_value: u32) {
        if self.state != State::Up {
            return;
        }
        if self.cfg.int_mode == IntMode::MsiX {
            self.regs.write(EIMS, eims_value);
        } else {
            self.irq_enable(hal);
        }
    }

    /// `igc_ring_irq_enable()`'s moderation for the queue vector at
    /// `vector` given this poll's `(packets, bytes)` per direction: one
    /// queue vector uses `igc_set_itr()` (latency ranges), several use
    /// `igc_update_ring_itr()`; `EITR` is written when the value changes.
    /// Only with `itr_setting` 1 or 3.
    pub fn update_itr(&mut self, hal: &H, vector: u8, rx: (u32, u32), tx: (u32, u32)) {
        let _ = hal;
        if self.cfg.itr_setting.trailing_zeros() >= 2 {
            return;
        }
        let mbps = self.link.speed.map_or(0, Speed::mbps);
        let conservative = self.cfg.itr_setting == 3;
        let new = if self.cfg.rss_queues == 1 {
            let (rr, tr) = self.itr_ranges;
            let rr = irq::update_itr(rr, rx.0, rx.1);
            let tr = irq::update_itr(tr, tx.0, tx.1);
            if !irq::fixed_rate_speed(mbps) {
                self.itr_ranges = (rr, tr);
            }
            Some(irq::set_itr(self.itr_val, rr, tr, mbps, conservative))
        } else {
            irq::update_ring_itr(mbps, rx.0, rx.1, tx.0, tx.1, conservative)
        };
        if let Some(v) = new
            && v != self.itr_val
        {
            self.itr_val = v;
            self.regs
                .write(eitr(usize::from(vector)), irq::eitr_value(v));
        }
    }

    /// The watchdog's "Cause software interrupt to ensure Rx ring is
    /// cleaned" after an Rx allocation failure: `EICS` with the queue
    /// vectors, or `ICS.RXDMT0`.
    pub fn poke_rx(&self, hal: &H) {
        let _ = hal;
        if self.cfg.int_mode == IntMode::MsiX {
            self.regs
                .write(EICS, self.eims_enable_mask & !self.eims_other);
        } else {
            self.regs.write(ICS, Icr(0).with(Icr::RXDMT0, 1));
        }
    }

    // ------------------------------------------------------------------
    // Link
    // ------------------------------------------------------------------

    /// `igc_has_link()`: on `get_link_status`, check the copper link (and
    /// program LTR); with the carrier up, arm the I225's link-update
    /// debounce (`IGC_FLAG_NEED_LINK_UPDATE`).
    pub async fn has_link(&mut self, hal: &H) -> Result<bool, Error> {
        if !self.mac.get_link_status {
            return Ok(true);
        }
        let carrier = self.link.up;
        let eee_enabled = self.eee_enabled;
        let link_active = {
            let Self {
                regs,
                cfg,
                mac,
                phy,
                sem,
                ..
            } = self;
            let hw = Hw::new(hal, regs, &cfg.timeouts);
            if hw.is_gone() {
                return Err(Error::ControllerGone);
            }
            Self::check_for_copper_link(&hw, mac, phy, sem, eee_enabled).await?;
            !mac.get_link_status
        };
        if !carrier {
            self.link_check_since = None;
        } else if self.link_check_since.is_none() {
            self.link_check_since = Some(hal.now());
        }
        Ok(link_active)
    }

    /// The link half of `igc_watchdog_task()`: transitions, the one-second
    /// debounce, speed and duplex, EEE off at half duplex, the Tx timeout
    /// factor, at 1000 Mb/s the bounded wait for the partner's receiver
    /// (only logged), and the counters while the link is up.
    pub async fn watchdog(&mut self, hal: &H) -> Result<LinkEvent, Error> {
        let mut link = self.has_link(hal).await?;
        if let Some(since) = self.link_check_since {
            if hal.now().since(since) > self.cfg.timeouts.link_update_debounce {
                self.link_check_since = None;
            } else {
                link = false;
            }
        }
        let ev = if link && !self.link.up {
            self.link_up(hal).await?
        } else if !link && self.link.up {
            log!(hal, Info, "igc: NIC Link is Down");
            self.link = LinkState::default();
            LinkEvent::Down
        } else {
            LinkEvent::NoChange
        };
        self.update_stats(hal);
        Ok(ev)
    }

    async fn link_up(&mut self, hal: &H) -> Result<LinkEvent, Error> {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        let (speed, duplex) = Mac::get_speed_and_duplex(&hw);
        let ctrl = hw.read(CTRL);
        log!(
            hal,
            Info,
            "igc: NIC Link is Up {} Mbps {} Duplex, Flow Control: {}",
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
        if self.eee_enabled && duplex == Duplex::Half {
            log!(
                hal,
                Info,
                "igc: EEE Disabled: unsupported at half duplex. Re-enable using ethtool when at full duplex"
            );
            self.eee_enabled = false;
        }
        self.tx_timeout_factor = if speed == Speed::S10 { 14 } else { 1 };
        // igc_tsn_adjust_txtime_offset(): launch time is a gap.
        if speed == Speed::S1000 {
            // wait for Remote receiver status OK
            let t = self.cfg.timeouts;
            let mut left = Timeouts::attempts(t.remote_rx_status, t.remote_rx_poll);
            loop {
                match self
                    .phy
                    .read_reg(&hw, &mut self.sem, pr::STATUS_1000T)
                    .await
                {
                    Ok(d) if d & mii::SR_1000T_REMOTE_RX_STATUS == 0 && left > 0 => {
                        hw.sleep(t.remote_rx_poll).await;
                        left -= 1;
                    }
                    Ok(_) => {
                        if left == 0 {
                            log!(hal, Error, "igc: exceed max 2 second");
                        }
                        break;
                    }
                    Err(Error::ControllerGone) => return Err(Error::ControllerGone),
                    Err(_) => {
                        log!(hal, Error, "igc: read 1000Base-T Status Reg");
                        break;
                    }
                }
            }
        }
        self.link = LinkState {
            up: true,
            speed: Some(speed),
            duplex: Some(duplex),
        };
        Ok(LinkEvent::Up { speed, duplex })
    }

    // ------------------------------------------------------------------
    // Power, EEE, statistics
    // ------------------------------------------------------------------

    /// `igc_power_up_link()`: PHY reset, power up, `igc_setup_link()`.
    pub async fn power_up_link(&mut self, hal: &H) -> Result<(), Error> {
        let Self {
            regs,
            cfg,
            mac,
            phy,
            sem,
            ..
        } = self;
        let hw = Hw::new(hal, regs, &cfg.timeouts);
        phy.hw_reset(&hw, sem).await?;
        phy.power_up(&hw, sem).await?;
        Self::setup_link(&hw, mac, phy, sem).await
    }

    /// `igc_power_down_phy_copper_base()`.
    pub async fn power_down_link(&mut self, hal: &H) -> Result<(), Error> {
        let Self {
            regs,
            cfg,
            mac,
            phy,
            sem,
            ..
        } = self;
        let hw = Hw::new(hal, regs, &cfg.timeouts);
        Self::power_down_phy(&hw, mac, phy, sem).await
    }

    /// `igc_ethtool_set_eee()`'s state change: takes effect at the next
    /// [`reset`](Self::reset) (Linux resets, or `igc_reinit_locked()` when
    /// running). EEE at half duplex is refused, as the watchdog would undo
    /// it.
    pub fn set_eee(&mut self, enable: bool) -> Result<(), Error> {
        if enable && self.link.duplex == Some(Duplex::Half) {
            return Err(Error::Config("EEE unsupported at half duplex"));
        }
        self.eee_enabled = enable;
        Ok(())
    }

    /// `igc_ethtool_get_eee()`: `EEER` and the partner's EEE abilities
    /// (MMD 7.61 and 7.63).
    pub async fn eee_status(&mut self, hal: &H) -> Result<EeeStatus, Error> {
        let hw = Hw::new(hal, &self.regs, &self.cfg.timeouts);
        let lp1 = self
            .phy
            .read_reg(&hw, &mut self.sem, pr::mmd(pr::MMD_AN, pr::ANEG_EEE_LP_AB1))
            .await?;
        let lp2 = self
            .phy
            .read_reg(&hw, &mut self.sem, pr::mmd(pr::MMD_AN, pr::ANEG_EEE_LP_AB2))
            .await?;
        let eeer: Eeer = hw.read(EEER);
        Ok(eee::eee_status(
            self.eee_enabled,
            eeer,
            lp1,
            lp2,
            self.link.duplex == Some(Duplex::Half),
        ))
    }

    /// The register half of `igc_update_stats()` (only with a link, as
    /// Linux): per-queue `RQDPC` (read, then cleared by writing 0) and the
    /// clear-on-read counters, accumulated into [`stats`](Self::stats).
    pub fn update_stats(&mut self, hal: &H) {
        let _ = hal;
        if !self.link.up || self.regs.read(STATUS).0 == u32::MAX {
            return;
        }
        for i in 0..usize::from(self.cfg.rss_queues) {
            let d = self.regs.read(rqdpc(i));
            self.regs.write(rqdpc(i), 0);
            self.stats.rqdpc += u64::from(d);
        }
        let regs = &self.regs;
        self.stats.accumulate(|o| regs.read32(o));
    }

    /// `STATUS` (a side-effect-free liveness check).
    #[must_use]
    pub fn status(&self) -> regs::Status {
        self.regs.read(STATUS)
    }

    /// Mark the controller failed (a Tx hang, `DRSTA`); next is
    /// [`reset`](Self::reset).
    pub fn mark_failed(&mut self) {
        self.state = State::Failed;
    }
}

/// `pci_find_ext_capability()`: walk the extended capability list from
/// `0x100`, bounded by the 480 headers 4 KiB can hold. (`pure-pci::caps`
/// has the same walk; a driver crate cannot depend on it.)
#[must_use]
pub fn find_ext_capability<C: PciConfig + ?Sized>(pci: &C, id: u16) -> Option<u16> {
    let mut pos: u16 = 0x100;
    for _ in 0..480 {
        let h = pci.read32(pos);
        if h == 0 || h == u32::MAX {
            return None;
        }
        if (h & 0xFFFF) as u16 == id {
            return Some(pos);
        }
        let next = ((h >> 20) & 0xFFC) as u16;
        if next < 0x100 {
            return None;
        }
        pos = next;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::{VENDOR_INTEL, dev_id};

    #[test]
    fn config_defaults_match_igc_sw_init() {
        let c = Config::for_pci(PciId::new(VENDOR_INTEL, dev_id::I225_V)).unwrap();
        assert_eq!(c.max_frame_size(), 1522);
        assert_eq!(c.itr_setting, 3);
        assert_eq!(c.int_mode, IntMode::MsiX);
        assert_eq!(c.autoneg_advertised, 0xAF);
        assert!(!c.eee && c.vlan_strip);
        assert!(c.validate().is_ok());
        assert!(matches!(
            Config::for_pci(PciId::new(0x8086, 0x10C9)),
            Err(Error::Invalid(Invalid::UnknownDevice(_)))
        ));
        let bad = Config { mtu: 9217, ..c };
        assert_eq!(bad.validate(), Err(Error::Invalid(Invalid::Mtu(9217))));
        let bad = Config { rss_queues: 5, ..c };
        assert!(bad.validate().is_err());
        let bad = Config {
            autoneg_advertised: 0x10,
            ..c
        };
        assert!(bad.validate().is_err());
    }
}
