//! The control path: probe, reset, configuration, link watchdog, interrupt
//! setup (Linux `netdev.c`: `e1000_probe()`, `e1000e_reset()`,
//! `e1000_configure()`, `e1000_configure_tx()`, `e1000_setup_rctl()`,
//! `e1000_configure_rx()`, `e1000e_set_rx_mode()`, `e1000e_up()`,
//! `e1000e_down()`, `e1000_watchdog_task()`, `e1000e_has_link()`,
//! `e1000_set_mac()`, `e1000e_get_hw_control()`).
//!
//! Every `async fn` yields only through `Hal::sleep` inside
//! [`pure_hw::wait::wait_for`]; every bound is in [`Timeouts`].
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `e1000_probe()` up to `get_variants` (register reads only) |
//! | [`Controller::reset`] | `e1000e_reset()` (with the probe-time PHY identification on first use) |
//! | [`Controller::read_mac_addr`] / [`Controller::set_mac_addr`] | `e1000e_read_mac_addr()` / `e1000_set_mac()` |
//! | [`Controller::validate_nvm_checksum`] | `e1000_validate_nvm_checksum()` |
//! | [`Controller::configure`] | `e1000_configure()` |
//! | [`Controller::configure_tx`] / [`Controller::configure_rx`] | `e1000_configure_tx()` / `e1000_setup_rctl()` + `e1000_configure_rx()` |
//! | [`Controller::set_rx_mode`] | `e1000e_set_rx_mode()` |
//! | [`Controller::up`] / [`Controller::down`] | `e1000e_up()` / `e1000e_down(reset = false)` |
//! | [`Controller::watchdog`] | the link half of `e1000_watchdog_task()` |
//! | [`Controller::irq_enable`] / [`irq_disable`](Controller::irq_disable) / [`configure_msix`](Controller::configure_msix) | `e1000_irq_enable()` / `e1000_irq_disable()` / `e1000_configure_msix()` |
//! | [`Controller::handle_icr`] | the top of `e1000_intr()` / `e1000_intr_msi()` |

use core::time::Duration;

use pure_hw::{Hal, Mmio, PciConfig, PciId, log};

use crate::error::{Error, Invalid, Wait};
use crate::hw::Hw;
pub use crate::hw::Timeouts;
use crate::i82571;
use crate::ich8lan::{self, IchState};
use crate::irq::{self, IntMode, IrqEvents, Itr, MsixVectors};
use crate::mac::{self, Duplex, FcMode, Mac, Speed};
use crate::nvm::Nvm;
use crate::phy::{self, Phy, SmartSpeed, reg as pr};
use crate::quirks::{self, BoardInfo, Family, MacType, MediaType, PhyType, Probe, Quirks};
use crate::regs::{
    self, CTRL, CTRL_EXT, Ctrl, CtrlExt, EECD, Eecd, FWSM, Fwsm, IAM, ICR, IOSFPC, Icr, PBA, Pba,
    RADV, RCTL, RDTR, RFCTL, RXCSUM, Rctl, Rfctl, Rxcsum, STATUS, SWSM, Status, Swsm, TADV, TCTL,
    TIDV, Tctl, VET, WUC, rah, ral, rdbah, rdbal, rdh, rdlen, rdt, rxdctl, tarc, tdbah, tdbal, tdh,
    tdlen, tdt, txdctl, vfta,
};
use crate::rx::{RxBufferSize, RxFormat, RxOptions, RxQueue};
use crate::sem::Semaphore;
use crate::tx::{TxLimits, TxQueue};

/// `ETH_DATA_LEN`.
pub const ETH_DATA_LEN: u32 = 1500;
/// `VLAN_ETH_HLEN`.
pub const VLAN_ETH_HLEN: u32 = 18;
/// `ETH_FCS_LEN`.
pub const ETH_FCS_LEN: u32 = 4;
/// `ETH_FRAME_LEN`.
pub const ETH_FRAME_LEN: u32 = 1514;
/// `adapter->eee_advert` default: `MDIO_EEE_100TX | MDIO_EEE_1000T`.
pub const EEE_ADVERT_DEFAULT: u16 = 0x0006;

/// Caller-supplied configuration (Linux module parameters and
/// `e1000_sw_init()` defaults).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The PCI identity.
    pub pci_id: PciId,
    /// The board table entry (before register-driven refinement).
    pub board: BoardInfo,
    /// Wait bounds (tests shorten them).
    pub timeouts: Timeouts,
    /// MTU in bytes (`netdev->mtu`, 1500).
    pub mtu: u32,
    /// Rx buffer size (`rx_buffer_len`, 2048).
    pub rx_buffer_len: RxBufferSize,
    /// Rx descriptor format (Linux: extended).
    pub rx_format: RxFormat,
    /// `InterruptThrottleRate` (3).
    pub itr_setting: u32,
    /// `TxIntDelay` (8).
    pub tx_int_delay: u32,
    /// `TxAbsIntDelay` (32).
    pub tx_abs_int_delay: u32,
    /// `RxIntDelay` (0).
    pub rx_int_delay: u32,
    /// `RxAbsIntDelay` (8).
    pub rx_abs_int_delay: u32,
    /// Requested flow control (`fc.requested_mode`; `Default` = from NVM /
    /// family default).
    pub fc: FcMode,
    /// Autonegotiate (vs. force `forced_speed_duplex`).
    pub autoneg: bool,
    /// Advertisement (`ADVERTISE_*` bits; 0 = everything the PHY can).
    pub autoneg_advertised: u16,
    /// Forced speed/duplex when `autoneg` is off.
    pub forced_speed_duplex: u16,
    /// `SmartPowerDownEnable` (off).
    pub smart_power_down: bool,
    /// `CrcStripping` (on).
    pub crc_stripping: bool,
    /// Interrupt mode (`IntMode`: MSI-X where available, else MSI).
    pub int_mode: IntMode,
    /// `KumeranLockLoss` (on).
    pub kumeran_lock_loss: bool,
    /// Disable EEE.
    pub eee_disable: bool,
    /// EEE advertisement (`eee_advert`).
    pub eee_advert: u16,
    /// `FLAG2_DISABLE_K1`.
    pub disable_k1: bool,
    /// Rx checksum offload wanted (`NETIF_F_RXCSUM`).
    pub rx_checksum: bool,
    /// Deliver bad frames (`NETIF_F_RXALL`).
    pub rx_all: bool,
    /// Is this the first quad port seen (Linux `global_quad_port_a`)?
    pub quad_port_a: bool,
}

impl Config {
    /// [`for_pci`](Self::for_pci) with the id read from configuration space.
    pub fn for_pci_config<C: PciConfig + ?Sized>(cfg: &C) -> Result<Self, Error> {
        Self::for_pci(PciId::read_from(cfg))
    }

    /// Linux's defaults for a device in `e1000_pci_tbl`.
    pub fn for_pci(pci_id: PciId) -> Result<Self, Error> {
        let board = quirks::board_for(pci_id).ok_or(Invalid::UnknownDevice(pci_id))?;
        let info = board.info();
        Ok(Self {
            pci_id,
            board: info,
            timeouts: Timeouts::LINUX,
            mtu: ETH_DATA_LEN,
            rx_buffer_len: RxBufferSize::B2048,
            rx_format: RxFormat::Extended,
            itr_setting: 3,
            tx_int_delay: 8,
            tx_abs_int_delay: 32,
            rx_int_delay: 0,
            rx_abs_int_delay: 8,
            fc: FcMode::Default,
            autoneg: true,
            autoneg_advertised: 0,
            forced_speed_duplex: 0,
            smart_power_down: false,
            crc_stripping: true,
            int_mode: if info.quirks.contains(Quirks::HAS_MSIX) {
                IntMode::MsiX
            } else {
                IntMode::Msi
            },
            kumeran_lock_loss: true,
            eee_disable: false,
            eee_advert: EEE_ADVERT_DEFAULT,
            disable_k1: false,
            rx_checksum: true,
            rx_all: false,
            quad_port_a: false,
        })
    }

    /// `adapter->max_frame_size = mtu + VLAN_ETH_HLEN + ETH_FCS_LEN`.
    #[must_use]
    pub const fn max_frame_size(&self) -> u32 {
        self.mtu + VLAN_ETH_HLEN + ETH_FCS_LEN
    }
    /// Jumbo frames in use (`mtu > ETH_DATA_LEN`).
    #[must_use]
    pub const fn jumbo(&self) -> bool {
        self.mtu > ETH_DATA_LEN
    }
}

/// Where the controller is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; registers only read.
    New,
    /// Reset and initialised; rings not configured.
    Reset,
    /// Rings configured and the receiver/transmitter enabled.
    Up,
    /// Quiesced by [`Controller::down`].
    Down,
    /// A sequence failed; reset again.
    Failed,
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
    /// The controller needs a reset (`FLAG_RESTART_NOW`, PHY hang).
    ResetRequired,
}

/// Receive filtering request (`e1000e_set_rx_mode()`).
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
    /// Hardware VLAN filtering (`NETIF_F_HW_VLAN_CTAG_FILTER`).
    pub vlan_filter: bool,
}

/// The e1000e controller: registers, the MAC/PHY/NVM components and the
/// control-path state. See the [crate docs](crate) for ownership.
pub struct Controller<H: Hal> {
    regs: H::Mmio,
    flash: Option<H::Mmio>,
    cfg: Config,
    quirks: Quirks,
    max_hw_frame_size: u32,
    mac: Mac,
    phy: Phy,
    nvm: Nvm,
    sem: Semaphore,
    ich: IchState,
    itr: Itr,
    eiac_mask: Icr,
    pba_rx_kb: u32,
    tx_fifo_limit: u32,
    link: LinkState,
    state: State,
    phy_identified: bool,
    clear_aupden: bool,
    laa_present: bool,
    phy_hang_count: u32,
    restart_now: bool,
    aim_disabled: bool,
    tx_timeout_factor: u8,
    smbi_cleared: bool,
}

impl<H: Hal> Controller<H> {
    /// Attach: read `STATUS`, `EECD`, `CTRL_EXT`, `FWSM` to refine the
    /// board info and size the NVM; validate nothing else. Changes
    /// nothing on the device. `flash` is the ICH flash register window
    /// (BAR1) for pre-SPT ICH/PCH parts; `None` otherwise.
    pub fn new(regs: H::Mmio, flash: Option<H::Mmio>, cfg: Config) -> Result<Self, Error> {
        let status: Status = regs.read(STATUS);
        if status.0 == u32::MAX {
            return Err(Error::ControllerGone);
        }
        let mac_type = cfg.board.mac;
        if mac_type.family() == Family::Es2lan {
            return Err(Error::Unsupported("80003ES2LAN (see README: known gaps)"));
        }
        let probe = Probe {
            is_port_b: status.get(Status::FUNC) == 1,
            lseccck: regs.read(CTRL_EXT).is_set(CtrlExt::LSECCK),
            fw_valid: regs.read(FWSM).is_set(Fwsm::FW_VALID),
            phy: PhyType::Unknown,
            quad_port_a: cfg.quad_port_a,
        };
        let board = cfg.board.refine(cfg.pci_id.device, probe);
        let media = quirks::media_for(cfg.pci_id.device);
        let (nvm, clear_aupden) = match mac_type.family() {
            Family::I82571 => Nvm::probe_82571(regs.read(EECD), mac_type),
            Family::Ich8lan => (Nvm::probe_ich8lan(&regs, flash.as_ref(), mac_type)?, false),
            Family::Es2lan => unreachable!("rejected above"),
        };
        let mut mac = Mac::new(mac_type, media);
        mac.port_b = probe.is_port_b;
        mac.autoneg = cfg.autoneg;
        mac.forced_speed_duplex = cfg.forced_speed_duplex;
        mac.fc.requested_mode = cfg.fc;
        let mut phy = Phy::new(mac_type);
        phy.autoneg_advertised = cfg.autoneg_advertised;
        if !cfg.smart_power_down {
            phy.smart_speed = SmartSpeed::Default;
        }
        let mut sem = Semaphore::new(mac_type, nvm.word_size);
        sem.set_nvm(nvm.word_size, nvm.is_spi());
        let mut ich = IchState::new(cfg.pci_id.device, cfg.max_frame_size());
        ich.kmrn_lock_loss_workaround_enabled =
            cfg.kumeran_lock_loss && mac_type == MacType::Ich8lan;
        ich.eee_disable = cfg.eee_disable;
        ich.disable_k1 = cfg.disable_k1;
        // e1000e_check_options(): module parameters that become flags.
        let mut quirks = board.quirks;
        if cfg.crc_stripping {
            quirks |= Quirks::CRC_STRIPPING | Quirks::DFLT_CRC_STRIPPING;
        }
        Ok(Self {
            regs,
            flash,
            quirks,
            max_hw_frame_size: board.max_hw_frame_size,
            cfg,
            mac,
            phy,
            nvm,
            sem,
            ich,
            itr: Itr::from_setting(cfg.itr_setting),
            eiac_mask: Icr(0),
            pba_rx_kb: board.pba,
            tx_fifo_limit: 0,
            link: LinkState::default(),
            state: State::New,
            phy_identified: media != MediaType::Copper,
            clear_aupden,
            laa_present: false,
            phy_hang_count: 0,
            restart_now: false,
            aim_disabled: false,
            tx_timeout_factor: 1,
            smbi_cleared: false,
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
    /// Quirks in effect (refined from the device).
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.quirks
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
    /// ICH-specific state.
    #[must_use]
    pub const fn ich(&self) -> &IchState {
        &self.ich
    }
    /// Mutable ICH state (the caller supplies the LTR capability here).
    pub fn ich_mut(&mut self) -> &mut IchState {
        &mut self.ich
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
    /// The register region (BAR0).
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
    /// Wait bounds.
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// `adapter->max_frame_size`.
    #[must_use]
    pub const fn max_frame_size(&self) -> u32 {
        self.cfg.max_frame_size()
    }
    /// Largest frame the hardware takes (`max_hw_frame_size`).
    #[must_use]
    pub const fn max_hw_frame_size(&self) -> u32 {
        self.max_hw_frame_size
    }
    /// The limits a [`TxQueue`] needs, valid after [`reset`](Self::reset).
    #[must_use]
    pub fn tx_limits(&self) -> TxLimits {
        TxLimits {
            max_per_txd: self.tx_fifo_limit,
            interrupt_delay: self.cfg.tx_int_delay != 0,
            verify_tail: self.quirks.contains(Quirks::PCIM2PCI_ARBITER_WA),
        }
    }
    /// The options an [`RxQueue`] needs.
    #[must_use]
    pub fn rx_options(&self) -> RxOptions {
        RxOptions {
            format: self.cfg.rx_format,
            crc_stripped: self.quirks.contains(Quirks::CRC_STRIPPING),
            accept_errors: self.cfg.rx_all,
            verify_tail: self.quirks.contains(Quirks::PCIM2PCI_ARBITER_WA),
        }
    }
    /// Interrupt moderation state.
    #[must_use]
    pub const fn itr(&self) -> Itr {
        self.itr
    }
    /// `eiac_mask` after [`configure_msix`](Self::configure_msix).
    #[must_use]
    pub const fn eiac_mask(&self) -> Icr {
        self.eiac_mask
    }
    /// `tx_timeout_factor` for the caller's Tx hang timer (1, 10 or 16).
    #[must_use]
    pub const fn tx_timeout_factor(&self) -> u8 {
        self.tx_timeout_factor
    }
    /// The MSI-X vector layout.
    #[must_use]
    pub const fn msix_vectors(&self) -> MsixVectors {
        MsixVectors::LINUX
    }

    #[inline(always)]
    fn hw<'a>(
        regs: &'a H::Mmio,
        flash: Option<&'a H::Mmio>,
        t: &'a Timeouts,
        hal: &'a H,
    ) -> Hw<'a, H> {
        Hw::new(hal, regs, flash, t)
    }

    // ------------------------------------------------------------------
    // Reset
    // ------------------------------------------------------------------

    /// `e1000e_reset()`: bring the hardware into a known good state. On the
    /// first call also performs the probe-time steps Linux does in
    /// `get_variants` that write registers or need the PHY: clearing the
    /// inter-port `SMBI` lock, clearing `EECD.AUPDEN` on flash parts, and
    /// identifying the PHY.
    ///
    /// On SPT+ Linux first calls `e1000_flush_desc_rings()`; call
    /// [`flush_desc_rings`](Self::flush_desc_rings) with the function's
    /// configuration space before this if the device may be in the faulty
    /// state.
    pub async fn reset(&mut self, hal: &H) -> Result<(), Error> {
        let r = self.reset_inner(hal).await;
        self.state = if r.is_ok() {
            State::Reset
        } else {
            State::Failed
        };
        r
    }

    async fn reset_inner(&mut self, hal: &H) -> Result<(), Error> {
        let Self {
            regs,
            flash,
            cfg,
            quirks,
            mac,
            phy,
            nvm,
            sem,
            ich,
            ..
        } = self;
        let hw = Self::hw(regs, flash.as_ref(), &cfg.timeouts, hal);
        if hw.is_gone() {
            return Err(Error::ControllerGone);
        }
        // Probe-time register writes (e1000_init_mac_params_82571 /
        // e1000_init_nvm_params_82571).
        if !self.smbi_cleared && mac.mac_type.family() == Family::I82571 {
            i82571::clear_smbi_on_init(&hw, mac.mac_type);
            self.smbi_cleared = true;
        }
        if self.clear_aupden {
            hw.modify(EECD, |e| e.without(Eecd::AUPDEN));
            self.clear_aupden = false;
        }
        if !self.phy_identified {
            match mac.mac_type.family() {
                Family::I82571 => i82571::get_phy_id(&hw, phy, sem).await?,
                Family::Ich8lan => {
                    if mac.mac_type >= MacType::Pchlan {
                        ich8lan::init_phy_params_pchlan(&hw, phy, sem, ich).await?;
                    } else {
                        ich8lan::init_phy_params_ich8lan(&hw, phy, sem).await?;
                    }
                    // get_variants_ich8lan: refine with the PHY type.
                    let probe = Probe {
                        is_port_b: mac.port_b,
                        lseccck: hw.read(CTRL_EXT).is_set(CtrlExt::LSECCK),
                        fw_valid: hw.read(FWSM).is_set(Fwsm::FW_VALID),
                        phy: phy.kind,
                        quad_port_a: cfg.quad_port_a,
                    };
                    let refined = cfg.board.refine(cfg.pci_id.device, probe);
                    *quirks = refined.quirks;
                    self.max_hw_frame_size = refined.max_hw_frame_size;
                }
                Family::Es2lan => return Err(Error::Unsupported("80003ES2LAN")),
            }
            self.phy_identified = true;
            log!(
                hal,
                Info,
                "e1000e: {} {:?} media {:?} PHY {:?} id {:#010x} rev {} NVM {:?} {} words quirks {:?}",
                cfg.pci_id,
                mac.mac_type,
                mac.media,
                phy.kind,
                phy.id,
                phy.revision,
                nvm.kind,
                nvm.word_size,
                quirks
            );
        }

        // --- e1000e_reset() proper ---
        let max_frame = cfg.max_frame_size();
        // reset Packet Buffer Allocation to default
        hw.write(PBA, Pba(cfg.board.pba));
        let mut pba_rx = cfg.board.pba;
        if let Some(rx) = mac::pba_for_frame(hw.read(PBA).0, max_frame) {
            pba_rx = rx;
            hw.write(PBA, Pba(rx));
        }
        // flow control settings
        let th = mac::fc_thresholds(
            mac.mac_type,
            pba_rx,
            max_frame,
            cfg.jumbo(),
            quirks.contains(Quirks::DISABLE_FC_PAUSE_TIME),
        );
        if let Some(p) = th.pba_rx_kb {
            pba_rx = p;
            hw.write(PBA, Pba(p));
        }
        mac.fc.high_water = th.high_water;
        mac.fc.low_water = th.low_water;
        mac.fc.pause_time = th.pause_time;
        mac.fc.refresh_time = th.refresh_time;
        mac.fc.send_xon = true;
        mac.fc.current_mode = mac.fc.requested_mode;
        self.pba_rx_kb = pba_rx;
        // Alignment of Tx data is on an arbitrary byte boundary with the
        // maximum size per Tx descriptor limited only to the transmit
        // allocation of the packet buffer minus 96 bytes with an upper
        // limit of 24KB due to receive synchronization limitations.
        self.tx_fifo_limit = mac::tx_fifo_limit(hw.read(PBA).0);
        // Disable Adaptive Interrupt Moderation if 2 full packets cannot fit
        // in receive buffer.
        let msix = cfg.int_mode == IntMode::MsiX;
        if self.itr.is_adaptive() {
            if max_frame * 2 > (pba_rx << 10) {
                if !self.aim_disabled {
                    log!(hal, Info, "e1000e: Interrupt Throttle Rate off");
                    self.aim_disabled = true;
                    irq::write_itr(hw.regs, msix, 0);
                }
            } else if self.aim_disabled {
                log!(hal, Info, "e1000e: Interrupt Throttle Rate on");
                self.aim_disabled = false;
                self.itr.itr = 20000;
                irq::write_itr(hw.regs, msix, 20000);
            }
        }
        // Allow time for pending master requests to run: mac.ops.reset_hw
        match mac.mac_type.family() {
            Family::I82571 => {
                if let Some(alt) = i82571::reset_hw(&hw, mac, nvm, sem).await? {
                    mac.addr = alt;
                }
                self.laa_present = mac.mac_type == MacType::I82571;
            }
            Family::Ich8lan => ich8lan::reset_hw(&hw, mac, phy, nvm, sem, ich).await?,
            Family::Es2lan => return Err(Error::Unsupported("80003ES2LAN")),
        }
        // e1000_probe() reads the MAC address between reset_hw and the first
        // init_hw (e1000e_read_mac_addr); do the same the first time through so
        // init_rx_addrs() does not clear RAR[0] with an unknown address.
        if mac.addr == [0; 6] {
            if mac.mac_type == MacType::I82571
                && let Some(alt) = nvm.check_alt_mac_addr(&hw, sem, mac.port_b).await?
            {
                Mac::rar_set(&hw, &alt, 0);
            }
            let addr = Nvm::read_mac_addr_rar0(&hw);
            mac.perm_addr = addr;
            mac.addr = addr;
        }
        // For parts with AMT enabled, let the firmware know that the
        // network interface is in control
        if quirks.contains(Quirks::HAS_AMT) {
            Self::get_hw_control_regs(&hw, *quirks);
        }
        hw.write(WUC, 0);
        // mac.ops.init_hw
        let init = match mac.mac_type.family() {
            Family::I82571 => i82571::init_hw(&hw, mac, phy, nvm, sem, self.laa_present, 0).await,
            Family::Ich8lan => ich8lan::init_hw(&hw, mac, phy, nvm, sem, ich).await,
            Family::Es2lan => Err(Error::Unsupported("80003ES2LAN")),
        };
        if let Err(e) = init {
            log!(hal, Error, "e1000e: hardware error: {e}");
        }
        // e1000_update_mng_vlan(): manageability VLAN is a gap.
        // Enable h/w to recognize an 802.1Q VLAN Ethernet packet
        hw.write(VET, regs::ETH_P_8021Q);
        mac.reset_adaptive(&hw);
        // e1000e_systim_reset(): PTP is a gap.
        // Set EEE advertisement as appropriate
        if quirks.contains(Quirks::HAS_EEE) {
            let adv_addr = match phy.kind {
                PhyType::I82579 => Some(pr::I82579_EEE_ADVERTISEMENT),
                PhyType::I217 => Some(pr::I217_EEE_ADVERTISEMENT),
                _ => None,
            };
            if let Some(a) = adv_addr {
                sem.acquire_phy(&hw).await?;
                let v = if ich.eee_disable { 0 } else { cfg.eee_advert };
                let r = ich8lan::write_emi_reg_locked(&hw, phy, a, v).await;
                sem.release_phy(&hw);
                r?;
            } else {
                log!(
                    hal,
                    Error,
                    "e1000e: invalid PHY type setting EEE advertisement"
                );
            }
        }
        // speed up time to link by disabling smart power down
        if quirks.contains(Quirks::HAS_SMART_POWER_DOWN)
            && !cfg.smart_power_down
            && mac.media == MediaType::Copper
        {
            // ignore the return value: nothing different we would do if it failed
            let _ = phy
                .modify(&hw, sem, pr::IGP02E1000_PHY_POWER_MGMT, |v| {
                    v & !pr::IGP02E1000_PM_SPD
                })
                .await;
        }
        if mac.mac_type >= MacType::PchSpt && cfg.int_mode == IntMode::Legacy {
            hw.modify(regs::FEXTNVM7, |v| v | regs::ich::FEXTNVM7_SIDE_CLK_UNGATE);
            hw.modify(regs::FEXTNVM9, |v| {
                v | regs::ich::FEXTNVM9_IOSFSB_CLKGATE_DIS | regs::ich::FEXTNVM9_IOSFSB_CLKREQ_DIS
            });
        }
        self.link = LinkState::default();
        self.restart_now = false;
        mac.get_link_status = true;
        Ok(())
    }

    /// `e1000_flush_desc_rings()` (SPT+): read `PCICFG_DESC_RING_STATUS`
    /// from the function's configuration space; if `FLUSH_DESC_REQUIRED` is
    /// set and the Tx ring is programmed, flush the Tx ring, read the word
    /// again, and flush the Rx ring too if the bit is still set. Call it
    /// before [`reset`](Self::reset) when the device may be in the faulty
    /// state.
    pub async fn flush_desc_rings<C: PciConfig + ?Sized>(
        &mut self,
        hal: &H,
        tx: &mut TxQueue<H>,
        pci: &C,
    ) -> Result<(), Error> {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        // First, disable MULR fix in FEXTNVM11
        hw.modify(regs::FEXTNVM11, |v| {
            v | regs::ich::FEXTNVM11_DISABLE_MULR_FIX
        });
        // do nothing if we're not in faulty state, or if the queue is empty
        let tdlen_v = hw.read(tdlen(0));
        let hang_state = pci.read16(regs::PCICFG_DESC_RING_STATUS);
        if hang_state & regs::FLUSH_DESC_REQUIRED == 0 || tdlen_v == 0 {
            return Ok(());
        }
        // e1000_flush_tx_ring(): enable Tx, queue one descriptor pointing
        // at the ring itself, kick, wait.
        hw.modify(TCTL, |t| t.with(Tctl::EN, 1));
        let ring_addr = tx.bus_addr();
        let _ = tx.transmit(
            hal,
            core::iter::once(crate::tx::Segment::new(ring_addr, 512)),
            crate::tx::TxFlags::default(),
        );
        hw.sleep(self.cfg.timeouts.flush_tx).await;
        // recheck, maybe the fault is caused by the rx ring
        if pci.read16(regs::PCICFG_DESC_RING_STATUS) & regs::FLUSH_DESC_REQUIRED != 0 {
            // e1000_flush_rx_ring()
            let rctl = hw.read(RCTL);
            hw.write(RCTL, rctl.without(Rctl::EN));
            hw.flush();
            hw.sleep(self.cfg.timeouts.flush_rx).await;
            hw.modify(rxdctl(0), |v| {
                (v & 0xFFFF_C000) | 0x1F | (1 << 8) | regs::RXDCTL_THRESH_UNIT_DESC
            });
            hw.write(RCTL, rctl.with(Rctl::EN, 1));
            hw.flush();
            hw.sleep(self.cfg.timeouts.flush_rx).await;
            hw.write(RCTL, rctl.without(Rctl::EN));
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // MAC address, NVM
    // ------------------------------------------------------------------

    /// `e1000e_read_mac_addr()`: on 82571 install the alternate address if
    /// present, then read `RAR[0]`. Records `perm_addr` and `addr`.
    pub async fn read_mac_addr(&mut self, hal: &H) -> Result<[u8; 6], Error> {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        if self.mac.mac_type == MacType::I82571
            && let Some(alt) = self
                .nvm
                .check_alt_mac_addr(&hw, &mut self.sem, self.mac.port_b)
                .await?
        {
            Mac::rar_set(&hw, &alt, 0);
        }
        let addr = Nvm::read_mac_addr_rar0(&hw);
        self.mac.perm_addr = addr;
        self.mac.addr = addr;
        Ok(addr)
    }

    /// The MAC address words of the NVM (what the hardware loaded into
    /// `RAR[0]` at reset); independent of the RAR contents.
    pub async fn read_mac_addr_from_nvm(&mut self, hal: &H) -> Result<[u8; 6], Error> {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        self.nvm.read_mac_addr_words(&hw, &mut self.sem).await
    }

    /// `e1000_set_mac()`: program a locally administered address into
    /// `RAR[0]` (and `RAR[14]` on 82571, `FLAG_RESET_OVERWRITES_LAA`).
    pub fn set_mac_addr(&mut self, hal: &H, addr: [u8; 6]) {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        self.mac.addr = addr;
        Mac::rar_set(&hw, &addr, 0);
        if self.quirks.contains(Quirks::RESET_OVERWRITES_LAA) {
            // e1000e_set_laa_state_82571(hw, true)
            self.laa_present = true;
            Mac::rar_set(&hw, &addr, usize::from(self.mac.rar_entry_count) - 1);
        }
    }

    /// `e1000_validate_nvm_checksum()`.
    pub async fn validate_nvm_checksum(&mut self, hal: &H) -> Result<(), Error> {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        let r = self.nvm.validate_checksum(&hw, &mut self.sem).await;
        if r.is_err() {
            // e1000_probe(): "The NVM Checksum Is Not Valid" (fatal there; a
            // caller here may choose to continue, as the e1000e_eeprom_checks
            // warning path does).
            log!(hal, Error, "e1000e: The NVM Checksum Is Not Valid");
        }
        r
    }

    /// Read NVM words (`e1000_read_nvm()`).
    pub async fn read_nvm(&mut self, hal: &H, offset: u16, data: &mut [u16]) -> Result<(), Error> {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        self.nvm.read(&hw, &mut self.sem, offset, data).await
    }

    /// Read a PHY register (`e1e_rphy()`).
    pub async fn read_phy(&mut self, hal: &H, offset: u32) -> Result<u16, Error> {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        self.phy.read(&hw, &mut self.sem, offset).await
    }

    /// Write a PHY register (`e1e_wphy()`).
    pub async fn write_phy(&mut self, hal: &H, offset: u32, data: u16) -> Result<(), Error> {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        self.phy.write(&hw, &mut self.sem, offset, data).await
    }

    // ------------------------------------------------------------------
    // Hardware control (firmware handshake)
    // ------------------------------------------------------------------

    fn get_hw_control_regs(hw: &Hw<'_, H>, quirks: Quirks) {
        if quirks.contains(Quirks::HAS_SWSM_ON_LOAD) {
            hw.modify(SWSM, |s| s.with(Swsm::DRV_LOAD, 1));
        } else if quirks.contains(Quirks::HAS_CTRLEXT_ON_LOAD) {
            hw.modify(CTRL_EXT, |c| c.with(CtrlExt::DRV_LOAD, 1));
        }
    }

    /// `e1000e_get_hw_control()`: tell firmware the driver has taken over.
    pub fn get_hw_control(&self, hal: &H) {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        Self::get_hw_control_regs(&hw, self.quirks);
    }

    /// `e1000e_release_hw_control()`.
    pub fn release_hw_control(&self, hal: &H) {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        if self.quirks.contains(Quirks::HAS_SWSM_ON_LOAD) {
            hw.modify(SWSM, |s| s.without(Swsm::DRV_LOAD));
        } else if self.quirks.contains(Quirks::HAS_CTRLEXT_ON_LOAD) {
            hw.modify(CTRL_EXT, |c| c.without(CtrlExt::DRV_LOAD));
        }
    }

    // ------------------------------------------------------------------
    // Rings
    // ------------------------------------------------------------------

    /// `e1000_configure()`: filters, Tx, `RCTL`, Rx. The caller then posts
    /// Rx buffers (`refill` + `kick`) and calls [`up`](Self::up).
    pub async fn configure(
        &mut self,
        hal: &H,
        tx: &mut TxQueue<H>,
        rx: &mut RxQueue<H>,
        mode: RxMode<'_>,
    ) -> Result<(), Error> {
        self.set_rx_mode(hal, mode);
        // e1000_restore_vlan(), e1000_init_manageability_pt(): gaps.
        self.configure_tx(hal, tx);
        self.configure_rx(hal, rx).await
    }

    /// `e1000_configure_tx()`.
    pub fn configure_tx(&mut self, hal: &H, tx: &mut TxQueue<H>) {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        let n = usize::from(tx.index());
        let base = tx.bus_addr().0;
        hw.write(tdbal(n), base as u32);
        hw.write(tdbah(n), (base >> 32) as u32);
        hw.write(tdlen(n), tx.len_bytes());
        hw.write(tdh(n), 0);
        hw.write(tdt(n), 0);
        tx.reset();
        tx.set_limits(self.tx_limits());
        // Set the Tx Interrupt Delay register; Tx irq moderation
        hw.write(TIDV, self.cfg.tx_int_delay);
        hw.write(TADV, self.cfg.tx_abs_int_delay);
        if self.quirks.contains(Quirks::DMA_BURST) {
            hw.modify(txdctl(n), |t| {
                let keep = t
                    .without(regs::Txdctl::PTHRESH)
                    .without(regs::Txdctl::HTHRESH)
                    .without(regs::Txdctl::WTHRESH);
                regs::Txdctl(keep.0 | regs::TXDCTL_DMA_BURST_ENABLE)
            });
        }
        // erratum work around: set txdctl the same for both queues
        let same = hw.read(txdctl(0));
        hw.write(txdctl(1), same);
        // Program the Transmit Control Register
        let mut tctl = hw
            .read(TCTL)
            .with(Tctl::CT, regs::COLLISION_THRESHOLD)
            .with(Tctl::PSP, 1)
            .with(Tctl::RTLC, 1);
        if self.quirks.contains(Quirks::TARC_SPEED_MODE_BIT) {
            // set the speed mode bit, we'll clear it if we're not at gigabit link later
            hw.modify(tarc(0), |t| t | i82571::TARC0_SPEED_MODE_BIT);
        }
        // errata: program both queues to unweighted RR
        if self.quirks.contains(Quirks::TARC_SET_BIT_ZERO) {
            hw.modify(tarc(0), |t| t | 1);
            hw.modify(tarc(1), |t| t | 1);
        }
        tctl = Tctl(tctl.0);
        hw.write(TCTL, tctl);
        Mac::config_collision_dist(&hw);
        // SPT and KBL Si errata workaround to avoid data corruption
        if self.mac.mac_type == MacType::PchSpt {
            hw.modify(IOSFPC, |v| v | Rctl(0).with(Rctl::RDMTS, 1).0);
            hw.modify(tarc(0), |t| {
                (t & !regs::ich::TARC0_CB_MULTIQ_3_REQ) | regs::ich::TARC0_CB_MULTIQ_2_REQ
            });
        }
    }

    /// `e1000_setup_rctl()` + `e1000_configure_rx()`: `RCTL` (without
    /// packet split), `RFCTL.EXTEN`, `RXDCTL` bursting, delay timers, ITR,
    /// auto-mask, the ring registers, `RXCSUM`, then `RCTL.EN`.
    pub async fn configure_rx(&mut self, hal: &H, rx: &mut RxQueue<H>) -> Result<(), Error> {
        let Self {
            regs,
            flash,
            cfg,
            quirks,
            mac,
            phy,
            sem,
            ..
        } = self;
        let hw = Self::hw(regs, flash.as_ref(), &cfg.timeouts, hal);
        // Workaround Si errata on PCHx - configure jumbo frame flow.
        if mac.mac_type >= MacType::Pch2lan
            && let Err(e) = ich8lan::lv_jumbo_workaround(&hw, mac, phy, sem, cfg.jumbo()).await
        {
            log!(
                hal,
                Debug,
                "e1000e: failed to enable|disable jumbo frame workaround mode: {e}"
            );
        }
        // --- e1000_setup_rctl() ---
        let mut rctl = hw.read(RCTL);
        rctl = rctl
            .with(Rctl::MO, mac.mc_filter_type)
            .with(Rctl::EN, 1)
            .with(Rctl::BAM, 1)
            .with(Rctl::LBM, 0)
            .with(Rctl::RDMTS, 0)
            .without(Rctl::SBP)
            .with(Rctl::LPE, u32::from(cfg.jumbo()))
            .with(
                Rctl::SECRC,
                u32::from(quirks.contains(Quirks::CRC_STRIPPING)),
            );
        // Workaround Si errata on 82577 PHY - configure IPG for jumbos
        if phy.kind == PhyType::I82577 && rctl.is_set(Rctl::LPE) {
            let _ = phy
                .modify(&hw, sem, phy::PhyReg::new(770, 26), |v| {
                    (v & 0xfff8) | (1 << 2)
                })
                .await;
            let v22 = phy.read(&hw, sem, 22u32).await.unwrap_or(0);
            let _ = phy.write(&hw, sem, 0x10u32, 0x2823).await;
            let _ = phy.write(&hw, sem, 0x11u32, 0x0003).await;
            let _ = phy.write(&hw, sem, 22u32, (v22 & 0x0fff) | (1 << 14)).await;
        }
        let (bsize, bsex) = cfg.rx_buffer_len.rctl_encoding();
        rctl = rctl
            .with(Rctl::BSIZE, bsize)
            .with(Rctl::BSEX, bsex)
            .with(Rctl::DTYP, 0);
        // Enable Extended Status in all Receive Descriptors
        hw.modify(RFCTL, |r| {
            r.with(Rfctl::EXTEN, u32::from(cfg.rx_format == RxFormat::Extended))
        });
        // Packet split (e1000_alloc_rx_buffers_ps) is a gap; rx_ps_pages = 0.
        if cfg.rx_all {
            rctl = rctl
                .with(Rctl::SBP, 1)
                .with(Rctl::BAM, 1)
                .with(Rctl::PMCF, 1)
                .without(Rctl::VFE)
                .without(Rctl::DPF)
                .without(Rctl::CFIEN);
        }
        hw.write(RCTL, rctl);
        self.restart_now = false;
        // --- e1000_configure_rx() ---
        // disable receives while setting up the descriptors
        let rctl = hw.read(RCTL);
        if !quirks.contains(Quirks::NO_DISABLE_RX) {
            hw.write(RCTL, rctl.without(Rctl::EN));
        }
        hw.flush();
        hw.sleep(cfg.timeouts.rctl_disable_settle).await;
        if quirks.contains(Quirks::DMA_BURST) {
            hw.write(rxdctl(0), regs::RXDCTL_DMA_BURST_ENABLE);
            hw.write(rxdctl(1), regs::RXDCTL_DMA_BURST_ENABLE);
        }
        hw.write(RDTR, cfg.rx_int_delay);
        hw.write(RADV, cfg.rx_abs_int_delay);
        if cfg.itr_setting != 0 && self.itr.itr != 0 {
            irq::write_itr(hw.regs, cfg.int_mode == IntMode::MsiX, self.itr.itr);
        }
        // Auto-Mask interrupts upon ICR access
        hw.modify(CTRL_EXT, |c| c.with(CtrlExt::IAME, 1));
        hw.write(IAM, u32::MAX);
        hw.flush();
        let n = usize::from(rx.index());
        let base = rx.bus_addr().0;
        hw.write(rdbal(n), base as u32);
        hw.write(rdbah(n), (base >> 32) as u32);
        hw.write(rdlen(n), rx.len_bytes());
        hw.write(rdh(n), 0);
        hw.write(rdt(n), 0);
        rx.reset();
        rx.set_options(RxOptions {
            format: cfg.rx_format,
            crc_stripped: quirks.contains(Quirks::CRC_STRIPPING),
            accept_errors: cfg.rx_all,
            verify_tail: quirks.contains(Quirks::PCIM2PCI_ARBITER_WA),
        });
        // Enable Receive Checksum Offload for TCP and UDP
        hw.modify(RXCSUM, |r| {
            r.with(Rxcsum::TUOFL, u32::from(cfg.rx_checksum))
        });
        // With jumbo frames, excessive C-state transition latencies result
        // in dropped transactions (the pm_qos request is the caller's).
        if cfg.jumbo() && quirks.contains(Quirks::IS_ICH) {
            hw.modify(rxdctl(0), |v| v | 0x3 | (1 << 8));
        }
        // Enable Receives
        hw.write(RCTL, rctl);
        Ok(())
    }

    /// `e1000e_set_rx_mode()`: promiscuous/multicast bits, the MTA, the
    /// spare RARs, VLAN filter and strip.
    pub fn set_rx_mode(&mut self, hal: &H, mode: RxMode<'_>) {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        let mut rctl = hw.read(RCTL).without(Rctl::UPE).without(Rctl::MPE);
        if mode.promiscuous {
            rctl = rctl.with(Rctl::UPE, 1).with(Rctl::MPE, 1);
            // Do not hardware filter VLANs in promisc mode
            rctl = rctl.without(Rctl::VFE).without(Rctl::CFIEN);
        } else {
            if mode.all_multicast {
                rctl = rctl.with(Rctl::MPE, 1);
            } else {
                self.mac.update_mc_addr_list(&hw, mode.multicast);
            }
            if self.quirks.contains(Quirks::HAS_HW_VLAN_FILTER) && mode.vlan_filter {
                rctl = rctl.with(Rctl::VFE, 1).with(Rctl::CFIEN, 1);
            }
            // e1000e_write_uc_addr_list(): spare RARs, written in reverse
            // order; the leftovers zeroed. Insufficient space -> UPE.
            let mut spare = usize::from(self.mac.rar_entry_count) - 1;
            if self.quirks.contains(Quirks::RESET_OVERWRITES_LAA) {
                spare -= 1;
            }
            if mode.unicast.len() > spare {
                rctl = rctl.with(Rctl::UPE, 1);
            } else {
                let mut idx = spare;
                for a in mode.unicast {
                    Mac::rar_set(&hw, a, idx);
                    idx -= 1;
                }
                while idx > 0 {
                    hw.write(rah(idx), regs::Rah(0));
                    hw.write(ral(idx), 0);
                    idx -= 1;
                }
                hw.flush();
            }
        }
        hw.write(RCTL, rctl);
        hw.modify(CTRL, |c| c.with(Ctrl::VME, u32::from(mode.vlan_strip)));
    }

    /// `e1000_vlan_rx_add_vid()` / `e1000_vlan_rx_kill_vid()`: set or clear
    /// a VLAN id in the filter table.
    pub fn set_vlan_filter(&self, hal: &H, vid: u16, on: bool) {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        let index = usize::from((vid >> 5) & 0x7F);
        let bit = 1u32 << (vid & 0x1F);
        let v = hw.read(vfta(index));
        Mac::write_vfta(&hw, index, if on { v | bit } else { v & !bit });
    }

    // ------------------------------------------------------------------
    // Up / down
    // ------------------------------------------------------------------

    /// `e1000e_up()` after `e1000_configure()`: MSI-X vectors if in use,
    /// enable interrupts, and trigger an LSC so the watchdog runs.
    pub fn up(&mut self, hal: &H) {
        if self.cfg.int_mode == IntMode::MsiX {
            self.configure_msix(hal);
        }
        self.irq_enable(hal);
        self.trigger_lsc(hal);
        self.state = State::Up;
    }

    /// `e1000e_down(reset = false)`: stop Rx/Tx, mask interrupts, flush
    /// partial descriptor writebacks, forget link. The caller resets its
    /// queues (`TxQueue::reset`, `RxQueue::reset`) afterwards.
    pub async fn down(&mut self, hal: &H) {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        let rctl = hw.read(RCTL);
        if !self.quirks.contains(Quirks::NO_DISABLE_RX) {
            hw.write(RCTL, rctl.without(Rctl::EN));
        }
        hw.modify(TCTL, |t| t.without(Tctl::EN));
        hw.flush();
        hw.sleep(self.cfg.timeouts.after_tx_rx_disable).await;
        irq::irq_disable(hw.regs, self.cfg.int_mode == IntMode::MsiX);
        self.flush_descriptors(hal);
        self.link = LinkState::default();
        if self.mac.mac_type >= MacType::Pch2lan && self.cfg.jumbo() {
            let Self { mac, phy, sem, .. } = self;
            if let Err(e) = ich8lan::lv_jumbo_workaround(&hw, mac, phy, sem, false).await {
                log!(
                    hal,
                    Debug,
                    "e1000e: failed to disable jumbo frame workaround mode: {e}"
                );
            }
        }
        self.state = State::Down;
    }

    /// `e1000e_flush_descriptors()`: on `DMA_BURST` parts, force pending
    /// descriptor writebacks with `TIDV.FPD`/`RDTR.FPD` (written twice).
    pub fn flush_descriptors(&self, hal: &H) {
        if !self.quirks.contains(Quirks::DMA_BURST) {
            return;
        }
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        for _ in 0..2 {
            hw.write(TIDV, self.cfg.tx_int_delay | regs::FPD);
            hw.write(RDTR, self.cfg.rx_int_delay | regs::FPD);
            hw.flush();
        }
    }

    // ------------------------------------------------------------------
    // Interrupts
    // ------------------------------------------------------------------

    /// `e1000_configure_msix()`. Records `eiac_mask`.
    pub fn configure_msix(&mut self, hal: &H) {
        let _ = hal;
        self.eiac_mask = irq::configure_msix(
            &self.regs,
            self.mac.mac_type,
            MsixVectors::LINUX,
            self.itr.itr,
            self.itr.itr,
        );
    }
    /// `e1000_irq_enable()`.
    pub fn irq_enable(&self, hal: &H) {
        let _ = hal;
        irq::irq_enable(
            &self.regs,
            self.cfg.int_mode,
            self.eiac_mask,
            self.mac.mac_type,
        );
    }
    /// `e1000_irq_disable()`.
    pub fn irq_disable(&self, hal: &H) {
        let _ = hal;
        irq::irq_disable(&self.regs, self.cfg.int_mode == IntMode::MsiX);
    }
    /// `e1000e_trigger_lsc()`: fire a link status change interrupt to start
    /// the watchdog.
    pub fn trigger_lsc(&self, hal: &H) {
        let _ = hal;
        let mut c = Icr(0).with(Icr::LSC, 1);
        if self.cfg.int_mode == IntMode::MsiX {
            c = c.with(Icr::OTHER, 1);
        }
        irq::set_causes(&self.regs, c);
    }
    /// Read and clear `ICR` and apply the top of `e1000_intr()`: an LSC sets
    /// `get_link_status` (the watchdog does the rest); with
    /// `RX_NEEDS_RESTART` and carrier on, receives are disabled until the
    /// watchdog restarts them. In MSI-X mode the "other" handler also
    /// re-sets the auto-cleared causes (`e1000_msix_other()`).
    pub fn handle_icr(&mut self, hal: &H) -> IrqEvents {
        let _ = hal;
        let icr = irq::read_icr(&self.regs);
        let ev = irq::decode_icr(icr, self.mac.mac_type);
        if self.cfg.int_mode == IntMode::MsiX && icr.intersects(self.eiac_mask) {
            irq::set_causes(&self.regs, icr.and(self.eiac_mask));
        }
        if ev.link_change || ev.rx_seq_error {
            self.mac.get_link_status = true;
            if self.link.up && self.quirks.contains(Quirks::RX_NEEDS_RESTART) {
                self.regs.modify(RCTL, |r| r.without(Rctl::EN));
                self.restart_now = true;
            }
        }
        ev
    }
    /// Re-arm the "other" vector after `handle_icr` in MSI-X mode
    /// (`e1000_msix_other()`: `ew32(IMS, E1000_IMS_OTHER | IMS_OTHER_MASK)`).
    pub fn rearm_other(&self, hal: &H) {
        let _ = hal;
        irq::unmask(&self.regs, Icr(0).with(Icr::OTHER, 1).or(Icr::OTHER_MASK));
    }
    /// Re-arm a queue vector after its handler (`ew32(IMS, ring->ims_val)`).
    pub fn rearm_queue(&self, hal: &H, causes: Icr) {
        let _ = hal;
        irq::unmask(&self.regs, causes);
    }

    /// `e1000_set_itr()` + `e1000e_write_itr()`: feed this interrupt's
    /// traffic to the moderation algorithm and program the result.
    pub fn update_itr(
        &mut self,
        hal: &H,
        tx_packets: u32,
        tx_bytes: u32,
        rx_packets: u32,
        rx_bytes: u32,
    ) {
        let _ = hal;
        let gigabit = self.link.speed == Some(Speed::S1000);
        if let Some(itr) = self.itr.step(
            gigabit,
            self.aim_disabled,
            tx_packets,
            tx_bytes,
            rx_packets,
            rx_bytes,
        ) {
            irq::write_itr(&self.regs, self.cfg.int_mode == IntMode::MsiX, itr);
        }
    }

    /// The watchdog's "simple mode" throttle (`itr_setting == 4`) from
    /// the good-octet deltas since the last tick.
    pub fn update_simple_itr(&self, hal: &H, gotc: u32, gorc: u32) {
        let _ = hal;
        if self.cfg.itr_setting == 4 {
            irq::write_itr(
                &self.regs,
                self.cfg.int_mode == IntMode::MsiX,
                irq::simple_itr(gotc, gorc),
            );
        }
    }

    // ------------------------------------------------------------------
    // Link
    // ------------------------------------------------------------------

    /// `e1000e_has_link()`: run the media's link check.
    pub async fn has_link(&mut self, hal: &H) -> Result<bool, Error> {
        let Self {
            regs,
            flash,
            cfg,
            mac,
            phy,
            sem,
            ich,
            ..
        } = self;
        let hw = Self::hw(regs, flash.as_ref(), &cfg.timeouts, hal);
        let r = match mac.media {
            MediaType::Copper => {
                if !mac.get_link_status {
                    return Ok(true);
                }
                match mac.mac_type.family() {
                    Family::Ich8lan => {
                        ich8lan::check_for_copper_link(&hw, mac, phy, sem, ich).await
                    }
                    _ => mac.check_for_copper_link(&hw, phy, sem).await,
                }
            }
            MediaType::Fiber => mac.check_for_fiber_link(&hw),
            MediaType::InternalSerdes => match mac.mac_type.family() {
                Family::I82571 => i82571::check_for_serdes_link_82571(&hw, mac).await,
                _ => mac.check_for_serdes_link(&hw).await,
            },
        };
        match r {
            Ok(up) => Ok(up),
            Err(Error::Config(_)) if mac.media == MediaType::Copper => {
                // -E1000_ERR_CONFIG from a forced link: link is up.
                Ok(!mac.get_link_status)
            }
            Err(e) => {
                if phy.kind == PhyType::Igp3
                    && hw.read(CTRL).0 & regs::PhyCtrl(0).with(regs::PhyCtrl::GBE_DISABLE, 1).0 != 0
                {
                    log!(
                        hal,
                        Info,
                        "e1000e: gigabit has been disabled, downgrading speed"
                    );
                }
                Err(e)
            }
        }
    }

    /// The link half of `e1000_watchdog_task()`: detect transitions,
    /// program speed-dependent bits, enable the transmitter on link up,
    /// run the 82574 PHY hang check, keep the LAA in `RAR[0]`.
    pub async fn watchdog(&mut self, hal: &H) -> Result<LinkEvent, Error> {
        let link = self.has_link(hal).await?;
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        let mut event = LinkEvent::NoChange;
        if link && self.link.up {
            // make sure the receive unit is started
            if self.quirks.contains(Quirks::RX_NEEDS_RESTART) && self.restart_now {
                hw.modify(RCTL, |r| r.with(Rctl::EN, 1));
                self.restart_now = false;
            }
        } else if link {
            // Checking if MAC is in DMoff state (FW_VALID parts)
            if hw.read(FWSM).is_set(Fwsm::FW_VALID) && hw.read(STATUS).is_set(Status::PCIM_STATE) {
                let t = self.cfg.timeouts;
                let r = hw
                    .wait_bit(
                        Wait::DmoffExit,
                        STATUS,
                        Status::PCIM_STATE,
                        false,
                        t.dmoff_exit,
                        t.dmoff_poll,
                    )
                    .await;
                if r.is_ok() {
                    let Self { mac, phy, sem, .. } = self;
                    let _ = phy
                        .hw_reset_generic(&hw, sem, Self::cfg_done(mac.mac_type), mac.port_b)
                        .await;
                } else {
                    log!(hal, Debug, "e1000e: error in exiting dmoff");
                }
            }
            let (speed, duplex) = {
                let Self {
                    mac,
                    phy,
                    nvm,
                    sem,
                    ich,
                    ..
                } = self;
                match mac.mac_type.family() {
                    Family::Ich8lan => {
                        ich8lan::get_link_up_info(&hw, mac, phy, nvm, sem, ich).await?
                    }
                    _ => mac.get_speed_and_duplex(&hw),
                }
            };
            log!(
                hal,
                Info,
                "e1000e: NIC Link is Up {} Mbps {:?} Duplex, Flow Control: {:?}",
                speed.mbps(),
                duplex,
                self.mac.fc.current_mode
            );
            // check if SmartSpeed worked
            {
                let Self { phy, sem, .. } = self;
                let _ = phy.check_downshift(&hw, sem).await;
            }
            if self.phy.speed_downgraded {
                log!(hal, Warn, "e1000e: link speed was downgraded by SmartSpeed");
            }
            // adjust timeout factor according to speed/duplex
            let txb2b = speed == Speed::S1000;
            self.tx_timeout_factor = match speed {
                Speed::S10 => 16,
                Speed::S100 => 10,
                Speed::S1000 => 1,
            };
            // workaround: re-program speed mode bit after link-up event
            if self.quirks.contains(Quirks::TARC_SPEED_MODE_BIT) && !txb2b {
                hw.modify(tarc(0), |t| t & !i82571::TARC0_SPEED_MODE_BIT);
            }
            // enable transmits in the hardware, need to do this after setting TARC(0)
            hw.modify(TCTL, |t| t.with(Tctl::EN, 1));
            self.link = LinkState {
                up: true,
                speed: Some(speed),
                duplex: Some(duplex),
                downgraded: self.phy.speed_downgraded,
            };
            event = LinkEvent::Up { speed, duplex };
        } else if self.link.up {
            log!(hal, Info, "e1000e: NIC Link is Down");
            self.link = LinkState::default();
            event = LinkEvent::Down;
            // 8000ES2LAN requires a Rx packet buffer work-around on link
            // down event; reset the controller to flush the Rx packet buffer.
            if self.quirks.contains(Quirks::RX_NEEDS_RESTART) {
                self.restart_now = true;
            }
        }
        if self.restart_now {
            return Ok(LinkEvent::ResetRequired);
        }
        // With 82571 controllers, LAA may be overwritten due to controller
        // reset from the other port. Set the appropriate LAA in RAR[0]
        if self.laa_present && self.mac.mac_type == MacType::I82571 {
            Mac::rar_set(&hw, &self.mac.addr, 0);
        }
        if self.quirks.contains(Quirks::CHECK_PHY_HANG) {
            let Self { phy, sem, .. } = self;
            if i82571::check_phy_82574(&hw, phy, sem).await {
                self.phy_hang_count += 1;
            } else {
                self.phy_hang_count = 0;
            }
            if self.phy_hang_count > 1 {
                self.phy_hang_count = 0;
                log!(hal, Debug, "e1000e: PHY appears hung - resetting");
                return Err(Error::PhyHung);
            }
        }
        Ok(event)
    }

    /// `e1000e_update_adaptive()` from the watchdog's statistics deltas.
    pub fn update_adaptive(&mut self, hal: &H, collision_delta: u32, tx_packet_delta: u32) {
        let hw = Self::hw(&self.regs, self.flash.as_ref(), &self.cfg.timeouts, hal);
        self.mac
            .update_adaptive(&hw, collision_delta, tx_packet_delta);
    }

    /// `e1000_watchdog_task()`'s "cause software interrupt to ensure Rx
    /// ring is cleaned".
    pub fn poke_rx(&self, hal: &H) {
        let _ = hal;
        let c = if self.cfg.int_mode == IntMode::MsiX {
            Icr(0).with(Icr::RXQ0, 1)
        } else {
            Icr(0).with(Icr::RXDMT0, 1)
        };
        irq::set_causes(&self.regs, c);
    }

    const fn cfg_done(mac: MacType) -> phy::CfgDone {
        match mac.family() {
            Family::I82571 => match mac {
                MacType::I82571 | MacType::I82572 => phy::CfgDone::Eemngctl,
                _ => phy::CfgDone::Delay,
            },
            Family::Ich8lan => phy::CfgDone::Ich8lan,
            Family::Es2lan => phy::CfgDone::Delay,
        }
    }

    /// `e1000e_power_up_phy()`: clear `BMCR.PDOWN` and set up the link
    /// again. Must be followed by [`reset`](Self::reset).
    pub async fn power_up_phy(&mut self, hal: &H) -> Result<(), Error> {
        let Self {
            regs,
            flash,
            cfg,
            mac,
            phy,
            nvm,
            sem,
            ich,
            ..
        } = self;
        let hw = Self::hw(regs, flash.as_ref(), &cfg.timeouts, hal);
        if mac.media == MediaType::Copper {
            phy.power_up(&hw, sem).await?;
        }
        match mac.mac_type.family() {
            Family::I82571 => i82571::setup_link(&hw, mac, phy, nvm, sem).await,
            Family::Ich8lan => ich8lan::setup_link(&hw, mac, phy, nvm, sem, ich).await,
            Family::Es2lan => Err(Error::Unsupported("80003ES2LAN")),
        }
    }

    /// `e1000_power_down_phy()`: power the PHY down unless manageability
    /// or a firmware reset block needs it (`e1000_power_down_phy_copper_82571()`,
    /// `e1000_power_down_phy_copper_ich8lan()`).
    pub async fn power_down_phy(&mut self, hal: &H) -> Result<(), Error> {
        let Self {
            regs,
            flash,
            cfg,
            mac,
            phy,
            nvm,
            sem,
            ..
        } = self;
        if mac.media != MediaType::Copper {
            return Ok(());
        }
        let hw = Self::hw(regs, flash.as_ref(), &cfg.timeouts, hal);
        let mng = match mac.mac_type {
            MacType::I82574 | MacType::I82583 => nvm.mng_mode_82574(&hw, sem).await?,
            m if m.family() == Family::Ich8lan => ich8lan::check_mng_mode(&hw, m),
            _ => i82571::check_mng_mode_82573(&hw),
        };
        if !(mng || phy.check_reset_block(&hw).await) {
            phy.power_down(&hw, sem).await?;
        }
        Ok(())
    }

    /// `e1000e_set_d0_lplu_state` for the family (used by the caller's
    /// power management).
    pub async fn set_d0_lplu(&mut self, hal: &H, active: bool) -> Result<(), Error> {
        let Self {
            regs,
            flash,
            cfg,
            mac,
            phy,
            sem,
            ..
        } = self;
        let hw = Self::hw(regs, flash.as_ref(), &cfg.timeouts, hal);
        match mac.mac_type {
            MacType::I82574 | MacType::I82583 => {
                i82571::set_d0_lplu_state_82574(&hw, active);
                Ok(())
            }
            MacType::I82571 | MacType::I82572 | MacType::I82573 => {
                i82571::set_d0_lplu_state_82571(&hw, phy, sem, active).await
            }
            m if m >= MacType::Pchlan => {
                ich8lan::set_lplu_state_pchlan(&hw, phy, sem, active).await
            }
            _ => ich8lan::set_d0_lplu_state(&hw, phy, sem, active).await,
        }
    }

    /// Current `ICR` without side effects is impossible (read clears); this
    /// reads `STATUS` for callers that want a liveness check.
    #[must_use]
    pub fn status(&self) -> Status {
        self.regs.read(STATUS)
    }

    /// Mark the controller failed (the caller saw a Tx hang or a
    /// [`Error::DoorbellRejected`]); the next step is [`reset`](Self::reset).
    pub fn mark_failed(&mut self) {
        self.state = State::Failed;
    }

    /// `ICR` as last read is not kept; expose the raw read for handlers
    /// that want the register value itself.
    pub fn read_icr_raw(&self) -> Icr {
        self.regs.read(ICR)
    }

    /// The DMA buffer alignment the rings need.
    pub const RING_ALIGN: u64 = crate::tx::RING_ALIGN;

    /// Suggested ring sizes (`E1000_DEFAULT_TXD`/`RXD`).
    pub const DEFAULT_RING: u32 = crate::tx::DEFAULT_RING;

    /// Bytes of descriptor memory for `count` descriptors.
    #[must_use]
    pub const fn ring_bytes(count: u32) -> usize {
        count as usize * crate::wire::DESC_SIZE
    }

    /// Does `buf` satisfy the ring requirements?
    pub fn check_ring_buffer(buf: &H::Dma, count: u32) -> Result<(), Error> {
        crate::tx::check_ring_buffer(buf, count).map_err(Error::from)
    }

    /// The poll interval a polled (interrupt-less) caller might use for
    /// the data path; purely advisory.
    pub const POLL_INTERVAL: Duration = Duration::from_micros(50);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_defaults_match_param_c() {
        let c = Config::for_pci(PciId::new(quirks::VENDOR_INTEL, quirks::dev_id::I82574L)).unwrap();
        assert_eq!(c.max_frame_size(), 1522);
        assert!(!c.jumbo());
        assert_eq!(
            (
                c.tx_int_delay,
                c.tx_abs_int_delay,
                c.rx_int_delay,
                c.rx_abs_int_delay
            ),
            (8, 32, 0, 8)
        );
        assert_eq!(c.itr_setting, 3);
        assert_eq!(c.int_mode, IntMode::MsiX);
        assert!(c.crc_stripping);
        let c = Config::for_pci(PciId::new(
            quirks::VENDOR_INTEL,
            quirks::dev_id::I82571EB_COPPER,
        ))
        .unwrap();
        assert_eq!(c.int_mode, IntMode::Msi);
        assert!(matches!(
            Config::for_pci(PciId::new(0x1b36, 0x10)),
            Err(Error::Invalid(Invalid::UnknownDevice(_)))
        ));
    }
}
