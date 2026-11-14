//! The MAC: address filters, flow control, link detection and the generic
//! link setup shared by every family (Linux `mac.c`, plus the generic parts
//! of `phy.c` that drive the MAC: `e1000e_setup_copper_link()`,
//! `e1000e_phy_force_speed_duplex_setup()`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Mac::rar_set`] / [`Mac::init_rx_addrs`] | `e1000e_rar_set_generic()` / `e1000e_init_rx_addrs()` |
//! | [`Mac::update_mc_addr_list`] / [`mc_hash`] | `e1000e_update_mc_addr_list_generic()` / `e1000_hash_mc_addr()` |
//! | [`Mac::clear_vfta`] / [`Mac::write_vfta`] | `e1000_clear_vfta_generic()` / `e1000_write_vfta_generic()` |
//! | [`Mac::check_for_copper_link`] | `e1000e_check_for_copper_link()` |
//! | [`Mac::check_for_fiber_link`] / [`Mac::check_for_serdes_link`] | `e1000e_check_for_fiber_link()` / `e1000e_check_for_serdes_link()` |
//! | [`Mac::setup_link_generic`] | `e1000e_setup_link_generic()` |
//! | [`Mac::setup_copper_link`] | `e1000e_setup_copper_link()` |
//! | [`Mac::setup_fiber_serdes_link`] | `e1000e_setup_fiber_serdes_link()` |
//! | [`Mac::config_fc_after_link_up`] / [`resolve_fc`] | `e1000e_config_fc_after_link_up()` |
//! | [`Mac::force_mac_fc`] / [`Mac::set_fc_watermarks`] | `e1000e_force_mac_fc()` / `e1000e_set_fc_watermarks()` |
//! | [`Mac::get_speed_and_duplex`] | `e1000e_get_speed_and_duplex_copper()` / `_fiber_serdes()` |
//! | [`Mac::disable_pcie_master`] | `e1000e_disable_pcie_master()` |
//! | [`Mac::get_auto_rd_done`] | `e1000e_get_auto_rd_done()` |
//! | [`Mac::id_led_init`] and the LED methods | `e1000e_id_led_init_generic()`, `e1000e_setup_led_generic()`, ... |
//! | [`Mac::reset_adaptive`] / [`Mac::update_adaptive`] | `e1000e_reset_adaptive()` / `e1000e_update_adaptive()` |
//! | [`fc_thresholds`] | the flow-control part of `e1000e_reset()` |

use pure_hw::{Hal, Mmio, log};

use crate::error::{Error, Wait};
use crate::hw::Hw;
use crate::nvm::Nvm;
use crate::phy::{Phy, adv, mii};
use crate::quirks::{MacType, MediaType, PhyType};
use crate::regs::{
    self, AIT, CTRL, Ctrl, EECD, Eecd, FC_PAUSE_TIME, FCAH, FCAL, FCRT_MASK, FCRTH, FCRTL,
    FCRTL_XONE, FCT, FCTTV, GCR, LEDCTL, PCS_ANADV, PCS_LCTL, PCS_LCTL_FORCE_FCTRL, PCS_LPAB,
    PCS_LSTAT, PCS_LSTS_AN_COMPLETE, RXCW, Rah, Rxcw, STATUS, Status, TCTL, TXCW, Tctl, Txcw, led,
    mta, rah, ral, vfta,
};
use crate::sem::Semaphore;

/// `enum e1000_fc_mode`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FcMode {
    /// Flow control disabled.
    None,
    /// We honour pause frames but do not send them (`e1000_fc_rx_pause`).
    RxPause,
    /// We send pause frames but ignore received ones (`e1000_fc_tx_pause`).
    TxPause,
    /// Both (`e1000_fc_full`).
    Full,
    /// Not chosen yet: take the NVM default (`e1000_fc_default`).
    #[default]
    Default,
}

impl FcMode {
    /// Does this mode transmit pause frames (`mode & e1000_fc_tx_pause`)?
    #[must_use]
    pub const fn tx_pause(self) -> bool {
        matches!(self, FcMode::TxPause | FcMode::Full)
    }
    /// Does this mode honour received pause frames?
    #[must_use]
    pub const fn rx_pause(self) -> bool {
        matches!(self, FcMode::RxPause | FcMode::Full)
    }
}

/// `struct e1000_fc_info`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlowControl {
    /// `FCRTH`, 8-byte granularity.
    pub high_water: u32,
    /// `FCRTL`.
    pub low_water: u32,
    /// `FCTTV`.
    pub pause_time: u16,
    /// `FCRTV_PCH`.
    pub refresh_time: u16,
    /// Set `FCRTL.XONE`.
    pub send_xon: bool,
    /// Mode in effect (after negotiation).
    pub current_mode: FcMode,
    /// Mode the caller asked for.
    pub requested_mode: FcMode,
}

impl Default for FlowControl {
    fn default() -> Self {
        Self {
            high_water: 0,
            low_water: 0,
            pause_time: FC_PAUSE_TIME as u16,
            refresh_time: 0,
            send_xon: true,
            current_mode: FcMode::Default,
            requested_mode: FcMode::Default,
        }
    }
}

/// Link speed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Speed {
    /// 10 Mb/s.
    S10,
    /// 100 Mb/s.
    S100,
    /// 1000 Mb/s.
    S1000,
}

impl Speed {
    /// In Mb/s.
    #[must_use]
    pub const fn mbps(self) -> u32 {
        match self {
            Speed::S10 => 10,
            Speed::S100 => 100,
            Speed::S1000 => 1000,
        }
    }
}

/// Duplex.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Duplex {
    /// Half.
    Half,
    /// Full.
    Full,
}

/// `enum e1000_serdes_link_state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SerdesLinkState {
    /// Down.
    #[default]
    Down,
    /// Autoneg in progress.
    AutonegProgress,
    /// Autoneg completed.
    AutonegComplete,
    /// Forced up (partner does not autonegotiate).
    ForcedUp,
}

/// `struct e1000_mac_info`, minus the function pointers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mac {
    /// MAC type.
    pub mac_type: MacType,
    /// Media.
    pub media: MediaType,
    /// Flow control state.
    pub fc: FlowControl,
    /// Current MAC address (`mac.addr`).
    pub addr: [u8; 6],
    /// Permanent MAC address (`mac.perm_addr`).
    pub perm_addr: [u8; 6],
    /// Autonegotiate (vs. forced speed/duplex).
    pub autoneg: bool,
    /// Fiber/serdes autoneg failed: link is forced.
    pub autoneg_failed: bool,
    /// Set on LSC/RXSEQ; `check_for_copper_link` clears it when link is seen.
    pub get_link_status: bool,
    /// SerDes link state (82571 state machine).
    pub serdes_link_state: SerdesLinkState,
    /// SerDes/fiber link seen.
    pub serdes_has_link: bool,
    /// `TXCW` value programmed for autoneg.
    pub txcw: Txcw,
    /// Forced speed/duplex as `ADVERTISE_*` bits when `autoneg` is off.
    pub forced_speed_duplex: u16,
    /// Number of `MTA` registers (128 on 82571-class, 32 on ICH).
    pub mta_reg_count: u16,
    /// Number of usable `RAR` entries.
    pub rar_entry_count: u16,
    /// `RCTL.MO` multicast offset selector.
    pub mc_filter_type: u32,
    /// `LEDCTL` at init.
    pub ledctl_default: u32,
    /// `LEDCTL` for "LED off" (mode1).
    pub ledctl_mode1: u32,
    /// `LEDCTL` for "LED on" (mode2).
    pub ledctl_mode2: u32,
    /// Adaptive IFS state.
    pub ifs: AdaptiveIfs,
    /// Is this PCI function 1 (`bus.func == E1000_FUNC_1`)?
    pub port_b: bool,
    /// Manageability pass-through filtering is on (`tx_pkt_filtering`).
    pub tx_pkt_filtering: bool,
}

/// `e1000e_reset_adaptive()` / `e1000e_update_adaptive()` state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AdaptiveIfs {
    /// Current `AIT` value.
    pub current: u16,
    /// Inside IFS throttling.
    pub active: bool,
}

impl AdaptiveIfs {
    /// `IFS_MIN`.
    pub const MIN: u16 = 40;
    /// `IFS_MAX`.
    pub const MAX: u16 = 80;
    /// `IFS_STEP`.
    pub const STEP: u16 = 10;
    /// `IFS_RATIO`.
    pub const RATIO: u32 = 4;
    /// `MIN_NUM_XMITS`.
    pub const MIN_NUM_XMITS: u32 = 1000;

    /// `e1000e_update_adaptive()` as a pure step: given the collision and
    /// transmit deltas since the last watchdog, the new state and the `AIT`
    /// value to write (if it changed).
    #[must_use]
    pub const fn step(self, collision_delta: u32, tx_packet_delta: u32) -> (Self, Option<u16>) {
        if collision_delta * Self::RATIO > tx_packet_delta {
            if tx_packet_delta > Self::MIN_NUM_XMITS {
                let mut s = self;
                s.active = true;
                if s.current < Self::MAX {
                    s.current = if s.current == 0 {
                        Self::MIN
                    } else {
                        s.current + Self::STEP
                    };
                    return (s, Some(s.current));
                }
                return (s, None);
            }
            (self, None)
        } else if self.active && tx_packet_delta <= Self::MIN_NUM_XMITS {
            (
                Self {
                    current: 0,
                    active: false,
                },
                Some(0),
            )
        } else {
            (self, None)
        }
    }
}

impl Mac {
    /// The MAC parameters for a type and media, as Linux's
    /// `init_mac_params_*` set them (MTA/RAR counts, adaptive IFS).
    #[must_use]
    pub fn new(mac_type: MacType, media: MediaType) -> Self {
        let (mta, rar): (usize, usize) = match mac_type {
            MacType::Ich8lan => (32, regs::ICH_RAR_ENTRIES - 1),
            MacType::Ich9lan | MacType::Ich10lan | MacType::Pchlan => (32, regs::ICH_RAR_ENTRIES),
            MacType::Pch2lan => (32, regs::PCH2_RAR_ENTRIES),
            m if m >= MacType::PchLpt => (32, regs::PCH_LPT_RAR_ENTRIES),
            _ => (128, regs::RAR_ENTRIES),
        };
        Self {
            mac_type,
            media,
            fc: FlowControl::default(),
            addr: [0; 6],
            perm_addr: [0; 6],
            autoneg: true,
            autoneg_failed: false,
            get_link_status: true,
            serdes_link_state: SerdesLinkState::Down,
            serdes_has_link: false,
            txcw: Txcw(0),
            forced_speed_duplex: 0,
            mta_reg_count: mta as u16,
            rar_entry_count: rar as u16,
            mc_filter_type: 0,
            ledctl_default: 0,
            ledctl_mode1: 0,
            ledctl_mode2: 0,
            ifs: AdaptiveIfs::default(),
            port_b: false,
            tx_pkt_filtering: false,
        }
    }

    // ------------------------------------------------------------------
    // Address filters
    // ------------------------------------------------------------------

    /// `e1000e_rar_set_generic()`: program `RAL/RAH[index]`, with the
    /// `STATUS` flushes that keep bridges from combining the two writes.
    pub fn rar_set<H: Hal>(hw: &Hw<'_, H>, addr: &[u8; 6], index: usize) {
        let (lo, hi) = rar_words(addr);
        hw.write(ral(index), lo);
        hw.flush();
        hw.write(rah(index), hi);
        hw.flush();
    }

    /// `e1000e_init_rx_addrs()`: `addr` into `RAR[0]`, zero the rest.
    pub fn init_rx_addrs<H: Hal>(&self, hw: &Hw<'_, H>, rar_count: usize) {
        Self::rar_set(hw, &self.addr, 0);
        for i in 1..rar_count {
            Self::rar_set(hw, &[0; 6], i);
        }
    }

    /// `e1000e_update_mc_addr_list_generic()`: rebuild the whole MTA from
    /// `addrs`, written highest register first with a final flush.
    pub fn update_mc_addr_list<H: Hal>(&self, hw: &Hw<'_, H>, addrs: &[[u8; 6]]) {
        let mut shadow = [0u32; regs::MAX_MTA_REG];
        let n = usize::from(self.mta_reg_count).min(regs::MAX_MTA_REG);
        for a in addrs {
            let hash = mc_hash(a, self.mc_filter_type, self.mta_reg_count);
            let reg = ((hash >> 5) as usize) & (n - 1);
            shadow[reg] |= 1 << (hash & 0x1F);
        }
        for i in (0..n).rev() {
            hw.write(mta(i), shadow[i]);
        }
        hw.flush();
    }

    /// Zero the MTA (`init_hw`: "Zeroing the MTA").
    pub fn clear_mta<H: Hal>(&self, hw: &Hw<'_, H>) {
        for i in 0..usize::from(self.mta_reg_count) {
            hw.write(mta(i), 0);
        }
    }

    /// `e1000_clear_vfta_generic()`.
    pub fn clear_vfta<H: Hal>(hw: &Hw<'_, H>) {
        for i in 0..regs::VLAN_FILTER_TBL_SIZE {
            hw.write(vfta(i), 0);
            hw.flush();
        }
    }

    /// `e1000_write_vfta_generic()`.
    pub fn write_vfta<H: Hal>(hw: &Hw<'_, H>, offset: usize, value: u32) {
        hw.write(vfta(offset), value);
        hw.flush();
    }

    // ------------------------------------------------------------------
    // Link
    // ------------------------------------------------------------------

    /// `e1000e_get_speed_and_duplex_copper()` from `STATUS`; fiber/serdes
    /// are always gigabit full (`e1000e_get_speed_and_duplex_fiber_serdes()`).
    pub fn get_speed_and_duplex<H: Hal>(&self, hw: &Hw<'_, H>) -> (Speed, Duplex) {
        match self.media {
            MediaType::Copper => speed_duplex_from_status(hw.read(STATUS)),
            _ => (Speed::S1000, Duplex::Full),
        }
    }

    /// `e1000e_config_collision_dist_generic()`.
    pub fn config_collision_dist<H: Hal>(hw: &Hw<'_, H>) {
        hw.modify(TCTL, |t| t.with(Tctl::COLD, regs::COLLISION_DISTANCE));
        hw.flush();
    }

    /// `e1000e_check_for_copper_link()`. Returns whether link is up. Only
    /// goes to the PHY when `get_link_status` is set (an LSC was seen);
    /// clears it once link is established.
    pub async fn check_for_copper_link<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        phy: &mut Phy,
        sem: &mut Semaphore,
    ) -> Result<bool, Error> {
        if !self.get_link_status {
            return Ok(true);
        }
        self.get_link_status = false;
        let link = match phy.has_link(hw, sem, 1, core::time::Duration::ZERO).await {
            Ok(true) => true,
            Ok(false) => {
                self.get_link_status = true;
                return Ok(false);
            }
            Err(e) => {
                self.get_link_status = true;
                return Err(e);
            }
        };
        // Check if there was DownShift, must be checked immediately after link-up
        phy.check_downshift(hw, sem).await?;
        // If we are forcing speed/duplex, then we simply return since we
        // have already determined whether we have link or not.
        if !self.autoneg {
            return Err(Error::Config(
                "link forced; autoneg off (-E1000_ERR_CONFIG)",
            ));
        }
        Self::config_collision_dist(hw);
        if let Err(e) = self.config_fc_after_link_up(hw, phy, sem).await {
            log!(hw.hal, Debug, "e1000e: error configuring flow control: {e}");
            return Err(e);
        }
        Ok(link)
    }

    /// `e1000e_check_for_fiber_link()`. Returns `STATUS.LU`.
    pub fn check_for_fiber_link<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<bool, Error> {
        let ctrl = hw.read(CTRL);
        let status = hw.read(STATUS);
        let rxcw = hw.read(RXCW);
        // (ctrl & E1000_CTRL_SWDPIN1) == 1 == have signal
        if ctrl.is_set(Ctrl::SWDPIN1) && !status.is_set(Status::LU) && !rxcw.is_set(Rxcw::C) {
            if !self.autoneg_failed {
                self.autoneg_failed = true;
                return Ok(false);
            }
            self.force_fiber_serdes_link(hw)?;
        } else if ctrl.is_set(Ctrl::SLU) && rxcw.is_set(Rxcw::C) {
            // Rx'ing /C/, enable AutoNeg and stop forcing link.
            hw.write(TXCW, self.txcw);
            hw.write(CTRL, ctrl.without(Ctrl::SLU));
            self.serdes_has_link = true;
        }
        Ok(hw.read(STATUS).is_set(Status::LU))
    }

    /// "NOT Rx'ing /C/, disable AutoNeg and force link": shared by the fiber
    /// and serdes checks.
    fn force_fiber_serdes_link<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<(), Error> {
        hw.write(TXCW, self.txcw.without(Txcw::ANE));
        hw.modify(CTRL, |c| c.with(Ctrl::SLU, 1).with(Ctrl::FD, 1));
        self.config_fc_after_link_up_serdes(hw)
    }

    /// `e1000e_check_for_serdes_link()` (the generic one; the 82571 state
    /// machine is [`crate::i82571::check_for_serdes_link_82571`]). Returns
    /// `serdes_has_link`.
    pub async fn check_for_serdes_link<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<bool, Error> {
        let ctrl = hw.read(CTRL);
        let status = hw.read(STATUS);
        let rxcw = hw.read(RXCW);
        if !status.is_set(Status::LU) && !rxcw.is_set(Rxcw::C) {
            if !self.autoneg_failed {
                self.autoneg_failed = true;
                return Ok(false);
            }
            self.force_fiber_serdes_link(hw)?;
        } else if ctrl.is_set(Ctrl::SLU) && rxcw.is_set(Rxcw::C) {
            hw.write(TXCW, self.txcw);
            hw.write(CTRL, ctrl.without(Ctrl::SLU));
            self.serdes_has_link = true;
        } else if !hw.read(TXCW).is_set(Txcw::ANE) {
            // Forced link: check link status based on MAC synchronization.
            // SYNCH bit and IV bit are sticky.
            hw.sleep(hw.t.rxcw_sticky).await;
            let rxcw = hw.read(RXCW);
            self.serdes_has_link = rxcw.is_set(Rxcw::SYNCH) && !rxcw.is_set(Rxcw::IV);
        }
        if hw.read(TXCW).is_set(Txcw::ANE) {
            if hw.read(STATUS).is_set(Status::LU) {
                hw.sleep(hw.t.rxcw_sticky).await;
                let rxcw = hw.read(RXCW);
                self.serdes_has_link = rxcw.is_set(Rxcw::SYNCH) && !rxcw.is_set(Rxcw::IV);
            } else {
                self.serdes_has_link = false;
            }
        }
        Ok(self.serdes_has_link)
    }

    /// `e1000e_setup_link_generic()`: resolve the requested flow control
    /// (from NVM if `Default`), set up the physical interface through
    /// `setup_physical_interface`, program the flow control address/type/
    /// timer registers and the watermarks.
    ///
    /// `setup_physical_interface` is the family's media-specific step; it
    /// receives this `Mac` and the PHY.
    pub async fn setup_link_generic<H: Hal, F>(
        &mut self,
        hw: &Hw<'_, H>,
        phy: &mut Phy,
        nvm: &Nvm,
        sem: &mut Semaphore,
        setup_physical_interface: F,
    ) -> Result<(), Error>
    where
        F: AsyncFnOnce(&mut Self, &Hw<'_, H>, &mut Phy, &mut Semaphore) -> Result<(), Error>,
    {
        // In the case of the phy reset being blocked, we already have a link.
        if self.media == MediaType::Copper && phy.check_reset_block(hw).await {
            return Ok(());
        }
        if self.fc.requested_mode == FcMode::Default {
            self.fc.requested_mode = nvm.default_fc(hw, sem).await?;
        }
        self.fc.current_mode = self.fc.requested_mode;
        log!(
            hw.hal,
            Debug,
            "e1000e: after fix-ups FlowControl is now = {:?}",
            self.fc.current_mode
        );
        setup_physical_interface(self, hw, phy, sem).await?;
        // Initialize the flow control address, type, and PAUSE timer
        // registers to their default values.
        hw.write(FCT, regs::FLOW_CONTROL_TYPE);
        hw.write(FCAH, regs::FLOW_CONTROL_ADDRESS_HIGH);
        hw.write(FCAL, regs::FLOW_CONTROL_ADDRESS_LOW);
        hw.write(FCTTV, u32::from(self.fc.pause_time));
        self.set_fc_watermarks(hw);
        Ok(())
    }

    /// `e1000e_setup_copper_link()`: autoneg (or force), then look for link
    /// for `COPPER_LINK_UP_LIMIT` polls and configure flow control if seen.
    /// Returns whether link was seen (Linux only logs "Unable to establish
    /// link"; the watchdog finishes the job).
    pub async fn setup_copper_link<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        phy: &mut Phy,
        sem: &mut Semaphore,
    ) -> Result<bool, Error> {
        if self.autoneg {
            phy.copper_link_autoneg(hw, sem, self.fc.current_mode, false)
                .await?;
            self.get_link_status = true;
        } else {
            log!(hw.hal, Debug, "e1000e: forcing speed and duplex");
            self.force_speed_duplex(hw, phy, sem).await?;
        }
        let t = hw.t;
        let link = phy
            .has_link(
                hw,
                sem,
                (t.copper_link_up.as_nanos() / t.copper_link_poll.as_nanos().max(1)) as u32,
                t.copper_link_poll,
            )
            .await?;
        if link {
            log!(hw.hal, Debug, "e1000e: valid link established");
            Self::config_collision_dist(hw);
            self.config_fc_after_link_up(hw, phy, sem).await?;
        } else {
            log!(hw.hal, Debug, "e1000e: unable to establish link");
        }
        Ok(link)
    }

    /// `phy.ops.force_speed_duplex`: the per-PHY forced speed/duplex
    /// sequence (`e1000e_phy_force_speed_duplex_{igp,m88,ife}()`,
    /// `e1000_phy_force_speed_duplex_82577()`), without the optional wait
    /// for link (`autoneg_wait_to_complete` is false in Linux).
    pub async fn force_speed_duplex<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        phy: &mut Phy,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        use crate::phy::reg as pr;
        match phy.kind {
            PhyType::M88 | PhyType::Bm | PhyType::I82578 | PhyType::Gg82563 => {
                // Clear Auto-Crossover to force MDI manually.
                phy.modify(hw, sem, pr::M88E1000_PHY_SPEC_CTRL, |v| {
                    v & !pr::M88E1000_PSCR_AUTO_X_MODE
                })
                .await?;
                let bmcr = phy.read(hw, sem, mii::BMCR).await?;
                let bmcr = self.force_speed_duplex_setup(hw, bmcr);
                phy.write(hw, sem, mii::BMCR, bmcr).await?;
                if phy.has_commit() {
                    phy.sw_reset(hw, sem).await?;
                }
                if phy.kind == PhyType::M88 {
                    // Resetting the phy means we need to re-force TX_CLK to
                    // 25MHz and re-enable CRS on Tx.
                    phy.modify(hw, sem, pr::M88E1000_EXT_PHY_SPEC_CTRL, |v| {
                        v | pr::M88E1000_EPSCR_TX_CLK_25
                    })
                    .await?;
                    phy.modify(hw, sem, pr::M88E1000_PHY_SPEC_CTRL, |v| {
                        v | pr::M88E1000_PSCR_ASSERT_CRS_ON_TX
                    })
                    .await?;
                }
                Ok(())
            }
            PhyType::Igp2 | PhyType::Igp3 => {
                let bmcr = phy.read(hw, sem, mii::BMCR).await?;
                let bmcr = self.force_speed_duplex_setup(hw, bmcr);
                phy.write(hw, sem, mii::BMCR, bmcr).await?;
                // IGP requires MDI forced whenever speed and duplex are forced.
                phy.modify(hw, sem, pr::IGP01E1000_PHY_PORT_CTRL, |v| {
                    v & !(pr::IGP01E1000_PSCR_AUTO_MDIX | pr::IGP01E1000_PSCR_FORCE_MDI_MDIX)
                })
                .await
            }
            PhyType::Ife => {
                let bmcr = phy.read(hw, sem, mii::BMCR).await?;
                let bmcr = self.force_speed_duplex_setup(hw, bmcr);
                phy.write(hw, sem, mii::BMCR, bmcr).await?;
                // Disable MDI-X support for 10/100
                phy.modify(hw, sem, pr::IFE_PHY_MDIX_CONTROL, |v| {
                    v & !(pr::IFE_PMC_AUTO_MDIX | pr::IFE_PMC_FORCE_MDIX)
                })
                .await
            }
            PhyType::I82577 | PhyType::I82579 | PhyType::I217 => {
                let bmcr = phy.read(hw, sem, mii::BMCR).await?;
                let bmcr = self.force_speed_duplex_setup(hw, bmcr);
                phy.write(hw, sem, mii::BMCR, bmcr).await
            }
            _ => Err(Error::Unsupported("forced speed/duplex for this PHY")),
        }
    }

    /// `e1000e_phy_force_speed_duplex_setup()`: turn flow control off,
    /// force speed/duplex in `CTRL`, disable ASDE, and return the `BMCR`
    /// value to write.
    pub fn force_speed_duplex_setup<H: Hal>(&mut self, hw: &Hw<'_, H>, bmcr: u16) -> u16 {
        self.fc.current_mode = FcMode::None;
        let (ctrl, bmcr) = force_speed_duplex_regs(hw.read(CTRL), bmcr, self.forced_speed_duplex);
        Self::config_collision_dist(hw);
        hw.write(CTRL, ctrl);
        bmcr
    }

    /// `e1000_commit_fc_settings_generic()`: `TXCW` from the flow control mode.
    pub fn commit_fc_settings<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<(), Error> {
        let txcw = txcw_for_fc(self.fc.current_mode)?;
        hw.write(TXCW, txcw);
        self.txcw = txcw;
        Ok(())
    }

    /// `e1000e_setup_fiber_serdes_link()`: take the link out of reset with
    /// autoneg advertised, then poll for link (if there is a signal) and
    /// fall back to forcing it.
    pub async fn setup_fiber_serdes_link<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<(), Error> {
        let ctrl = hw.read(CTRL).without(Ctrl::LRST);
        Self::config_collision_dist(hw);
        self.commit_fc_settings(hw)?;
        hw.write(CTRL, ctrl);
        hw.flush();
        hw.sleep(hw.t.link_reset_settle).await;
        // For these adapters, the SW definable pin 1 is set when the optics
        // detect a signal.
        if self.media == MediaType::InternalSerdes || hw.read(CTRL).is_set(Ctrl::SWDPIN1) {
            self.poll_fiber_serdes_link(hw).await?;
        } else {
            log!(hw.hal, Debug, "e1000e: no signal detected");
        }
        Ok(())
    }

    /// `e1000_poll_fiber_serdes_link_generic()`.
    async fn poll_fiber_serdes_link<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<(), Error> {
        let t = hw.t;
        let up = hw
            .wait(
                Wait::FiberLinkUp,
                t.fiber_link_up,
                t.fiber_link_poll,
                || hw.read(STATUS).is_set(Status::LU).then_some(()),
            )
            .await;
        if up.is_err() {
            log!(
                hw.hal,
                Debug,
                "e1000e: never got a valid link from auto-neg"
            );
            self.autoneg_failed = true;
            // Force the link up if we detect a signal.
            if self.media == MediaType::Fiber {
                self.check_for_fiber_link(hw)?;
            } else {
                self.check_for_serdes_link(hw).await?;
            }
        }
        self.autoneg_failed = false;
        Ok(())
    }

    /// `e1000e_set_fc_watermarks()`.
    pub fn set_fc_watermarks<H: Hal>(&self, hw: &Hw<'_, H>) {
        let (fcrtl, fcrth) = fc_watermark_regs(&self.fc);
        hw.write(FCRTL, fcrtl);
        hw.write(FCRTH, fcrth);
    }

    /// `e1000e_force_mac_fc()`: `CTRL.TFCE/RFCE` from the current mode.
    pub fn force_mac_fc<H: Hal>(&self, hw: &Hw<'_, H>) -> Result<(), Error> {
        if self.fc.current_mode == FcMode::Default {
            return Err(Error::Config("flow control param set incorrectly"));
        }
        let mode = self.fc.current_mode;
        hw.modify(CTRL, |c| {
            c.with(Ctrl::TFCE, u32::from(mode.tx_pause()))
                .with(Ctrl::RFCE, u32::from(mode.rx_pause()))
        });
        Ok(())
    }

    /// `e1000e_config_fc_after_link_up()`, copper part: force the MAC,
    /// then if autoneg completed resolve the mode from the two
    /// advertisement registers and half-duplex, and force the MAC again.
    pub async fn config_fc_after_link_up<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        phy: &mut Phy,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        if self.autoneg_failed {
            if self.media != MediaType::Copper {
                self.force_mac_fc(hw)?;
            }
        } else if self.media == MediaType::Copper {
            self.force_mac_fc(hw)?;
        }
        if self.media == MediaType::Copper && self.autoneg {
            // Read the MII Status Register twice because of latched bits.
            let _ = phy.read(hw, sem, mii::BMSR).await?;
            let bmsr = phy.read(hw, sem, mii::BMSR).await?;
            if bmsr & mii::BMSR_ANEGCOMPLETE == 0 {
                log!(
                    hw.hal,
                    Debug,
                    "e1000e: copper PHY and Auto Neg has not completed"
                );
                return Ok(());
            }
            let local = phy.read(hw, sem, mii::ADVERTISE).await?;
            let partner = phy.read(hw, sem, mii::LPA).await?;
            let mut mode = resolve_fc(
                local & mii::ADVERTISE_PAUSE_CAP != 0,
                local & mii::ADVERTISE_PAUSE_ASYM != 0,
                partner & mii::LPA_PAUSE_CAP != 0,
                partner & mii::LPA_PAUSE_ASYM != 0,
                self.fc.requested_mode,
            );
            // If we auto-negotiated to HALF DUPLEX, flow control should not
            // be enabled per IEEE 802.3 spec.
            let (_, duplex) = self.get_speed_and_duplex(hw);
            if duplex == Duplex::Half {
                mode = FcMode::None;
            }
            self.fc.current_mode = mode;
            log!(hw.hal, Debug, "e1000e: flow control = {:?}", mode);
            self.force_mac_fc(hw)?;
        }
        if self.media == MediaType::InternalSerdes && self.autoneg {
            self.config_fc_after_link_up_serdes(hw)?;
        }
        Ok(())
    }

    /// The SerDes half of `e1000e_config_fc_after_link_up()`: `PCS_LSTAT`,
    /// `PCS_ANADV`, `PCS_LPAB`, then `PCS_LCTL.FORCE_FCTRL` and the MAC.
    fn config_fc_after_link_up_serdes<H: Hal>(&mut self, hw: &Hw<'_, H>) -> Result<(), Error> {
        if self.autoneg_failed {
            return self.force_mac_fc(hw);
        }
        if self.media != MediaType::InternalSerdes || !self.autoneg {
            return Ok(());
        }
        if hw.read(PCS_LSTAT) & PCS_LSTS_AN_COMPLETE == 0 {
            log!(hw.hal, Debug, "e1000e: PCS Auto Neg has not completed");
            return Ok(());
        }
        let adv = hw.read(PCS_ANADV);
        let lp = hw.read(PCS_LPAB);
        let pause = Txcw(0).with(Txcw::PAUSE, 1).0;
        let asm = Txcw(0).with(Txcw::ASM_DIR, 1).0;
        self.fc.current_mode = resolve_fc(
            adv & pause != 0,
            adv & asm != 0,
            lp & pause != 0,
            lp & asm != 0,
            self.fc.requested_mode,
        );
        hw.modify(PCS_LCTL, |v| v | PCS_LCTL_FORCE_FCTRL);
        self.force_mac_fc(hw)
    }

    // ------------------------------------------------------------------
    // Reset helpers
    // ------------------------------------------------------------------

    /// `e1000e_disable_pcie_master()`: set `GIO_MASTER_DISABLE`, wait for
    /// `GIO_MASTER_ENABLE` to clear. Linux logs and continues on timeout;
    /// callers do the same.
    pub async fn disable_pcie_master<H: Hal>(hw: &Hw<'_, H>) -> Result<(), Error> {
        hw.modify(CTRL, |c| c.with(Ctrl::GIO_MASTER_DISABLE, 1));
        let t = hw.t;
        let r = hw
            .wait_bit(
                Wait::MasterDisable,
                STATUS,
                Status::GIO_MASTER_ENABLE,
                false,
                t.master_disable,
                t.master_disable_poll,
            )
            .await
            .map(drop);
        if r.is_err() {
            log!(hw.hal, Debug, "e1000e: Master requests are pending.");
        }
        r
    }

    /// `e1000e_get_auto_rd_done()`: `EECD.AUTO_RD` after a reset.
    pub async fn get_auto_rd_done<H: Hal>(hw: &Hw<'_, H>) -> Result<(), Error> {
        let t = hw.t;
        let r = hw
            .wait_bit(
                Wait::AutoReadDone,
                EECD,
                Eecd::AUTO_RD,
                true,
                t.auto_rd_done,
                t.auto_rd_poll,
            )
            .await
            .map(drop);
        if r.is_err() {
            log!(
                hw.hal,
                Debug,
                "e1000e: Auto read by HW from NVM has not completed."
            );
        }
        r
    }

    /// `e1000e_set_pcie_no_snoop()`.
    pub fn set_pcie_no_snoop<H: Hal>(hw: &Hw<'_, H>, no_snoop: u32) {
        if no_snoop != 0 {
            hw.modify(GCR, |g| (g & !regs::PCIE_NO_SNOOP_ALL) | no_snoop);
        }
    }

    /// `e1000e_clear_hw_cntrs_base()` plus the family extras: read every
    /// clear-on-read statistics register once.
    pub fn clear_hw_cntrs<H: Hal>(&self, hw: &Hw<'_, H>) {
        for off in regs::stats::BASE {
            let _ = hw.regs.read32(*off);
        }
        let extra = match self.mac_type.family() {
            crate::quirks::Family::Ich8lan => regs::stats::EXTRA_ICH8LAN,
            _ => regs::stats::EXTRA_82571,
        };
        for off in extra {
            let _ = hw.regs.read32(*off);
        }
    }

    // ------------------------------------------------------------------
    // LEDs
    // ------------------------------------------------------------------

    /// `e1000e_id_led_init_generic()`: derive `ledctl_mode1/2` from the
    /// NVM ID LED word.
    pub async fn id_led_init<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        nvm: &Nvm,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        let data = nvm.valid_led_default(hw, sem).await?;
        self.ledctl_default = hw.read(LEDCTL);
        let (m1, m2) = id_led_modes(self.ledctl_default, data);
        self.ledctl_mode1 = m1;
        self.ledctl_mode2 = m2;
        Ok(())
    }

    /// `e1000e_setup_led_generic()`.
    pub fn setup_led<H: Hal>(&mut self, hw: &Hw<'_, H>) {
        match self.media {
            MediaType::Fiber => {
                let ledctl = hw.read(LEDCTL);
                self.ledctl_default = ledctl;
                let off = (ledctl
                    & !(led::LEDCTL_LED0_IVRT
                        | led::LEDCTL_LED0_BLINK
                        | led::LEDCTL_LED0_MODE_MASK))
                    | led::LEDCTL_MODE_LED_OFF;
                hw.write(LEDCTL, off);
            }
            MediaType::Copper => hw.write(LEDCTL, self.ledctl_mode1),
            MediaType::InternalSerdes => {}
        }
    }
    /// `e1000e_cleanup_led_generic()`.
    pub fn cleanup_led<H: Hal>(&self, hw: &Hw<'_, H>) {
        hw.write(LEDCTL, self.ledctl_default);
    }
    /// `e1000e_led_on_generic()`.
    pub fn led_on<H: Hal>(&self, hw: &Hw<'_, H>) {
        match self.media {
            MediaType::Fiber => {
                hw.modify(CTRL, |c| c.without(Ctrl::SWDPIN0).with(Ctrl::SWDPIO0, 1));
            }
            MediaType::Copper => hw.write(LEDCTL, self.ledctl_mode2),
            MediaType::InternalSerdes => {}
        }
    }
    /// `e1000e_led_off_generic()`.
    pub fn led_off<H: Hal>(&self, hw: &Hw<'_, H>) {
        match self.media {
            MediaType::Fiber => {
                hw.modify(CTRL, |c| c.with(Ctrl::SWDPIN0, 1).with(Ctrl::SWDPIO0, 1));
            }
            MediaType::Copper => hw.write(LEDCTL, self.ledctl_mode1),
            MediaType::InternalSerdes => {}
        }
    }
    /// `e1000e_blink_led_generic()`.
    pub fn blink_led<H: Hal>(&self, hw: &Hw<'_, H>) {
        let v = if self.media == MediaType::Fiber {
            led::LEDCTL_LED0_BLINK | led::LEDCTL_MODE_LED_ON
        } else {
            blink_ledctl(self.ledctl_mode2, self.ledctl_default)
        };
        hw.write(LEDCTL, v);
    }

    // ------------------------------------------------------------------
    // Adaptive IFS
    // ------------------------------------------------------------------

    /// `e1000e_reset_adaptive()`.
    pub fn reset_adaptive<H: Hal>(&mut self, hw: &Hw<'_, H>) {
        self.ifs = AdaptiveIfs::default();
        hw.write(AIT, 0);
    }
    /// `e1000e_update_adaptive()`.
    pub fn update_adaptive<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        collision_delta: u32,
        tx_packet_delta: u32,
    ) {
        let (ifs, write) = self.ifs.step(collision_delta, tx_packet_delta);
        self.ifs = ifs;
        if let Some(v) = write {
            hw.write(AIT, u32::from(v));
        }
    }
}

// ----------------------------------------------------------------------
// Pure functions
// ----------------------------------------------------------------------

/// `e1000e_rar_set_generic()`'s split of a MAC address into `RAL` and `RAH`
/// (little-endian; `AV` set unless the address is zero).
#[must_use]
pub const fn rar_words(addr: &[u8; 6]) -> (u32, Rah) {
    let lo =
        addr[0] as u32 | (addr[1] as u32) << 8 | (addr[2] as u32) << 16 | (addr[3] as u32) << 24;
    let hi = addr[4] as u32 | (addr[5] as u32) << 8;
    let av = if lo != 0 || hi != 0 { 1u32 << 31 } else { 0 };
    (lo, Rah(hi | av))
}

/// `e1000_hash_mc_addr()`: the MTA bit index for a multicast address.
#[must_use]
pub const fn mc_hash(addr: &[u8; 6], mc_filter_type: u32, mta_reg_count: u16) -> u32 {
    let hash_mask = (mta_reg_count as u32) * 32 - 1;
    // bit_shift: the number of left-shifts where 0xFF still fits in the mask
    let mut bit_shift = 0u32;
    while hash_mask >> bit_shift != 0xFF {
        bit_shift += 1;
    }
    bit_shift += match mc_filter_type {
        1 => 1,
        2 => 2,
        3 => 4,
        _ => 0,
    };
    hash_mask & (((addr[4] as u32) >> (8 - bit_shift)) | ((addr[5] as u32) << bit_shift))
}

/// `e1000e_get_speed_and_duplex_copper()` decode.
#[must_use]
pub fn speed_duplex_from_status(status: Status) -> (Speed, Duplex) {
    let speed = match status.get(Status::SPEED) {
        regs::STATUS_SPEED_10 => Speed::S10,
        regs::STATUS_SPEED_100 => Speed::S100,
        _ => Speed::S1000,
    };
    let duplex = if status.is_set(Status::FD) {
        Duplex::Full
    } else {
        Duplex::Half
    };
    (speed, duplex)
}

/// The IEEE 802.3 pause resolution table in `e1000e_config_fc_after_link_up()`.
/// The four flags are the two PAUSE/ASM_DIR bits of each end, exactly as
/// the table in the Linux comment lays them out.
#[must_use]
#[allow(clippy::fn_params_excessive_bools)]
pub const fn resolve_fc(
    local_pause: bool,
    local_asm: bool,
    lp_pause: bool,
    lp_asm: bool,
    requested: FcMode,
) -> FcMode {
    if local_pause && lp_pause {
        // Symmetric at both ends; honour an Rx-only request by not sending.
        if matches!(requested, FcMode::Full) {
            FcMode::Full
        } else {
            FcMode::RxPause
        }
    } else if !local_pause && local_asm && lp_pause && lp_asm {
        FcMode::TxPause
    } else if local_pause && local_asm && !lp_pause && lp_asm {
        FcMode::RxPause
    } else {
        FcMode::None
    }
}

/// `e1000e_set_fc_watermarks()`: `(FCRTL, FCRTH)`; zero unless we transmit
/// pause frames.
#[must_use]
pub const fn fc_watermark_regs(fc: &FlowControl) -> (u32, u32) {
    if fc.current_mode.tx_pause() {
        let mut fcrtl = fc.low_water;
        if fc.send_xon {
            fcrtl |= FCRTL_XONE;
        }
        (fcrtl, fc.high_water)
    } else {
        (0, 0)
    }
}

/// `e1000_commit_fc_settings_generic()`: `TXCW` for a mode.
pub fn txcw_for_fc(mode: FcMode) -> Result<Txcw, Error> {
    let base = Txcw(0).with(Txcw::ANE, 1).with(Txcw::FD, 1);
    Ok(match mode {
        FcMode::None => base,
        FcMode::RxPause | FcMode::Full => base.with(Txcw::PAUSE, 1).with(Txcw::ASM_DIR, 1),
        FcMode::TxPause => base.with(Txcw::ASM_DIR, 1),
        FcMode::Default => return Err(Error::Config("flow control param set incorrectly")),
    })
}

/// `e1000e_phy_force_speed_duplex_setup()` register arithmetic: the new
/// `CTRL` and `BMCR` for a forced `ADVERTISE_*` selection.
#[must_use]
pub fn force_speed_duplex_regs(ctrl: Ctrl, bmcr: u16, forced: u16) -> (Ctrl, u16) {
    let mut ctrl = ctrl
        .with(Ctrl::FRCSPD, 1)
        .with(Ctrl::FRCDPX, 1)
        .with(Ctrl::SPD_SEL, 0)
        .without(Ctrl::ASDE);
    let mut bmcr = bmcr & !mii::BMCR_ANENABLE;
    if forced & adv::ALL_HALF_DUPLEX != 0 {
        ctrl = ctrl.without(Ctrl::FD);
        bmcr &= !mii::BMCR_FULLDPLX;
    } else {
        ctrl = ctrl.with(Ctrl::FD, 1);
        bmcr |= mii::BMCR_FULLDPLX;
    }
    if forced & adv::ALL_100_SPEED != 0 {
        ctrl = ctrl.with(Ctrl::SPD_SEL, regs::CTRL_SPD_100);
        bmcr = (bmcr | mii::BMCR_SPEED100) & !mii::BMCR_SPEED1000;
    } else {
        bmcr &= !(mii::BMCR_SPEED1000 | mii::BMCR_SPEED100);
    }
    (ctrl, bmcr)
}

/// `e1000e_id_led_init_generic()` arithmetic: `(ledctl_mode1, ledctl_mode2)`
/// from the default `LEDCTL` and the NVM ID LED word.
#[must_use]
pub const fn id_led_modes(ledctl_default: u32, data: u16) -> (u32, u32) {
    let mut mode1 = ledctl_default;
    let mut mode2 = ledctl_default;
    let mut i = 0;
    while i < 4 {
        let temp = (data >> (i << 2)) & 0x0F;
        let shift = i << 3;
        match temp {
            led::ID_LED_ON1_DEF2 | led::ID_LED_ON1_ON2 | led::ID_LED_ON1_OFF2 => {
                mode1 = (mode1 & !(0xFF << shift)) | (led::LEDCTL_MODE_LED_ON << shift);
            }
            led::ID_LED_OFF1_DEF2 | led::ID_LED_OFF1_ON2 | led::ID_LED_OFF1_OFF2 => {
                mode1 = (mode1 & !(0xFF << shift)) | (led::LEDCTL_MODE_LED_OFF << shift);
            }
            _ => {}
        }
        match temp {
            led::ID_LED_DEF1_ON2 | led::ID_LED_ON1_ON2 | led::ID_LED_OFF1_ON2 => {
                mode2 = (mode2 & !(0xFF << shift)) | (led::LEDCTL_MODE_LED_ON << shift);
            }
            led::ID_LED_DEF1_OFF2 | led::ID_LED_ON1_OFF2 | led::ID_LED_OFF1_OFF2 => {
                mode2 = (mode2 & !(0xFF << shift)) | (led::LEDCTL_MODE_LED_OFF << shift);
            }
            _ => {}
        }
        i += 1;
    }
    (mode1, mode2)
}

/// `e1000e_blink_led_generic()` arithmetic for copper: set BLINK on every
/// LED that is "on" in `mode2` (or "off" if inverted in the default).
#[must_use]
pub const fn blink_ledctl(ledctl_mode2: u32, ledctl_default: u32) -> u32 {
    let mut blink = ledctl_mode2;
    let mut i = 0;
    while i < 32 {
        let mode = (ledctl_mode2 >> i) & led::LEDCTL_LED0_MODE_MASK;
        let def = ledctl_default >> i;
        let inverted = def & led::LEDCTL_LED0_IVRT != 0;
        if (!inverted && mode == led::LEDCTL_MODE_LED_ON)
            || (inverted && mode == led::LEDCTL_MODE_LED_OFF)
        {
            blink &= !(led::LEDCTL_LED0_MODE_MASK << i);
            blink |= (led::LEDCTL_LED0_BLINK | led::LEDCTL_MODE_LED_ON) << i;
        }
        i += 8;
    }
    blink
}

/// Flow-control thresholds and the `PBA` value `e1000e_reset()` arrives at.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FcThresholds {
    /// Rx packet buffer allocation to program, in KiB (`None`: leave `PBA`).
    pub pba_rx_kb: Option<u32>,
    /// `fc.high_water`.
    pub high_water: u32,
    /// `fc.low_water`.
    pub low_water: u32,
    /// `fc.pause_time`.
    pub pause_time: u16,
    /// `fc.refresh_time`.
    pub refresh_time: u16,
}

/// The flow-control part of `e1000e_reset()`: given the Rx allocation in
/// KiB (after the jumbo rebalancing of [`pba_for_frame`]), the maximum frame
/// size and whether jumbo frames are on, compute the watermarks per MAC
/// type.
#[must_use]
pub fn fc_thresholds(
    mac: MacType,
    pba_rx_kb: u32,
    max_frame_size: u32,
    jumbo: bool,
    disable_pause_time: bool,
) -> FcThresholds {
    let mut pause_time = if disable_pause_time {
        0xFFFF
    } else {
        FC_PAUSE_TIME as u16
    };
    let mut refresh_time = 0u16;
    let mut pba_out = None;
    let (high, low) = match mac {
        MacType::Ich9lan | MacType::Ich10lan if jumbo => {
            pba_out = Some(14);
            (0x2800, 0x2800 - 8)
        }
        MacType::Pchlan => {
            // Workaround PCH LOM adapter hangs with certain network loads.
            refresh_time = 0x1000;
            if jumbo {
                (0x3500, 0x1500)
            } else {
                (0x5000, 0x3000)
            }
        }
        m if m >= MacType::Pch2lan => {
            refresh_time = 0xFFFF;
            pause_time = 0xFFFF;
            if jumbo {
                pba_out = Some(14);
                let p = 14u32 << 10;
                ((p * 9 / 10) & FCRT_MASK, (p * 8 / 10) & FCRT_MASK)
            } else {
                (0x05C20, 0x05048)
            }
        }
        _ => {
            // The high water mark must be low enough to fit one full frame
            // above it in the Rx FIFO: the lower of 90% of the FIFO and the
            // FIFO minus one frame.
            let fifo = pba_rx_kb << 10;
            let hwm = (fifo * 9 / 10).min(fifo.saturating_sub(max_frame_size));
            let high = hwm & FCRT_MASK;
            (high, high.saturating_sub(8))
        }
    };
    FcThresholds {
        pba_rx_kb: pba_out,
        high_water: high,
        low_water: low,
        pause_time,
        refresh_time,
    }
}

/// The jumbo-frame `PBA` rebalancing in `e1000e_reset()`: with
/// `max_frame_size` above a standard frame, make sure the Tx FIFO holds two
/// frames (rounded to KiB) by taking space from Rx, but never below one Rx
/// frame. `pba` is the register value `(tx_kb << 16) | rx_kb`. Returns the
/// new Rx allocation in KiB, or `None` if nothing changes.
#[must_use]
pub const fn pba_for_frame(pba: u32, max_frame_size: u32) -> Option<u32> {
    const TX_DESC_SIZE: u32 = 16;
    const ETH_FCS_LEN: u32 = 4;
    if max_frame_size <= crate::quirks::VLAN_ETH_FRAME_LEN_FCS {
        return None;
    }
    let tx_space = pba >> 16;
    let mut rx = pba & 0xffff;
    // the Tx fifo also stores 16 bytes of information about the Tx but
    // don't include ethernet FCS because hardware appends it
    let min_tx_space = (((max_frame_size + TX_DESC_SIZE - ETH_FCS_LEN) * 2 + 1023) & !1023) >> 10;
    // software strips receive CRC, so leave room for it
    let min_rx_space = ((max_frame_size + 1023) & !1023) >> 10;
    if tx_space < min_tx_space && (min_tx_space - tx_space) < rx {
        rx -= min_tx_space - tx_space;
        if rx < min_rx_space {
            rx = min_rx_space;
        }
    }
    Some(rx)
}

/// `adapter->tx_fifo_limit` from `e1000e_reset()`: the largest data chunk
/// one Tx descriptor may carry, `min((PBA.TXA << 10) - 96, 24 KiB)`.
#[must_use]
pub const fn tx_fifo_limit(pba: u32) -> u32 {
    // Linux computes this in u32: a TXA of 0 (QEMU does not recompute TXA
    // when PBA is written) wraps and the min() yields the 24 KiB ceiling.
    let tx = ((pba >> 16) << 10).wrapping_sub(96);
    if tx < 24 << 10 { tx } else { 24 << 10 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rar_and_hash() {
        let (lo, hi) = rar_words(&[0x52, 0x54, 0x00, 0x12, 0x34, 0x56]);
        assert_eq!(lo, 0x1200_5452);
        assert_eq!(hi.0, 0x8000_5634);
        assert_eq!(rar_words(&[0; 6]).1.0, 0);
        // Linux's worked example: 01 AA 00 12 34 56 with 128 MTA registers.
        // (The comment in e1000_hash_mc_addr() gives 0x163 for case 2; the
        // code computes ((0x34 >> 2) | (0x56 << 6)) & 0xFFF = 0x58D. We
        // follow the code.)
        let a = [0x01, 0xAA, 0x00, 0x12, 0x34, 0x56];
        assert_eq!(mc_hash(&a, 0, 128), 0x563);
        assert_eq!(mc_hash(&a, 1, 128), 0xAC6);
        assert_eq!(mc_hash(&a, 2, 128), 0x58D);
        assert_eq!(mc_hash(&a, 3, 128), 0x634);
        // 32 registers: 1024-bit vector, mask 0x3FF, bit_shift 2 for type 0.
        assert_eq!(mc_hash(&a, 0, 32), 0x158);
        assert_eq!(mc_hash(&a, 0, 32), 0x158);
    }

    #[test]
    fn fc_resolution_table() {
        // local PAUSE | lp PAUSE -> full (or rx-only if requested rx)
        assert_eq!(
            resolve_fc(true, false, true, true, FcMode::Full),
            FcMode::Full
        );
        assert_eq!(
            resolve_fc(true, true, true, false, FcMode::RxPause),
            FcMode::RxPause
        );
        assert_eq!(
            resolve_fc(false, true, true, true, FcMode::Full),
            FcMode::TxPause
        );
        assert_eq!(
            resolve_fc(true, true, false, true, FcMode::Full),
            FcMode::RxPause
        );
        assert_eq!(
            resolve_fc(false, false, true, true, FcMode::Full),
            FcMode::None
        );
        assert_eq!(
            resolve_fc(true, false, false, true, FcMode::Full),
            FcMode::None
        );
        assert_eq!(
            resolve_fc(true, true, false, false, FcMode::Full),
            FcMode::None
        );
    }

    #[test]
    fn thresholds_match_e1000e_reset() {
        // 82574, pba 32 KiB, 1522-byte frames: hwm = min(29491, 32768-1522=31246)
        let t = fc_thresholds(MacType::I82574, 32, 1522, false, false);
        assert_eq!(t.high_water, 0x7330);
        assert_eq!(t.low_water, t.high_water - 8);
        assert_eq!(t.pause_time, 0x0680);
        assert_eq!(t.pba_rx_kb, None);
        let t = fc_thresholds(MacType::PchLpt, 26, 1522, false, false);
        assert_eq!(
            (t.high_water, t.low_water, t.pause_time, t.refresh_time),
            (0x5C20, 0x5048, 0xFFFF, 0xFFFF)
        );
        let t = fc_thresholds(MacType::PchLpt, 26, 9022, true, false);
        assert_eq!(t.pba_rx_kb, Some(14));
        assert_eq!(t.high_water, (14 * 1024 * 9 / 10) & 0xFFF8);
        let t = fc_thresholds(MacType::Pchlan, 26, 1522, false, true);
        assert_eq!(
            (t.high_water, t.low_water, t.pause_time, t.refresh_time),
            (0x5000, 0x3000, 0xFFFF, 0x1000)
        );
        let t = fc_thresholds(MacType::Ich9lan, 18, 9022, true, false);
        assert_eq!((t.pba_rx_kb, t.high_water), (Some(14), 0x2800));
        // 82571 pba 38, jumbo 9234: tx 10 KiB (48-38) < min_tx (2*(9234+12)=18492 -> 19 KiB)
        assert_eq!(pba_for_frame(0xA_0026, 9234), Some(38 - 9));
        assert_eq!(pba_for_frame(0xA_0026, 1522), None);
        assert_eq!(tx_fifo_limit((8 << 16) | 32), 8 * 1024 - 96);
        assert_eq!(tx_fifo_limit((40 << 16) | 8), 24 << 10);
    }

    #[test]
    fn force_regs_and_leds() {
        let (c, b) =
            force_speed_duplex_regs(Ctrl(0).with(Ctrl::ASDE, 1), 0x1000, adv::ADVERTISE_100_FULL);
        assert!(c.is_set(Ctrl::FRCSPD) && c.is_set(Ctrl::FRCDPX) && !c.is_set(Ctrl::ASDE));
        assert_eq!(c.get(Ctrl::SPD_SEL), regs::CTRL_SPD_100);
        assert!(c.is_set(Ctrl::FD));
        assert_eq!(b, mii::BMCR_SPEED100 | mii::BMCR_FULLDPLX);
        let (c, b) = force_speed_duplex_regs(Ctrl(0), 0x2140, adv::ADVERTISE_10_HALF);
        assert!(!c.is_set(Ctrl::FD) && c.get(Ctrl::SPD_SEL) == 0);
        assert_eq!(b, 0);
        // ID_LED_DEFAULT 0x8911: LED0 DEF1_DEF2, LED1 DEF1_DEF2, LED2 OFF1_OFF2, LED3 OFF1_ON2
        let (m1, m2) = id_led_modes(0x0706_8302, led::ID_LED_DEFAULT);
        assert_eq!(m1, 0x0F0F_8302);
        assert_eq!(m2, 0x0E0F_8302);
        // LED3 (bits 31:24) is "on" and not inverted: it blinks; LED2 is "off": untouched.
        assert_eq!(blink_ledctl(0x0E0F_8302, 0x0706_8302), 0x8E0F_8302);
        let (s, d) = speed_duplex_from_status(Status(0x83));
        assert_eq!((s, d), (Speed::S1000, Duplex::Full));
        assert_eq!(
            speed_duplex_from_status(Status(0x40)),
            (Speed::S100, Duplex::Half)
        );
        assert_eq!(txcw_for_fc(FcMode::Full).unwrap().0, 0x8000_01A0);
        assert_eq!(
            fc_watermark_regs(&FlowControl {
                current_mode: FcMode::RxPause,
                ..Default::default()
            }),
            (0, 0)
        );
    }

    #[test]
    fn adaptive_ifs_steps() {
        let s = AdaptiveIfs::default();
        let (s, w) = s.step(300, 1001); // 300*4 > 1001 and tx > 1000
        assert_eq!((s.current, s.active, w), (40, true, Some(40)));
        let (s, w) = s.step(300, 1001);
        assert_eq!((s.current, w), (50, Some(50)));
        let (s, w) = s.step(0, 500);
        assert_eq!((s, w), (AdaptiveIfs::default(), Some(0)));
        assert_eq!(
            AdaptiveIfs::default().step(0, 0),
            (AdaptiveIfs::default(), None)
        );
    }
}
