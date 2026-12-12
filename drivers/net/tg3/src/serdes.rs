//! SerDes link setup: the TBI fiber port of the 5700–5704
//! (`tg3_setup_fiber_phy()`, with the 5704S's hardware autonegotiation,
//! `tg3_setup_fiber_hw_autoneg()`, or the software clause-37 state
//! machine elsewhere, `tg3_setup_fiber_by_hand()`/`fiber_autoneg()`, and
//! the BCM8002's bring-up, `tg3_init_bcm8002()`), the MII SerDes PHY of
//! the 5714S/5715S/5780S and the 5717-class fiber ports
//! (`tg3_setup_fiber_mii_phy()`), and their timer halves (the TBI status
//! poll of `tg3_timer()` and `tg3_serdes_parallel_detect()`).
//!
//! These run in the control context over a borrowed [`Fiber`]: the
//! register handles, the PHY, the link configuration, the MAC mode shadow
//! and the SerDes run-time state ([`Serdes`], `tp->serdes_counter` and
//! `TG3_PHYFLG_PARALLEL_DETECT`). What they decide comes back as an
//! [`Outcome`]; [`crate::ctrl`] applies flow control and records the link.

use core::time::Duration;
use eth::mii::{
    ADVERTISE_1000XFULL, ADVERTISE_1000XHALF, ADVERTISE_1000XPAUSE, ADVERTISE_1000XPSE_ASYM,
    ADVERTISE_SLCT, BMCR_ANENABLE, BMCR_ANRESTART, BMCR_FULLDPLX, BMCR_RESET, BMCR_SPEED1000,
    BMSR_LSTATUS, LPA_1000XPAUSE, LPA_1000XPAUSE_ASYM, MII_ADVERTISE, MII_BMCR, MII_BMSR, MII_LPA,
};

use eth::{Duplex, Speed};
use hw::{Diag, Mmio, Sleep, wait};

use crate::ape::Ape;
use crate::chip::{Asic, Chip, Class};
use crate::ctx::Hw;
use crate::error::{Result, Wait};
use crate::phy::{self, LinkConfig, Phy};
use crate::regs::{
    MAC_EVENT, MAC_LED_CTRL, MAC_MODE, MAC_RX_AUTO_NEG, MAC_SERDES_CFG, MAC_STATUS,
    MAC_TX_AUTO_NEG, MAC_TX_STATUS, SG_DIG_CTRL, SG_DIG_STATUS, TG3PCI_DUAL_MAC_CTRL, led_ctrl,
    mac_event, mac_mode, mac_status, sg_dig,
};
use crate::wire::serdes::{self as ws, Aneg, Out, Ret};

/// `SERDES_AN_TIMEOUT_5704S`: setup calls the 5704S hardware
/// autonegotiation gets before parallel detection.
pub const AN_TIMEOUT_5704S: u8 = 2;
/// `SERDES_PARALLEL_DET_TIMEOUT`.
pub const PARALLEL_DET_TIMEOUT: u8 = 1;
/// `SERDES_AN_TIMEOUT_5714S`: timer ticks before parallel detection.
pub const AN_TIMEOUT_5714S: u8 = 1;

/// `SERDES_TG3_1000X_STATUS` (5719/5720 SGMII).
pub const SERDES_TG3_1000X_STATUS: u8 = 0x14;
/// `SERDES_TG3_SGMII_MODE`.
pub const SERDES_TG3_SGMII_MODE: u16 = 0x0001;
/// `SERDES_TG3_LINK_UP`.
pub const SERDES_TG3_LINK_UP: u16 = 0x0002;
/// `SERDES_TG3_FULL_DUPLEX`.
pub const SERDES_TG3_FULL_DUPLEX: u16 = 0x0004;
/// `SERDES_TG3_SPEED_100`.
pub const SERDES_TG3_SPEED_100: u16 = 0x0008;
/// `SERDES_TG3_SPEED_1000`.
pub const SERDES_TG3_SPEED_1000: u16 = 0x0010;
/// `MII_TG3_DSP_EXP1_INT_STAT`.
pub const MII_TG3_DSP_EXP1_INT_STAT: u16 = 0x0f01;

/// The SerDes run-time state (`tp->serdes_counter`,
/// `TG3_PHYFLG_PARALLEL_DETECT`, `TG3_FLAG_HW_AUTONEG`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Serdes {
    /// `tp->serdes_counter`.
    pub counter: u8,
    /// `TG3_PHYFLG_PARALLEL_DETECT`: the link came up by parallel
    /// detection (the partner sends no configuration words).
    pub parallel_detect: bool,
    /// `TG3_FLAG_HW_AUTONEG` (5704 with a TBI SerDes, set by `tg3_reset_hw()`).
    pub hw_autoneg: bool,
}

/// What a SerDes setup decided.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Outcome {
    /// `current_link_up`.
    pub up: bool,
    /// The speed, when up.
    pub speed: Option<Speed>,
    /// The duplex, when up.
    pub duplex: Option<Duplex>,
    /// `tg3_setup_flow_control(tp, lcl, rmt)` was called with these
    /// 1000BASE-X advertisements (`None`: not called).
    pub flow: Option<(u16, u16)>,
}

/// The borrowed context of a SerDes setup.
pub struct Fiber<'a, 'h, H: ?Sized, M> {
    /// Registers and bounds.
    pub hw: &'a Hw<'h, H, M>,
    /// The APE, for the PHY lock.
    pub ape: Option<&'a Ape>,
    /// The PHY.
    pub phy: &'a Phy,
    /// The chip.
    pub chip: &'a Chip,
    /// The link wanted.
    pub cfg: &'a LinkConfig,
    /// `tp->mac_mode`.
    pub mac_mode: &'a mut u32,
    /// `tp->led_ctrl`.
    pub led_ctrl: u32,
    /// The SerDes state.
    pub serdes: &'a mut Serdes,
    /// `tp->link_up` before this setup.
    pub link_up: bool,
    /// `tp->link_config.active_duplex` before this setup.
    pub active_duplex: Option<Duplex>,
    /// `TG3_FLAG_INIT_COMPLETE`: the interface has been opened.
    pub init_complete: bool,
}

impl<H: Sleep + Diag + ?Sized, M: Mmio> Fiber<'_, '_, H, M> {
    async fn mac_mode_write(&mut self, v: u32) {
        *self.mac_mode = v;
        self.hw.wf(MAC_MODE, v);
        self.hw.delay(self.hw.t.mac_mode_settle).await;
    }

    /// `tg3_setup_fiber_phy()`. `None` when the link is up and the PCS
    /// still in sync with nothing new (Linux returns at once).
    pub async fn setup_tbi(&mut self) -> Result<Option<Outcome>> {
        let hw = self.hw;
        let t = hw.t;
        if !self.serdes.hw_autoneg && self.link_up && self.init_complete {
            let st = hw.r(MAC_STATUS)
                & (mac_status::PCS_SYNCED
                    | mac_status::SIGNAL_DET
                    | mac_status::CFG_CHANGED
                    | mac_status::RCVD_CFG);
            if st == mac_status::PCS_SYNCED | mac_status::SIGNAL_DET {
                hw.wf(
                    MAC_STATUS,
                    mac_status::SYNC_CHANGED | mac_status::CFG_CHANGED,
                );
                return Ok(None);
            }
        }
        hw.wf(MAC_TX_AUTO_NEG, 0);
        let m = (*self.mac_mode & !(mac_mode::PORT_MODE_MASK | mac_mode::HALF_DUPLEX))
            | mac_mode::PORT_MODE_TBI;
        self.mac_mode_write(m).await;
        if self.phy.id == phy::id::BCM8002 {
            self.init_bcm8002().await?;
        }
        // "Enable link change event even when serdes polling."
        hw.wf(MAC_EVENT, mac_event::LNKSTATE_CHANGED);
        hw.delay(t.mac_mode_settle).await;
        let st = hw.r(MAC_STATUS);
        let (mut up, flow) = if self.serdes.hw_autoneg {
            self.hw_autoneg(st).await
        } else {
            self.by_hand(st).await?
        };
        // linux: clear the latched sync/config changes, up to 100 times 5 µs apart.
        let mut w = wait::Paced::start(hw.hal, Wait::SerdesStatus, t.serdes_status);
        loop {
            hw.wf(
                MAC_STATUS,
                mac_status::SYNC_CHANGED | mac_status::CFG_CHANGED,
            );
            hw.delay(t.serdes_status.poll).await;
            let s = hw.r(MAC_STATUS);
            if s & (mac_status::SYNC_CHANGED
                | mac_status::CFG_CHANGED
                | mac_status::LNKSTATE_CHANGED)
                == 0
            {
                w.ready(());
                break;
            }
            if w.not_yet_in(Duration::ZERO, s).await.is_err() {
                break;
            }
        }
        let st = hw.r(MAC_STATUS);
        if st & mac_status::PCS_SYNCED == 0 {
            up = false;
            if self.cfg.autoneg && self.serdes.counter == 0 {
                hw.wf(MAC_MODE, *self.mac_mode | mac_mode::SEND_CONFIGS);
                hw.delay(t.send_configs_pulse).await;
                hw.wf(MAC_MODE, *self.mac_mode);
            }
        }
        let led = if up {
            led_ctrl::LNKLED_OVERRIDE | led_ctrl::MBPS_1000_ON
        } else {
            led_ctrl::LNKLED_OVERRIDE | led_ctrl::TRAFFIC_OVERRIDE
        };
        hw.w(MAC_LED_CTRL, self.led_ctrl | led);
        Ok(Some(Outcome {
            up,
            speed: up.then_some(Speed::M1000),
            duplex: up.then_some(Duplex::Full),
            flow,
        }))
    }

    /// `tg3_init_bcm8002()`: the BCM8002 SerDes's PLL, reset and
    /// power-on sequence ("Reset when initting first time or we have a
    /// link").
    async fn init_bcm8002(&self) -> Result<()> {
        let hw = self.hw;
        let t = hw.t;
        let a = self.ape;
        let p = self.phy;
        if self.init_complete && hw.r(MAC_STATUS) & mac_status::PCS_SYNCED == 0 {
            return Ok(());
        }
        // "Set PLL lock range."
        p.write(hw, a, 0x16, 0x8007).await?;
        // "SW reset"
        p.write(hw, a, MII_BMCR, BMCR_RESET).await?;
        hw.delay(t.bcm8002_reset).await;
        // "Config mode; select PMA/Ch 1 regs."
        p.write(hw, a, 0x10, 0x8411).await?;
        // "Enable auto-lock and comdet, select txclk for tx."
        p.write(hw, a, 0x11, 0x0a10).await?;
        p.write(hw, a, 0x18, 0x00a0).await?;
        p.write(hw, a, 0x16, 0x41ff).await?;
        // "Assert and deassert POR."
        p.write(hw, a, 0x13, 0x0400).await?;
        hw.delay(t.mac_mode_settle).await;
        p.write(hw, a, 0x13, 0x0000).await?;
        p.write(hw, a, 0x11, 0x0a50).await?;
        hw.delay(t.mac_mode_settle).await;
        p.write(hw, a, 0x11, 0x0a10).await?;
        // "Wait for signal to stabilize"
        hw.delay(t.bcm8002_signal).await;
        // "Deselect the channel register so we can read the PHYID later."
        p.write(hw, a, 0x10, 0x8011).await
    }

    /// `tg3_setup_fiber_hw_autoneg()` (5704S).
    async fn hw_autoneg(&mut self, mac_status_in: u32) -> (bool, Option<(u16, u16)>) {
        let hw = self.hw;
        let t = hw.t;
        let workaround = self.chip.hw_autoneg_workaround;
        let mut serdes_cfg = 0;
        let mut port_a = true;
        if workaround {
            if hw.r(TG3PCI_DUAL_MAC_CTRL) & sg_dig::DUAL_MAC_CTRL_ID != 0 {
                port_a = false;
            }
            // "preserve bits 0-11,13,14 for signal pre-emphasis";
            // "preserve bits 20-23 for voltage regulator"
            serdes_cfg = hw.r(MAC_SERDES_CFG) & 0x00f0_6fff;
        }
        let parallel_cfg = serdes_cfg | if port_a { 0x0c01_0000 } else { 0x0401_0000 };
        let sg_dig_ctrl = hw.r(SG_DIG_CTRL);
        if !self.cfg.autoneg {
            if sg_dig_ctrl & sg_dig::USING_HW_AUTONEG != 0 {
                if workaround {
                    hw.wf(MAC_SERDES_CFG, parallel_cfg);
                }
                hw.wf(SG_DIG_CTRL, sg_dig::COMMON_SETUP);
            }
            if mac_status_in & mac_status::PCS_SYNCED != 0 {
                return (true, Some((0, 0)));
            }
            return (false, None);
        }
        // "Want auto-negotiation."
        let mut expected = sg_dig::USING_HW_AUTONEG | sg_dig::COMMON_SETUP;
        let fc = ws::advert_flowctrl_1000x(self.cfg.flowctrl);
        if fc & ADVERTISE_1000XPAUSE != 0 {
            expected |= sg_dig::PAUSE_CAP;
        }
        if fc & ADVERTISE_1000XPSE_ASYM != 0 {
            expected |= sg_dig::ASYM_PAUSE;
        }
        let restart = async |s: &mut Self| {
            if workaround {
                hw.wf(MAC_SERDES_CFG, serdes_cfg | 0x0c01_1000);
            }
            hw.wf(SG_DIG_CTRL, expected | sg_dig::SOFT_RESET);
            hw.delay(t.sg_dig_reset).await;
            hw.wf(SG_DIG_CTRL, expected);
            s.serdes.counter = AN_TIMEOUT_5704S;
            s.serdes.parallel_detect = false;
        };
        if sg_dig_ctrl != expected {
            if self.serdes.parallel_detect
                && self.serdes.counter != 0
                && mac_status_in & (mac_status::PCS_SYNCED | mac_status::RCVD_CFG)
                    == mac_status::PCS_SYNCED
            {
                self.serdes.counter -= 1;
                return (true, None);
            }
            restart(self).await;
            return (false, None);
        }
        if mac_status_in & (mac_status::PCS_SYNCED | mac_status::SIGNAL_DET) == 0 {
            self.serdes.counter = AN_TIMEOUT_5704S;
            self.serdes.parallel_detect = false;
            return (false, None);
        }
        let sg = hw.r(SG_DIG_STATUS);
        let st = hw.r(MAC_STATUS);
        if sg & sg_dig::AUTONEG_COMPLETE != 0 && st & mac_status::PCS_SYNCED != 0 {
            let mut lcl = 0;
            let mut rmt = 0;
            if sg_dig_ctrl & sg_dig::PAUSE_CAP != 0 {
                lcl |= ADVERTISE_1000XPAUSE;
            }
            if sg_dig_ctrl & sg_dig::ASYM_PAUSE != 0 {
                lcl |= ADVERTISE_1000XPSE_ASYM;
            }
            if sg & sg_dig::PARTNER_PAUSE_CAPABLE != 0 {
                rmt |= LPA_1000XPAUSE;
            }
            if sg & sg_dig::PARTNER_ASYM_PAUSE != 0 {
                rmt |= LPA_1000XPAUSE_ASYM;
            }
            self.serdes.counter = 0;
            self.serdes.parallel_detect = false;
            return (true, Some((lcl, rmt)));
        }
        if sg & sg_dig::AUTONEG_COMPLETE != 0 {
            return (false, None);
        }
        if self.serdes.counter != 0 {
            self.serdes.counter -= 1;
            return (false, None);
        }
        if workaround {
            hw.wf(MAC_SERDES_CFG, parallel_cfg);
        }
        hw.wf(SG_DIG_CTRL, sg_dig::COMMON_SETUP);
        hw.delay(t.mac_mode_settle).await;
        // "Link parallel detection - link is up only if we have PCS_SYNC
        // and not receiving config code words"
        let st = hw.r(MAC_STATUS);
        if st & mac_status::PCS_SYNCED != 0 && st & mac_status::RCVD_CFG == 0 {
            self.serdes.parallel_detect = true;
            self.serdes.counter = PARALLEL_DET_TIMEOUT;
            (true, Some((0, 0)))
        } else {
            restart(self).await;
            (false, None)
        }
    }

    /// `tg3_setup_fiber_by_hand()`: the software state machine
    /// (`fiber_autoneg()`), or a forced 1000 Mb/s full-duplex link.
    async fn by_hand(&mut self, mac_status_in: u32) -> Result<(bool, Option<(u16, u16)>)> {
        let hw = self.hw;
        let t = hw.t;
        if mac_status_in & mac_status::PCS_SYNCED == 0 {
            return Ok((false, None));
        }
        if !self.cfg.autoneg {
            // "Forcing 1000FD link up."
            hw.wf(MAC_MODE, *self.mac_mode | mac_mode::SEND_CONFIGS);
            hw.delay(t.mac_mode_settle).await;
            hw.wf(MAC_MODE, *self.mac_mode);
            hw.delay(t.mac_mode_settle).await;
            return Ok((true, Some((0, 0))));
        }
        let mut up = false;
        let mut flow = None;
        if let Some((lcl, rmt)) = self.fiber_autoneg().await {
            flow = Some((lcl, rmt));
            up = true;
        }
        // linux: up to 30 times, 20 µs, clear the changes, 40 µs, look.
        let mut w = wait::Paced::start(hw.hal, Wait::SerdesStatus, t.serdes_settle);
        loop {
            hw.delay(t.serdes_settle_pre).await;
            hw.wf(
                MAC_STATUS,
                mac_status::SYNC_CHANGED | mac_status::CFG_CHANGED,
            );
            hw.delay(t.mac_mode_settle).await;
            let s = hw.r(MAC_STATUS);
            if s & (mac_status::SYNC_CHANGED | mac_status::CFG_CHANGED) == 0 {
                w.ready(());
                break;
            }
            if w.not_yet_in(Duration::ZERO, s).await.is_err() {
                break;
            }
        }
        let st = hw.r(MAC_STATUS);
        if !up && st & mac_status::PCS_SYNCED != 0 && st & mac_status::RCVD_CFG == 0 {
            up = true;
        }
        Ok((up, flow))
    }

    /// `fiber_autoneg()`: run [`Aneg`] a microsecond a tick for at most
    /// [`ws::MAX_TICKS`] ticks. The advertisements on success.
    async fn fiber_autoneg(&mut self) -> Option<(u16, u16)> {
        let hw = self.hw;
        let t = hw.t;
        hw.wf(MAC_TX_AUTO_NEG, 0);
        let tmp = *self.mac_mode & !mac_mode::PORT_MODE_MASK;
        hw.wf(MAC_MODE, tmp | mac_mode::PORT_MODE_GMII);
        hw.delay(t.mac_mode_settle).await;
        hw.wf(MAC_MODE, *self.mac_mode | mac_mode::SEND_CONFIGS);
        hw.delay(t.mac_mode_settle).await;
        let fc = ws::advert_flowctrl_1000x(self.cfg.flowctrl);
        let mut an = Aneg::start();
        let mut w = wait::Paced::start(hw.hal, Wait::FiberAneg, t.fiber_aneg);
        let ret = loop {
            let st = hw.r(MAC_STATUS);
            let rx = if st & mac_status::RCVD_CFG != 0 {
                Some(hw.r(MAC_RX_AUTO_NEG))
            } else {
                None
            };
            let (r, out) = an.step(rx, fc);
            match out {
                Some(Out::Send(word)) => {
                    hw.w(MAC_TX_AUTO_NEG, word);
                    *self.mac_mode |= mac_mode::SEND_CONFIGS;
                    hw.wf(MAC_MODE, *self.mac_mode);
                    hw.delay(t.mac_mode_settle).await;
                }
                Some(Out::Idle) => {
                    *self.mac_mode &= !mac_mode::SEND_CONFIGS;
                    hw.wf(MAC_MODE, *self.mac_mode);
                    hw.delay(t.mac_mode_settle).await;
                }
                None => {}
            }
            if matches!(r, Ret::Done | Ret::Failed) {
                w.ready(());
                break r;
            }
            if w.not_yet(st).await.is_err() {
                break r;
            }
        };
        *self.mac_mode &= !mac_mode::SEND_CONFIGS;
        hw.wf(MAC_MODE, *self.mac_mode);
        hw.delay(t.mac_mode_settle).await;
        an.succeeded(ret).then(|| an.advertisements())
    }

    /// `tg3_setup_fiber_mii_phy()`. `force_reset` resets the PHY first.
    /// Returns `None` when Linux returns early (autonegotiation was just
    /// (re)started: the link reports later).
    pub async fn setup_mii(&mut self, force_reset: bool) -> Result<Option<Outcome>> {
        let hw = self.hw;
        let t = hw.t;
        let a = self.ape;
        let p = self.phy;
        let chip = self.chip;
        let cfg = self.cfg;
        let mut speed = None;
        let mut duplex = None;
        let mut up = false;
        let mut lcl = 0u16;
        let mut rmt = 0u16;
        let sgmii = if chip.is(Asic::A5719) || chip.is(Asic::A5720) {
            match p.read(hw, a, SERDES_TG3_1000X_STATUS).await {
                Ok(s) if s & SERDES_TG3_SGMII_MODE != 0 => Some(s),
                Err(crate::error::Error::Gone) => return Err(crate::error::Error::Gone),
                _ => None,
            }
        } else {
            None
        };
        if let Some(sgsr) = sgmii {
            if force_reset {
                p.reset(hw, a, chip).await?;
            }
            let mut m = *self.mac_mode & !mac_mode::PORT_MODE_MASK;
            if sgsr & SERDES_TG3_LINK_UP == 0 {
                m |= mac_mode::PORT_MODE_GMII;
            } else {
                up = true;
                if sgsr & SERDES_TG3_SPEED_1000 != 0 {
                    speed = Some(Speed::M1000);
                    m |= mac_mode::PORT_MODE_GMII;
                } else if sgsr & SERDES_TG3_SPEED_100 != 0 {
                    speed = Some(Speed::M100);
                    m |= mac_mode::PORT_MODE_MII;
                } else {
                    speed = Some(Speed::M10);
                    m |= mac_mode::PORT_MODE_MII;
                }
                duplex = Some(if sgsr & SERDES_TG3_FULL_DUPLEX != 0 {
                    Duplex::Full
                } else {
                    Duplex::Half
                });
            }
            self.mac_mode_write(m).await;
            clear_mac_status(hw).await;
        } else {
            let m = *self.mac_mode | mac_mode::PORT_MODE_GMII;
            self.mac_mode_write(m).await;
            clear_mac_status(hw).await;
            if force_reset {
                p.reset(hw, a, chip).await?;
            }
            let link_5714 = |bmsr: u16| -> u16 {
                if !chip.is(Asic::A5714) {
                    return bmsr;
                }
                if hw.r(MAC_TX_STATUS) & sg_dig::TX_STATUS_LINK_UP != 0 {
                    bmsr | BMSR_LSTATUS
                } else {
                    bmsr & !BMSR_LSTATUS
                }
            };
            p.read(hw, a, MII_BMSR).await?;
            let mut bmsr = link_5714(p.read(hw, a, MII_BMSR).await?);
            let mut bmcr = p.read(hw, a, MII_BMCR).await?;
            if cfg.autoneg && !force_reset && self.serdes.parallel_detect {
                // "do nothing, just check for link up at the end"
            } else if cfg.autoneg {
                let adv = p.read(hw, a, MII_ADVERTISE).await?;
                let newadv = (adv
                    & !(ADVERTISE_1000XFULL
                        | ADVERTISE_1000XHALF
                        | ADVERTISE_1000XPAUSE
                        | ADVERTISE_1000XPSE_ASYM
                        | ADVERTISE_SLCT))
                    | ws::advert_flowctrl_1000x(cfg.flowctrl)
                    | adv_x(cfg);
                if newadv != adv || bmcr & BMCR_ANENABLE == 0 {
                    p.write(hw, a, MII_ADVERTISE, newadv).await?;
                    bmcr |= BMCR_ANENABLE | BMCR_ANRESTART;
                    p.write(hw, a, MII_BMCR, bmcr).await?;
                    hw.wf(MAC_EVENT, mac_event::LNKSTATE_CHANGED);
                    self.serdes.counter = AN_TIMEOUT_5714S;
                    self.serdes.parallel_detect = false;
                    return Ok(None);
                }
            } else {
                bmcr &= !BMCR_SPEED1000;
                let mut new_bmcr = bmcr & !(BMCR_ANENABLE | BMCR_FULLDPLX);
                if cfg.duplex == Duplex::Full {
                    new_bmcr |= BMCR_FULLDPLX;
                }
                if new_bmcr != bmcr {
                    // "BMCR_SPEED1000 is a reserved bit that needs to be set on write."
                    new_bmcr |= BMCR_SPEED1000;
                    // "Force a linkdown"
                    if self.link_up {
                        let adv = p.read(hw, a, MII_ADVERTISE).await?
                            & !(ADVERTISE_1000XFULL | ADVERTISE_1000XHALF | ADVERTISE_SLCT);
                        p.write(hw, a, MII_ADVERTISE, adv).await?;
                        p.write(hw, a, MII_BMCR, bmcr | BMCR_ANRESTART | BMCR_ANENABLE)
                            .await?;
                        hw.delay(t.rx_mode_settle).await;
                    }
                    p.write(hw, a, MII_BMCR, new_bmcr).await?;
                    bmcr = new_bmcr;
                    p.read(hw, a, MII_BMSR).await?;
                    bmsr = link_5714(p.read(hw, a, MII_BMSR).await?);
                    self.serdes.parallel_detect = false;
                }
            }
            if bmsr & BMSR_LSTATUS != 0 {
                speed = Some(Speed::M1000);
                up = true;
                duplex = Some(if bmcr & BMCR_FULLDPLX != 0 {
                    Duplex::Full
                } else {
                    Duplex::Half
                });
                if bmcr & BMCR_ANENABLE != 0 {
                    lcl = p.read(hw, a, MII_ADVERTISE).await?;
                    rmt = p.read(hw, a, MII_LPA).await?;
                    let common = lcl & rmt;
                    if common & (ADVERTISE_1000XHALF | ADVERTISE_1000XFULL) != 0 {
                        duplex = Some(if common & ADVERTISE_1000XFULL != 0 {
                            Duplex::Full
                        } else {
                            Duplex::Half
                        });
                    } else if !chip.has(Class::CLASS_5780) {
                        // "Link is up via parallel detect"
                    } else {
                        up = false;
                    }
                }
            }
        }
        // fiber_setup_done:
        let flow = (up && duplex == Some(Duplex::Full)).then_some((lcl, rmt));
        // linux: the half-duplex bit follows the duplex the *previous*
        // setup recorded (`tp->link_config.active_duplex` is updated after).
        let mut m = *self.mac_mode & !mac_mode::HALF_DUPLEX;
        if self.active_duplex == Some(Duplex::Half) {
            m |= mac_mode::HALF_DUPLEX;
        }
        self.mac_mode_write(m).await;
        hw.wf(MAC_EVENT, mac_event::LNKSTATE_CHANGED);
        Ok(Some(Outcome {
            up,
            speed: if up { speed } else { None },
            duplex: if up { duplex } else { None },
            flow,
        }))
    }

    /// `tg3_serdes_parallel_detect()`: the timer's MII SerDes half on the
    /// 5780 class. Turns autonegotiation off when the partner sends no
    /// configuration words but there is signal, and back on when it starts.
    pub async fn parallel_detect(&mut self) -> Result<()> {
        use crate::phy::reg::{MII_TG3_DSP_ADDRESS, MII_TG3_DSP_RW_PORT, MII_TG3_MISC_SHDW};
        let hw = self.hw;
        let a = self.ape;
        let p = self.phy;
        if self.serdes.counter != 0 {
            // "Give autoneg time to complete."
            self.serdes.counter -= 1;
            return Ok(());
        }
        if !self.link_up && self.cfg.autoneg {
            let bmcr = p.read(hw, a, MII_BMCR).await?;
            if bmcr & BMCR_ANENABLE != 0 {
                // "Select shadow register 0x1f"
                p.write(hw, a, MII_TG3_MISC_SHDW, 0x7c00).await?;
                let phy1 = p.read(hw, a, MII_TG3_MISC_SHDW).await?;
                // "Select expansion interrupt status register"
                p.write(hw, a, MII_TG3_DSP_ADDRESS, MII_TG3_DSP_EXP1_INT_STAT)
                    .await?;
                p.read(hw, a, MII_TG3_DSP_RW_PORT).await?;
                let phy2 = p.read(hw, a, MII_TG3_DSP_RW_PORT).await?;
                if phy1 & 0x10 != 0 && phy2 & 0x20 == 0 {
                    // "We have signal detect and not receiving config code
                    // words, link is up by parallel detection."
                    let bmcr = (bmcr & !BMCR_ANENABLE) | BMCR_SPEED1000 | BMCR_FULLDPLX;
                    p.write(hw, a, MII_BMCR, bmcr).await?;
                    self.serdes.parallel_detect = true;
                }
            }
        } else if self.link_up && self.cfg.autoneg && self.serdes.parallel_detect {
            p.write(hw, a, MII_TG3_DSP_ADDRESS, MII_TG3_DSP_EXP1_INT_STAT)
                .await?;
            let phy2 = p.read(hw, a, MII_TG3_DSP_RW_PORT).await?;
            if phy2 & 0x20 != 0 {
                // "Config code words received, turn on autoneg."
                let bmcr = p.read(hw, a, MII_BMCR).await?;
                p.write(hw, a, MII_BMCR, bmcr | BMCR_ANENABLE).await?;
                self.serdes.parallel_detect = false;
            }
        }
        Ok(())
    }
}

/// `ethtool_adv_to_mii_adv_x()` of the link's advertisement: a SerDes
/// advertises 1000BASE-X full (and half) duplex where the configuration
/// asks for gigabit.
#[must_use]
pub const fn adv_x(cfg: &LinkConfig) -> u16 {
    let mut v = 0;
    if cfg.advertising.contains(phy::Advertise::FULL_1000) {
        v |= ADVERTISE_1000XFULL;
    }
    if cfg.advertising.contains(phy::Advertise::HALF_1000) {
        v |= ADVERTISE_1000XHALF;
    }
    v
}

/// `tg3_clear_mac_status()`.
pub async fn clear_mac_status<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) {
    hw.w(MAC_EVENT, 0);
    hw.wf(
        MAC_STATUS,
        mac_status::SYNC_CHANGED
            | mac_status::CFG_CHANGED
            | mac_status::MI_COMPLETION
            | mac_status::LNKSTATE_CHANGED,
    );
    hw.delay(hw.t.mac_mode_settle).await;
}

/// `tg3_timer()`'s TBI poll (`TG3_FLAG_POLL_SERDES`): does `MAC_STATUS`
/// say the link needs setting up again?
#[must_use]
pub const fn poll_needs_setup(link_up: bool, mac_status_v: u32) -> bool {
    (link_up && mac_status_v & mac_status::LNKSTATE_CHANGED != 0)
        || (!link_up && mac_status_v & (mac_status::PCS_SYNCED | mac_status::SIGNAL_DET) != 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn poll_decision() {
        assert!(poll_needs_setup(true, mac_status::LNKSTATE_CHANGED));
        assert!(!poll_needs_setup(true, mac_status::PCS_SYNCED));
        assert!(poll_needs_setup(false, mac_status::SIGNAL_DET));
        assert!(!poll_needs_setup(false, mac_status::LNKSTATE_CHANGED));
    }

    #[test]
    fn advertisement_x() {
        assert_eq!(
            adv_x(&LinkConfig::LINUX),
            ADVERTISE_1000XFULL | ADVERTISE_1000XHALF
        );
    }
}
