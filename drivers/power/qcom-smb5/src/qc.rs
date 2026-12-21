//! Manual QC2/QC3 adapter detection and voltage changes.
//!
//! The port owner supplies a dedicated charger, exclusive access to D+
//! and D− and an ADC measuring VBUS. Detect only after PD and data mode
//! have been ruled out. Call [`Link::check`] on source changes, before
//! lending current and periodically while charging. A failed or canceled
//! operation keeps the controls reserved until [`Link::release`]. On
//! power loss, stop any secondary, release, then restart the charger.
//!
//! linux: smb5-lib.c, smblib_hvdcp_detect_enable, smblib_dp_dm,
//! smb5_usbin_uv_irq_handler, smblib_hvdcp_exit_config.
use crate::{
    Controller, Error, Fault, Frequency, Input, Invalid, Result,
    error::bus,
    io::{checked, expect},
    regs::{
        ADAPTER_ALLOW, AICL_OPTIONS, CHG_ENABLE, CMD_APSD, CMD_IL, FSW_SEL, OTG, PULSE_MAX,
        USB_OPTIONS_1,
    },
    secondary::combine,
};
use adc::Voltage;
use charger::{
    Point,
    secondary::{Feed, Supply},
};
use core::{num::NonZeroU8, time::Duration};
use hw::{Bound, Diag, Sleep, lifecycle::enter};
use spmi::Spmi;
pub(crate) mod adapter;
mod release;
const OPTIONS: u8 = 0x6c;
const MANUAL: u8 = 0x0c;
const QC2_MAX: u8 = 0xc0;
const COLLAPSE: u8 = 0x80;
const FIVE: u16 = 5000;
const STEP: u16 = 200;

/// Detected adapter protocol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Three fixed settings.
    Fixed,
    /// 200 mV steps relative to 5 V.
    Pulsed,
}
impl Mode {
    /// Supported levels in the 5…12 V operating range.
    pub const fn accepts(self, mv: u16) -> bool {
        match self {
            Self::Fixed => matches!(mv, FIVE | 9000 | 12000),
            Self::Pulsed => mv >= FIVE && mv <= 12000 && (mv - FIVE).is_multiple_of(STEP),
        }
    }
    const fn supply(self) -> Supply {
        match self {
            Self::Fixed => Supply::QuickCharge2,
            Self::Pulsed => Supply::QuickCharge3,
        }
    }
}
/// Derive the DCDC switching rate from the adapter's operating band.
/// linux: smblib_hvdcp3_set_fsw and smb5_chg_init.
pub const fn frequency(mv: u16) -> Frequency {
    match mv {
        ..6000 => Frequency::Khz600,
        6000..9000 => Frequency::Khz800,
        9000..12000 => Frequency::Khz1050,
        _ => Frequency::Khz1200,
    }
}
const fn ceiling(mv: u16) -> u8 {
    match mv {
        ..9000 => 0,
        9000..12000 => 0x40,
        _ => 0x80,
    }
}
/// Independently established limits and ADC measurement settings.
#[derive(Clone, Copy, Debug)]
pub struct Settings {
    /// Maximum authorized adapter setting in mV, including BC fallback.
    pub maximum_mv: u16,
    /// Safe input draw during negotiation, 50 mA steps up to 1 A.
    pub transition_ma: u16,
    /// Allow the hardware authentication algorithm. Some host firmware
    /// owns this bit. In that case pass false to preserve its setting.
    pub authentication: bool,
    /// Absolute permitted deviation on VBUS. A pulse also needs a
    /// measured change of at least 100 mV in the intended direction.
    pub tolerance_uv: u32,
    /// Fresh conversions per observation.
    pub samples: NonZeroU8,
    /// Minimum time before sampling after a voltage command.
    pub settle: Duration,
    /// Per-step voltage deadline after settling.
    pub voltage: Bound,
}
impl Settings {
    fn validate(self, cap: u16) -> Result<()> {
        Input::Current(self.transition_ma).validate(cap.min(1000))?;
        if !Mode::Pulsed.accepts(self.maximum_mv) || self.tolerance_uv > 500_000 {
            return Err(Invalid::Range.into());
        }
        Ok(())
    }
    const fn options(self) -> u8 {
        if self.authentication {
            OPTIONS
        } else {
            OPTIONS & !0x40
        }
    }
}
/// Manual HVDCP ownership and recovery state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Adapter controls available.
    Idle,
    /// Authenticating and establishing a measured 5 V baseline.
    Detecting,
    /// At the verified baseline, awaiting a current and voltage request.
    Ready,
    /// In transition with a conservative input limit.
    Changing,
    /// Authorized voltage and settled current.
    Active,
    /// Dropping the agreement and restoring the input controls.
    Releasing,
    /// Stop secondaries and release, or derate a failed QC2 setting.
    Failed,
}
hw::staged! {
    State{Idle=>Stopped,Detecting=>Handoff,Ready=>Configured,Changing=>Configured,Active=>Running,Releasing=>Configured,Failed=>Failed,}
}
#[derive(Clone, Copy)]
struct Saved {
    options: u8,
    ceiling: u8,
    aicl: u8,
    frequency: u8,
}
#[derive(Clone, Copy)]
struct Owner {
    settings: Settings,
    saved: Saved,
    mode: Option<Mode>,
    mv: u16,
}
impl Owner {
    fn mode(self) -> Result<Mode> {
        self.mode.ok_or(Invalid::State.into())
    }
}
pub(crate) struct Session {
    state: State,
    owner: Option<Owner>,
    feed: Option<Feed>,
}
impl Session {
    pub(crate) const EMPTY: Self = Self {
        state: State::Idle,
        owner: None,
        feed: None,
    };
    pub(crate) fn unowned(&self) -> Result<()> {
        if self.state == State::Idle {
            Ok(())
        } else {
            Err(Invalid::Conflict.into())
        }
    }
    pub(crate) fn stable(&self) -> Result<()> {
        if matches!(self.state, State::Idle | State::Active) {
            Ok(())
        } else {
            Err(Invalid::Conflict.into())
        }
    }
    pub(crate) fn interrupt(&mut self, h: &(impl Diag + ?Sized)) {
        if self.state != State::Idle {
            self.feed = None;
            enter(h, &mut self.state, State::Failed);
        }
    }
}
/// Borrow the same bus, channel and calibrated ADC across all operations.
pub struct Link<'a, B: ?Sized, A: Voltage<B> + ?Sized> {
    ctrl: &'a mut Controller,
    b: &'a mut B,
    adc: &'a mut A,
    channel: A::Channel,
}
impl Controller {
    /// Current manual HVDCP stage.
    pub const fn qc_state(&self) -> State {
        self.qc.state
    }
    /// Budget confirmed by the ADC and AICL. Withdrawn before any change.
    pub const fn negotiated(&self) -> Option<Feed> {
        self.qc.feed
    }
    /// Bind the PMIC and the VBUS channel for manual operation.
    pub fn qc<'a, B: ?Sized, A: Voltage<B> + ?Sized>(
        &'a mut self,
        b: &'a mut B,
        adc: &'a mut A,
        channel: A::Channel,
    ) -> Link<'a, B, A> {
        Link {
            ctrl: self,
            b,
            adc,
            channel,
        }
    }
    pub(crate) async fn suspend_usb<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.interrupt(h);
        let p = self.cfg.pages;
        let mut result = self.inhibit(b, h).await;
        result = combine(result, checked(b, h, p.charger, CHG_ENABLE, 1, 0).await);
        combine(result, checked(b, h, p.usb, CMD_IL, 1, 1).await)
    }
}
impl<B: Spmi + ?Sized, A: Voltage<B> + ?Sized> Link<'_, B, A> {
    fn owner(&self) -> Result<Owner> {
        self.ctrl.qc.owner.ok_or(Invalid::State.into())
    }
    async fn failed<H: Sleep + Diag + ?Sized>(&mut self, h: &H, cause: Error) -> Error {
        self.ctrl.qc.interrupt(h);
        let cutoff = self.ctrl.suspend_usb(self.b, h).await;
        if cause == Error::Gone {
            cause
        } else {
            cutoff.err().unwrap_or(cause)
        }
    }
    async fn ready<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let p = self.ctrl.active()?;
        expect(self.b, h, p.charger, CHG_ENABLE, 1, 0).await?;
        expect(self.b, h, p.dcdc, OTG, 1, 0).await?;
        expect(self.b, h, p.usb, ADAPTER_ALLOW, 15, 0).await?;
        expect(self.b, h, p.usb, AICL_OPTIONS, 4, 4).await
    }
    /// Take manual control after BC1.2 identified a dedicated adapter.
    /// The host has stopped charging, disconnected USB data and enabled
    /// AICL. A new APSD cycle must identify a QC adapter before a command.
    pub async fn detect<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        settings: Settings,
    ) -> Result<Mode> {
        let p = self.ctrl.independent()?;
        settings.validate(self.ctrl.cfg.cap.usb_ma)?;
        self.ready(h).await?;
        self.sink(h).await?;
        if !matches!(
            self.ctrl.adapter(self.b, h).await?,
            crate::Adapter::Bc(crate::Charger::Dcp) | crate::Adapter::Qc2 | crate::Adapter::Qc3
        ) {
            return Err(Fault::Adapter.into());
        }
        let saved = Saved {
            options: p.usb.byte(self.b, h, USB_OPTIONS_1).await.map_err(bus)?,
            ceiling: p.usb.byte(self.b, h, PULSE_MAX).await.map_err(bus)?,
            aicl: p.usb.byte(self.b, h, AICL_OPTIONS).await.map_err(bus)?,
            frequency: p.dcdc.byte(self.b, h, FSW_SEL).await.map_err(bus)?,
        };
        self.ctrl.qc.owner = Some(Owner {
            settings,
            saved,
            mode: None,
            mv: FIVE,
        });
        self.discover(h, false).await
    }
    async fn discover<H: Sleep + Diag + ?Sized>(&mut self, h: &H, derate: bool) -> Result<Mode> {
        let p = self.ctrl.cfg.pages;
        let cfg = self.owner()?.settings;
        self.ctrl.qc.feed = None;
        enter(h, &mut self.ctrl.qc.state, State::Detecting);
        let result = async {
            self.ctrl.inhibit(self.b, h).await?;
            self.ctrl
                .program_usb(self.b, h, Input::Current(cfg.transition_ma))
                .await?;
            checked(
                self.b,
                h,
                p.usb,
                PULSE_MAX,
                QC2_MAX,
                ceiling(cfg.maximum_mv),
            )
            .await?;
            if derate {
                checked(self.b, h, p.usb, AICL_OPTIONS, COLLAPSE, 0).await?;
            }
            checked(
                self.b,
                h,
                p.usb,
                USB_OPTIONS_1,
                cfg.options(),
                MANUAL | 0x40,
            )
            .await?;
            p.usb.write(self.b, h, CMD_APSD, &[1]).await.map_err(bus)?;
            let mode = self.identify(h).await?;
            if derate && mode != Mode::Fixed {
                return Err(Fault::Adapter.into());
            }
            self.ctrl.qc.owner.as_mut().ok_or(Invalid::State)?.mode = Some(mode);
            self.baseline(h, mode).await?;
            Ok(mode)
        }
        .await;
        match result {
            Ok(mode) => {
                enter(h, &mut self.ctrl.qc.state, State::Ready);
                Ok(mode)
            }
            Err(e) => Err(self.failed(h, e).await),
        }
    }
    /// Apply a voltage and an authorized input ceiling in mA. AICL can
    /// lower the returned budget. The primary initially owns the whole
    /// amount, reduce it before granting a secondary share.
    pub async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        mv: u16,
        ma: u16,
    ) -> Result<Feed> {
        self.ctrl.unleased()?;
        if !matches!(self.ctrl.qc_state(), State::Ready | State::Active) {
            return Err(Invalid::State.into());
        }
        let owner = self.owner()?;
        let mode = owner.mode()?;
        if !mode.accepts(mv) || mv > owner.settings.maximum_mv {
            return Err(Invalid::Range.into());
        }
        Input::Current(ma).validate(self.ctrl.cfg.cap.usb_ma)?;
        if let Err(e) = self.ready(h).await {
            if e == Error::Device(Fault::Readback(CHG_ENABLE)) {
                return Err(Invalid::Conflict.into());
            }
            return Err(self.failed(h, e).await);
        }
        let standby_cap = self
            .ctrl
            .qc
            .feed
            .map_or(owner.settings.transition_ma, |feed| {
                (feed.point.ua / 1000) as u16
            });
        self.ctrl.qc.feed = None;
        enter(h, &mut self.ctrl.qc.state, State::Changing);
        let settled = match self.change(h, owner, mv, ma, standby_cap).await {
            Ok(actual) => actual,
            Err(e) => return Err(self.failed(h, e).await),
        };
        let feed = Feed {
            supply: mode.supply(),
            point: Point {
                uv: u32::from(mv) * 1000,
                ua: u32::from(settled) * 1000,
            },
        };
        self.ctrl.qc.feed = Some(feed);
        self.ctrl.qc.owner = Some(Owner { mv, ..owner });
        enter(h, &mut self.ctrl.qc.state, State::Active);
        Ok(feed)
    }
    /// Verify a live supply. On error the controller inhibits SMB_EN,
    /// suspends input and requires secondary cleanup and QC recovery.
    pub async fn check<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Feed> {
        let feed = self.ctrl.negotiated().ok_or(Invalid::State)?;
        let owner = self.owner()?;
        if let Err(e) = self.live(h, owner.mode()?, owner.mv).await {
            return Err(self.failed(h, e).await);
        }
        Ok(feed)
    }
}
