//! Connector binding, BC1.2, USB data switching and thermal isolation.
//! linux: `bc_max77759.c`, vendor_bc12_alert, `usb_psy.c`,
//! set_sdp_current_limit and `tcpci_max77759.c`, enable_data_path_locked.
use crate::{
    Bc, Cc, Controller, DataPath, Error, Fault, Invalid, Irq, Mode, Orientation, Result, Rp, State,
    Status,
    regs::{CC_CTRL1, CC_CTRL2, ROLE_CTRL, TCPC_CTRL, VENDOR_BC_CTRL2},
};
use charger::{Gate, GateMode};
use core::time::Duration;
use gpio::{Line, Output};
use hw::{Diag, Instant, Kind, Sleep, error::BusError, lifecycle::enter, time::ms, wait};
use i2c::I2c;
use usb_pd::typec::Charger;

/// Electrical Type-C attachment. Apply a caller-supplied debounce before
/// enabling any path. Debug and audio accessories need separate policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Attachment {
    /// Neither contact terminated.
    Detached,
    /// DRP sequencing or unstable power.
    Searching,
    /// A source offers this current and VBUS is present.
    RemoteSource(Orientation, Rp),
    /// A sink is attached. The boolean indicates Ra on the other pin.
    RemoteSink(Orientation, bool),
    /// Both pins present Ra.
    Audio,
    /// Both pins have a device or source termination.
    Debug,
    /// Indeterminate state, including VBUS without a valid CC.
    Unknown,
}
impl Status {
    /// Resolve an orientation only when exactly one CC is usable.
    pub const fn attachment(self) -> Attachment {
        if self.toggling {
            return Attachment::Searching;
        }
        match (self.cc1, self.cc2) {
            (Cc::Open, Cc::Open) if !self.present() => Attachment::Detached,
            (Cc::Ra, Cc::Ra) => Attachment::Audio,
            (Cc::Rd, Cc::Rd) | (Cc::Rp(_), Cc::Rp(_)) => Attachment::Debug,
            (Cc::Rd, Cc::Ra | Cc::Open) => {
                Attachment::RemoteSink(Orientation::Cc1, matches!(self.cc2, Cc::Ra))
            }
            (Cc::Ra | Cc::Open, Cc::Rd) => {
                Attachment::RemoteSink(Orientation::Cc2, matches!(self.cc1, Cc::Ra))
            }
            (Cc::Rp(rp), Cc::Open) if self.present() => {
                Attachment::RemoteSource(Orientation::Cc1, rp)
            }
            (Cc::Open, Cc::Rp(rp)) if self.present() => {
                Attachment::RemoteSource(Orientation::Cc2, rp)
            }
            (Cc::Rp(_), Cc::Open) | (Cc::Open, Cc::Rp(_)) => Attachment::Searching,
            _ => Attachment::Unknown,
        }
    }
}
/// Current accepted by the enumerating device. Use the minimum of this
/// limit and any smaller platform allowance on a standard downstream port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Enumeration {
    /// No data connection yet.
    Waiting,
    /// USB 2 or lower, before SET_CONFIGURATION.
    Connected,
    /// USB 3 or later, before SET_CONFIGURATION.
    Super,
    /// Configured by the host with the given current allowance in µA.
    Configured(u32),
    /// Host suspended the port.
    Suspended,
}
impl Enumeration {
    /// USB bus current in microamps. This value alone never permits
    /// charging an unattached or isolated port.
    pub const fn microamps(self) -> u32 {
        match self {
            Self::Waiting | Self::Connected => 100_000,
            Self::Super => 150_000,
            Self::Configured(ua) => ua,
            Self::Suspended => 2_500,
        }
    }
}
/// Detector timing and policy. Caller sets the precharge workaround
/// and enumeration watchdog only for qualified chargers.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Duration of the D+ pulse on a charging downstream port.
    pub pulse: Duration,
    /// Report an SDP which never began enumeration.
    pub enumeration: Option<Duration>,
    /// DCD reattempts for a single attachment.
    pub retries: Retries,
}
/// DCD timeout retry budget.
#[derive(Debug, Clone, Copy)]
pub struct Retries {
    /// Manual retries after the initial detection.
    pub detection: u8,
}
impl Retries {
    /// linux: vendor_bc12_alert, retry_done.
    pub const LINUX: Self = Self { detection: 1 };
}
impl Config {
    /// linux: enable_dp_pulse. Enumeration timeout is optional.
    pub const LINUX: Self = Self {
        pulse: ms(100),
        enumeration: None,
        retries: Retries::LINUX,
    };
}
/// Local USB role and routing permission.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Data {
    /// Release all D+/D- functions.
    Detached,
    /// Host supplies data independently of the detector.
    Host,
    /// Device attaches only after BC completion or an external decision.
    Device {
        /// PD established a data-capable partner.
        pd: bool,
        /// Explicit permission to connect without BC detection.
        bypass: bool,
    },
}
/// BC state retained until detach.
#[derive(Debug, Clone, Copy)]
pub struct Detector {
    cfg: Config,
    charger: Option<Charger>,
    attempts: u8,
    active: bool,
    expired: bool,
    enumeration: Enumeration,
    deadline: Option<Instant>,
    path: Option<DataPath>,
}
impl Detector {
    /// Start with no assumptions about the hardware switches.
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            charger: None,
            attempts: 0,
            active: false,
            expired: false,
            enumeration: Enumeration::Waiting,
            deadline: None,
            path: None,
        }
    }
    /// Last stable charger type.
    pub const fn charger(&self) -> Option<Charger> {
        self.charger
    }
    /// Present D+/D- route if explicitly known.
    pub const fn path(&self) -> Option<DataPath> {
        self.path
    }
    /// USB framework indication. An observed host cancels the watchdog.
    pub fn enumeration(&mut self, e: Enumeration) {
        self.enumeration = e;
        if e != Enumeration::Waiting {
            self.deadline = None;
        }
    }
    /// Earliest time for a missing SDP host indication.
    pub const fn deadline(&self) -> Option<Instant> {
        self.deadline
    }
    /// Possible noncompliant SDP. Do not raise current until the caller
    /// verifies the source and explicitly accepts the DCP fallback.
    pub fn noncompliant(&self, now: Instant) -> bool {
        self.expired || self.deadline.is_some_and(|d| d <= now)
    }
    /// Reclassify a timed-out SDP after external authorization.
    pub fn accept_dedicated(&mut self, now: Instant) -> Result<()> {
        if self.charger != Some(Charger::Sdp)
            || self.enumeration != Enumeration::Waiting
            || !self.noncompliant(now)
        {
            return Err(Invalid::Detection.into());
        }
        self.charger = Some(Charger::Dcp);
        self.expired = false;
        self.deadline = None;
        Ok(())
    }
    /// Select the non-PD ceiling. Apply only with confirmed VBUS.
    /// A PD contract supersedes all of these observations.
    pub fn ceiling(&self, rp: Rp, max_ua: u32) -> u32 {
        let ua = match rp {
            Rp::A3 => 3_000_000,
            Rp::A1_5 => 1_500_000,
            Rp::Default => match self.charger {
                Some(Charger::Dcp | Charger::Cdp) => 1_500_000,
                Some(Charger::Sdp) => self.enumeration.microamps(),
                None => 100_000,
            },
        };
        ua.min(max_ua)
    }
    fn observe(&mut self, bc: Bc, vendor: u16, now: Instant) {
        self.active = if vendor & 0x10 != 0 {
            false
        } else {
            bc.running() || vendor & 8 != 0
        };
        if self.active || bc.timeout() {
            self.charger = None;
            self.deadline = None;
            self.expired = false;
            return;
        }
        let old = self.charger;
        self.charger = bc.charger();
        if self.charger == Some(Charger::Sdp) && self.enumeration == Enumeration::Waiting {
            if old != self.charger {
                self.deadline = self.cfg.enumeration.map(|d| now + d);
            }
            self.expired |= vendor & 4 != 0;
        } else {
            self.deadline = None;
            self.expired = false;
        }
    }
    /// Process a vendor BC interrupt and issue a single bounded manual
    /// retry per DCD timeout while the detector owns D+/D-.
    pub async fn alert<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller,
        b: &mut B,
        h: &H,
        irq: Irq,
    ) -> Result<()> {
        let Some(bc) = irq.bc else {
            return Ok(());
        };
        if self.path == Some(DataPath::Detect) {
            self.observe(bc, irq.vendor, h.now());
            if irq.vendor & 2 != 0 && bc.timeout() && self.attempts < self.cfg.retries.detection {
                self.attempts += 1;
                self.active = true;
                c.retry_bc(b, h).await?;
            }
        } else if irq.vendor & 4 != 0 && self.charger == Some(Charger::Sdp) {
            self.expired = true;
        }
        Ok(())
    }
    /// Apply role and detector results to the hardware. Returns true
    /// when the host may activate the USB data controller. On failure
    /// or interruption keep it disabled and restart the port.
    pub async fn select<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller,
        b: &mut B,
        h: &H,
        data: Data,
    ) -> Result<bool> {
        c.idle()?;
        let path = match data {
            Data::Detached => DataPath::Open,
            Data::Host | Data::Device { bypass: true, .. } => DataPath::Usb,
            Data::Device { pd, .. }
                if !self.active
                    && (pd || matches!(self.charger, Some(Charger::Cdp | Charger::Sdp))) =>
            {
                DataPath::Usb
            }
            Data::Device { .. } if self.charger == Some(Charger::Dcp) => DataPath::Open,
            Data::Device { .. } => DataPath::Detect,
        };
        if data == Data::Detached {
            *self = Self::new(self.cfg);
        }
        if self.path != Some(path) {
            self.path = None;
            c.data_path(b, h, path).await?;
            if path == DataPath::Usb
                && self.charger == Some(Charger::Cdp)
                && matches!(data, Data::Device { pd: false, .. })
            {
                c.cdp_pulse(b, h, self.cfg.pulse).await?;
            }
            self.path = Some(path);
            self.active = path == DataPath::Detect;
        }
        Ok(path == DataPath::Usb)
    }
}
impl Controller {
    pub(crate) async fn release_pulse<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.pulse {
            self.update(b, h, VENDOR_BC_CTRL2, 0x1c, 0x0c).await?;
            self.pulse = false;
        }
        Ok(())
    }
    async fn cdp_pulse<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        d: Duration,
    ) -> Result<()> {
        self.pulse = true;
        enter(h, &mut self.state, State::Pulsing);
        let result = async {
            self.update(b, h, VENDOR_BC_CTRL2, 0x1c, 0x18).await?;
            wait::delay(h, d).await;
            self.release_pulse(b, h).await
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    /// Change the active resistor during an authorized PR_SWAP.
    /// The inactive contact remains open throughout VCONN sourcing.
    pub async fn attached_role<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        source: Option<Rp>,
    ) -> Result<()> {
        self.idle()?;
        let role = self.read(b, h, ROLE_CTRL).await?;
        let cc2 = self.read(b, h, TCPC_CTRL).await? & 1 != 0;
        if !matches!((role & 0x4f, cc2), (13 | 14, false) | (7 | 11, true)) {
            return Err(Invalid::Orientation.into());
        }
        let pull = if source.is_some() { 1 } else { 2 };
        let pins = if cc2 { 3 | (pull << 2) } else { 0x0c | pull };
        self.write(
            b,
            h,
            ROLE_CTRL,
            pins | source.map_or(0, |rp| (rp as u8) << 4),
        )
        .await
    }
}

pub(crate) fn path(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Switch(k).into(),
    }
}
/// Physical port gate. `inhibit` receives true to stop external load
/// and boost before isolation, false to release them after recovery.
/// Leave the input protection line absent if the port owns no such line.
pub struct Connector<'a, P, G: ?Sized, F> {
    /// TCPCI owner.
    pub controller: &'a mut Controller,
    /// Controller for the external protection switch.
    pub outputs: &'a mut G,
    /// Logical input enable, including electrical polarity.
    pub inlet: Option<Line<P>>,
    /// Operating CC policy when released.
    pub normal: Mode,
    /// CC policy for the unloaded unplug probe.
    pub detect: Mode,
    /// External inhibit and verification callback.
    pub inhibit: F,
}
impl<B, P, G, F> Gate<B> for Connector<'_, P, G, F>
where
    B: I2c + ?Sized,
    P: Copy,
    G: Output<B, Pin = P> + ?Sized,
    G::Error: BusError,
    F: AsyncFnMut(&mut B, bool) -> core::result::Result<(), Kind>,
{
    type Error = Error;
    async fn gate<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: GateMode,
    ) -> Result<()> {
        if mode != GateMode::Block && matches!(self.detect, Mode::Open) {
            return Err(Invalid::Detection.into());
        }
        (self.inhibit)(b, true).await.map_err(path)?;
        if let Some(line) = self.inlet {
            line.drive(self.outputs, b, h, false).await.map_err(path)?;
        }
        let c = &mut *self.controller;
        c.stop(b, h).await?;
        // Clear autonomous water detection even while VBUS is still high.
        c.update(b, h, CC_CTRL1, 0x80, 0).await?;
        c.update(b, h, CC_CTRL2, 0x18, 0).await?;
        if mode == GateMode::Block {
            return Ok(());
        }
        c.start(b, h).await?;
        if mode == GateMode::Detect {
            return c.role(b, h, self.detect).await;
        }
        c.role(b, h, self.normal).await?;
        if let Some(line) = self.inlet {
            line.drive(self.outputs, b, h, true).await.map_err(path)?;
        }
        (self.inhibit)(b, false).await.map_err(path)
    }
    async fn plugged<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H) -> Result<bool> {
        let s = self.controller.status(b, h).await?;
        Ok(s.present() || !s.safe0v || s.debug() || s.cc1 != Cc::Open || s.cc2 != Cc::Open)
    }
}
