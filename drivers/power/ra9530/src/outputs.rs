//! Logical wireless supply controls. linux: p9221_chip.c,
//! p9xxx_gpio_set, p9221_charger.c, p9221_wlc_disable_callback,
//! p9221_irq_det_thread and p9382_set_rtx.
//!
//! Use a [`Bank`] for the lifetime of the external gates. Bind a
//! temporary [`Port`] to a GPIO provider each time the primary charger
//! needs outputs. A shared QI and enable line can be used independently
//! of the I²C client, including while [`crate::supply::Supply`] borrows
//! that client. The separate EPT path and BPP adjustment require it.
//!
//! Service both edges of the physical detection line and every deadline
//! reported by [`Bank::next`] with [`Port::detect`]. Held presence is
//! for notifications only. Never use it as permission to draw current.
//! If an operation is interrupted, restore the physical supply controls
//! with [`Port::isolate`] before restarting.
use crate::{
    Capacitors, Controller, Error, Fault, Invalid, Mode, Reason, Result, State, Transmitter,
    Unsupported,
    regs::{STATUS, VOUT_ON},
};
use core::time::Duration;
use gpio::{Input, Line, Output};
use hw::{Diag, Instant, Kind, Sleep, error::BusError, time::ms, wait::delay};
use i2c::I2c;

/// Implemented p9xxx GPIO offsets. The P9412 divider does not exist
/// on this part.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Pin {
    /// Permit or terminate wireless reception.
    Receiver = 1,
    /// Select the higher baseline receiver voltage for OTG.
    Baseline = 3,
    /// External direct-charge switch.
    Direct = 4,
    /// Keep the pad presence detector alive during a charging hold.
    Hold = 5,
    /// Upstream reverse supply is ready.
    TxReady = 6,
    /// Upstream reverse supply is allowed.
    TxAvailable = 7,
    /// Physical WLC power enable.
    Bus = 15,
}
impl Pin {
    /// Translate an offset in the wireless logical GPIO bank.
    pub fn decode(index: u8) -> Result<Self> {
        Ok(match index {
            1 => Self::Receiver,
            3 => Self::Baseline,
            4 => Self::Direct,
            5 => Self::Hold,
            6 => Self::TxReady,
            7 => Self::TxAvailable,
            15 => Self::Bus,
            _ => return Err(Unsupported::Pin(index).into()),
        })
    }
}
/// Handshake with the boost provider. Stop reverse power on loss of
/// readiness and only retry after the host has restored the rail.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rail {
    /// Boost unavailable.
    Unavailable,
    /// Permission received, waiting for enable completion.
    Waiting,
    /// Boost switched on.
    Ready,
    /// Supply interruption while transmitting.
    Retry,
}
/// Independent QI enable control. When QI and WLC enable share a pin,
/// specify [`Control::Shared`] and supply that line just once.
#[derive(Clone, Copy, Debug)]
pub enum Control<P> {
    /// Control receive power with the hardware enable.
    Shared,
    /// Request termination over the command port, then disable QI.
    Separate {
        /// Dedicated QI enable.
        qi: Line<P>,
        /// End-of-transfer reason.
        reason: Reason,
        /// Modulation capacitors for receiving power again.
        normal: Capacitors,
    },
}
/// Physical pad presence hold.
#[derive(Clone, Copy, Debug)]
pub struct Hold<P> {
    /// Detection LDO.
    pub ldo: Line<P>,
    /// Logical high means the pad is present.
    pub detect: Line<P>,
}
/// Baseline output levels qualified for the current power path.
#[derive(Clone, Copy, Debug)]
pub struct Baseline {
    /// Normal output in millivolts.
    pub normal_mv: u16,
    /// OTG output in millivolts.
    pub boost_mv: u16,
}
/// Detector and reverse supply timing.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// Detection grace after powering the LDO.
    pub ready: Duration,
    /// Maximum held presence after releasing the inhibit.
    pub release: Duration,
    /// Debounce time on pad insertion.
    pub present: Duration,
    /// Debounce time on pad removal.
    pub absent: Duration,
    /// Supply stabilization before reverse mode.
    pub boost: Duration,
}
impl Timeouts {
    /// linux: DET_READY_DEBOUNCE_MS, stop_online_spoof_work,
    /// p9221_irq_det_thread and p9382_set_rtx.
    pub const LINUX: Self = Self {
        ready: ms(3000),
        release: ms(2000),
        present: Duration::ZERO,
        absent: Duration::ZERO,
        boost: ms(10),
    };
}
/// Connections supplied by the host. All pins are distinct.
#[derive(Clone, Copy, Debug)]
pub struct Config<P> {
    /// Chip power or shared chip and QI enable.
    pub enable: Line<P>,
    /// WLC termination method.
    pub control: Control<P>,
    /// Optional DC path.
    pub direct: Option<Line<P>>,
    /// Optional presence retention circuit.
    pub hold: Option<Hold<P>>,
    /// Optional OTG adjustment.
    pub baseline: Option<Baseline>,
    /// Upstream supply sends ready and available notifications.
    pub handshake: bool,
    /// Electrical and presence deadlines.
    pub timeouts: Timeouts,
}
impl<P: Copy + Eq> Config<P> {
    fn validate(self) -> Result<()> {
        let qi = match self.control {
            Control::Shared => None,
            Control::Separate { qi, reason, .. } => {
                if matches!(reason, Reason::Baseline | Reason::Restart) {
                    return Err(Invalid::Lines.into());
                }
                Some(qi)
            }
        };
        let pins = [
            Some(self.enable),
            qi,
            self.direct,
            self.hold.map(|v| v.ldo),
            self.hold.map(|v| v.detect),
        ];
        for (index, line) in pins.iter().enumerate() {
            if line.is_some_and(|p| pins[..index].iter().flatten().any(|v| v.pin == p.pin)) {
                return Err(Invalid::Lines.into());
            }
        }
        if self.baseline.is_some_and(|v| {
            v.normal_mv < 3520
                || v.normal_mv >= v.boost_mv
                || v.boost_mv >= 13_000
                || !v.normal_mv.is_multiple_of(10)
                || !v.boost_mv.is_multiple_of(10)
        }) {
            return Err(Invalid::Limits.into());
        }
        Ok(())
    }
}
#[derive(Clone, Copy, Debug)]
struct Presence {
    present: bool,
    pending: Option<(bool, Instant)>,
    expiry: Option<Instant>,
}
impl Presence {
    fn next(self) -> Option<Instant> {
        self.pending
            .map(|(_, t)| t)
            .into_iter()
            .chain(self.expiry)
            .min()
    }
    fn sample(&mut self, now: Instant, detected: bool, t: Timeouts) -> bool {
        if self.expiry.is_some_and(|end| now >= end) {
            return false;
        }
        if detected == self.present {
            self.pending = None;
        } else {
            if self.pending.is_none_or(|(value, _)| value != detected) {
                let debounce = if detected { t.present } else { t.absent };
                self.pending = Some((detected, now + debounce));
            }
            if self.pending.is_some_and(|(_, end)| now >= end) {
                self.present = detected;
                self.pending = None;
            }
        }
        self.present
    }
}
/// State of the logical wireless outputs and pad hold.
pub struct Bank<P> {
    config: Config<P>,
    online: bool,
    presence: Option<Presence>,
    rail: Rail,
    enabled: Option<bool>,
    transmitting: bool,
}
impl<P: Copy + Eq> Bank<P> {
    /// Check mappings. Handoff of physical gate levels is explicit.
    pub fn new(config: Config<P>) -> Result<Self> {
        config.validate()?;
        Ok(Self {
            config,
            online: false,
            presence: None,
            enabled: None,
            transmitting: false,
            rail: if config.handshake {
                Rail::Unavailable
            } else {
                Rail::Ready
            },
        })
    }
    /// Record the actual DC input status, separately from held presence.
    /// Fresh power after a release cancels the grace period.
    pub fn online(&mut self, online: bool) {
        self.online = online;
        if online && self.presence.is_some_and(|p| p.expiry.is_some()) {
            self.presence = None;
        }
    }
    /// Attachment for host notifications.
    pub const fn reported_online(&self) -> bool {
        self.online || self.presence.is_some()
    }
    /// Held attachment with the charger potentially disconnected.
    pub const fn held(&self) -> bool {
        self.presence.is_some()
    }
    /// Service contact detection at this deadline or on an earlier edge.
    pub fn next(&self) -> Option<Instant> {
        self.presence.and_then(Presence::next)
    }
    /// Upstream reverse-power state.
    pub const fn rail(&self) -> Rail {
        self.rail
    }
    /// Borrow the physical controls. The I²C client is optional for
    /// externally switched receivers using a shared enable line.
    pub fn port<'a, G: ?Sized>(
        &'a mut self,
        pins: &'a mut G,
        radio: Option<&'a mut Controller>,
    ) -> Port<'a, P, G> {
        Port {
            bank: self,
            pins,
            radio,
        }
    }
    /// Acknowledge a readiness loss only after stopping the transmitter.
    /// The next ready edge is required to restart.
    pub fn restart_handshake(&mut self) -> Result<()> {
        if self.transmitting || !self.config.handshake {
            return Err(Invalid::State.into());
        }
        self.rail = Rail::Unavailable;
        Ok(())
    }
    /// Start after the primary controller has confirmed the power path
    /// and raised both reverse notifications. For a controller without
    /// a handshake, the host has to verify the rail independently.
    pub async fn transmit<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        c: &mut Controller,
        tx: Transmitter,
    ) -> Result<()> {
        if self.transmitting
            || self.online
            || self.held()
            || self.rail != Rail::Ready
            || self.enabled != Some(true)
        {
            return Err(Fault::Reverse.into());
        }
        if c.state() != State::Ready || c.mode(b, h).await? != Mode::Idle {
            return Err(Invalid::State.into());
        }
        self.transmitting = true;
        delay(h, self.config.timeouts.boost).await;
        c.transmit(b, h, tx).await
    }
    /// Verify the upstream rail, current mode and live protection flags
    /// without consuming the interrupt snapshot.
    pub async fn check_tx<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        c: &Controller,
    ) -> Result<()> {
        if !self.transmitting
            || self.rail != Rail::Ready
            || self.enabled != Some(true)
            || self.online
            || c.state() != State::Transmitting
        {
            return Err(Fault::Reverse.into());
        }
        let faults = c.pending(b, h).await?.faults();
        if faults != 0 {
            return Err(Fault::Protection(faults).into());
        }
        if c.mode(b, h).await? != Mode::Transmit {
            return Err(Fault::Lost.into());
        }
        Ok(())
    }
    /// Disable the transmitter before withdrawing its upstream supply.
    /// Also required after an interrupted start.
    pub async fn stop_tx<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        c: &mut Controller,
    ) -> Result<()> {
        if self.transmitting {
            c.stop(b, h).await?;
            self.transmitting = false;
        }
        Ok(())
    }
}
impl Controller {
    /// Request soft input-current control on the primary charger for
    /// a near-full baseline receiver. Supply the host's charge-stage
    /// decision and the live DC signal. Drive false before switching
    /// profiles or stopping. linux: p9221_wcin_inlim.
    pub async fn input_limiter<B: ?Sized, H: Sleep + Diag + ?Sized, G: Output<B> + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        output: &mut G,
        pin: Line<G::Pin>,
        online: bool,
        near_full: bool,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        let enable = online
            && near_full
            && self.state == State::Receiving
            && self.profile == Some(Mode::Basic);
        pin.drive(output, b, h, enable).await.map_err(fault)
    }
}
fn fault(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Pin(k).into(),
    }
}
/// Bus-backed GPIO provider for charger power routing.
pub struct Port<'a, P, G: ?Sized> {
    bank: &'a mut Bank<P>,
    pins: &'a mut G,
    radio: Option<&'a mut Controller>,
}
impl<P: Copy + Eq, G: ?Sized> Port<'_, P, G> {
    fn client(&mut self) -> Result<&mut Controller> {
        self.radio.as_deref_mut().ok_or(Invalid::State.into())
    }
    /// Inspect the notification state while the physical pins are borrowed.
    pub const fn bank(&self) -> &Bank<P> {
        self.bank
    }
    /// Sample a contact edge or an expired alarm. A stable removal
    /// releases the detector LDO and cancels held presence.
    pub async fn detect<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<bool>
    where
        G: Input<B, Pin = P> + Output<B, Pin = P>,
        <G as Input<B>>::Error: BusError,
        <G as Output<B>>::Error: BusError,
    {
        let Some(mut presence) = self.bank.presence else {
            return Ok(false);
        };
        let hold = self
            .bank
            .config
            .hold
            .ok_or(Unsupported::Pin(Pin::Hold as u8))?;
        let state = hold.detect.sense(self.pins, b, h).await.map_err(fault)?;
        let keep = presence.sample(h.now(), state, self.bank.config.timeouts);
        if keep {
            self.bank.presence = Some(presence);
        } else {
            hold.ldo
                .drive(self.pins, b, h, false)
                .await
                .map_err(fault)?;
            self.bank.presence = None;
        }
        Ok(keep)
    }
    async fn hold<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        high: bool,
    ) -> Result<()>
    where
        G: Input<B, Pin = P> + Output<B, Pin = P>,
        <G as Input<B>>::Error: BusError,
        <G as Output<B>>::Error: BusError,
    {
        let hold = self
            .bank
            .config
            .hold
            .ok_or(Unsupported::Pin(Pin::Hold as u8))?;
        let t = self.bank.config.timeouts;
        if high {
            if self.bank.transmitting || !self.bank.reported_online() {
                return Err(Invalid::State.into());
            }
            if self.bank.presence.is_some_and(|p| p.expiry.is_none()) {
                return Ok(());
            }
            hold.ldo.drive(self.pins, b, h, true).await.map_err(fault)?;
            let present = hold.detect.sense(self.pins, b, h).await.map_err(fault)?;
            self.bank.presence = Some(Presence {
                present: true,
                pending: (!present).then_some((false, h.now() + t.ready)),
                expiry: None,
            });
        } else {
            hold.ldo
                .drive(self.pins, b, h, false)
                .await
                .map_err(fault)?;
            if let Some(presence) = &mut self.bank.presence {
                presence.expiry.get_or_insert(h.now() + t.release);
            }
        }
        Ok(())
    }
    async fn baseline<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        high: bool,
    ) -> Result<()> {
        let cfg = self
            .bank
            .config
            .baseline
            .ok_or(Unsupported::Pin(Pin::Baseline as u8))?;
        let c = self.client()?;
        if c.profile != Some(Mode::Basic) {
            return Err(Invalid::State.into());
        }
        let (mv, ma) = c.settings(b, h).await?;
        if mv > cfg.boost_mv {
            return Err(Invalid::Limits.into());
        }
        c.output(b, h, if high { cfg.boost_mv } else { cfg.normal_mv }, ma)
            .await
    }
    async fn receiver<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        high: bool,
    ) -> Result<()>
    where
        G: Output<B, Pin = P>,
        G::Error: BusError,
    {
        match self.bank.config.control {
            Control::Shared => self.power(b, h, high).await,
            Control::Separate { qi, reason, normal } => {
                if high {
                    self.client()?.rx()?;
                    qi.drive(self.pins, b, h, true).await.map_err(fault)?;
                    self.client()?.capacitors(b, h, normal).await
                } else {
                    if self.bank.online {
                        let c = self.client()?;
                        c.end_power(b, h, reason).await?;
                        c.capacitors(b, h, Capacitors::Off).await?;
                    }
                    qi.drive(self.pins, b, h, false).await.map_err(fault)?;
                    if self.bank.online && self.client()?.word(b, h, STATUS).await? & VOUT_ON != 0 {
                        return Err(Fault::Powered.into());
                    }
                    Ok(())
                }
            }
        }
    }
    async fn power<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        high: bool,
    ) -> Result<()>
    where
        G: Output<B, Pin = P>,
        G::Error: BusError,
    {
        self.bank.enabled = None;
        self.bank
            .config
            .enable
            .drive(self.pins, b, h, high)
            .await
            .map_err(fault)?;
        self.bank.enabled = Some(high);
        Ok(())
    }
    /// Remove the direct path, detector and receiver supply after
    /// shutdown or a failed operation. Repeat on a bus or pin failure.
    pub async fn isolate<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G: Output<B, Pin = P>,
        G::Error: BusError,
    {
        self.bank.enabled = None;
        let cfg = self.bank.config;
        let qi = match cfg.control {
            Control::Shared => None,
            Control::Separate { qi, .. } => Some(qi),
        };
        let mut result = Ok(());
        for line in [cfg.direct, cfg.hold.map(|p| p.ldo), qi, Some(cfg.enable)]
            .into_iter()
            .flatten()
        {
            let r = line.drive(self.pins, b, h, false).await.map_err(fault);
            if r == Err(Error::Gone) {
                return r;
            }
            result = result.and(r);
        }
        result?;
        self.bank.presence = None;
        self.bank.enabled = Some(false);
        self.bank.transmitting = false;
        if cfg.handshake {
            self.bank.rail = Rail::Unavailable;
        }
        Ok(())
    }
}
impl<B: I2c + ?Sized, P: Copy + Eq, G: ?Sized> Output<B> for Port<'_, P, G>
where
    G: Input<B, Pin = P> + Output<B, Pin = P>,
    <G as Input<B>>::Error: BusError,
    <G as Output<B>>::Error: BusError,
{
    type Pin = Pin;
    type Error = Error;
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pin: Pin,
        high: bool,
    ) -> Result<()> {
        let cfg = self.bank.config;
        match pin {
            Pin::Receiver => self.receiver(b, h, high).await,
            Pin::Bus => self.power(b, h, high).await,
            Pin::Hold => self.hold(b, h, high).await,
            Pin::Baseline => self.baseline(b, h, high).await,
            Pin::Direct => {
                let line = cfg.direct.ok_or(Unsupported::Pin(pin as u8))?;
                line.drive(self.pins, b, h, high).await.map_err(fault)
            }
            Pin::TxAvailable | Pin::TxReady => {
                if !cfg.handshake {
                    return Err(Unsupported::Pin(pin as u8).into());
                }
                self.bank.rail = signal(
                    self.bank.rail,
                    pin == Pin::TxReady,
                    high,
                    self.bank.transmitting,
                )?;
                Ok(())
            }
        }
    }
}
pub(crate) fn signal(before: Rail, ready: bool, high: bool, active: bool) -> Result<Rail> {
    match (ready, high, before) {
        (false, false, _) => Ok(Rail::Unavailable),
        (true, true, Rail::Unavailable | Rail::Retry) => Err(Fault::Reverse.into()),
        (true, true, _) => Ok(Rail::Ready),
        (true, false, Rail::Ready) if active => Ok(Rail::Retry),
        (false, true, Rail::Unavailable) | (true, false, Rail::Ready) => Ok(Rail::Waiting),
        (false, true, _) | (true, false, _) => Ok(before),
    }
}

impl<B: I2c + ?Sized, P: Copy + Eq, G: ?Sized> Input<B> for Port<'_, P, G>
where
    G: Input<B, Pin = P>,
    G::Error: BusError,
{
    type Pin = Pin;
    type Error = Error;
    async fn sense<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pin: Pin,
    ) -> Result<bool> {
        let cfg = self.bank.config;
        let missing = Unsupported::Pin(pin as u8);
        let line = match pin {
            Pin::Receiver => match cfg.control {
                Control::Shared => cfg.enable,
                Control::Separate { qi, .. } => qi,
            },
            Pin::Bus => cfg.enable,
            Pin::Hold => cfg.hold.ok_or(missing)?.ldo,
            Pin::Direct => cfg.direct.ok_or(missing)?,
            Pin::Baseline => {
                let settings = cfg.baseline.ok_or(missing)?;
                let c = self.client()?;
                if c.profile != Some(Mode::Basic) {
                    return Err(Invalid::State.into());
                }
                let (mv, _) = c.settings(b, h).await?;
                if mv != settings.boost_mv && mv != settings.normal_mv {
                    return Err(Fault::Lost.into());
                }
                return Ok(mv == settings.boost_mv);
            }
            Pin::TxAvailable | Pin::TxReady => {
                if !cfg.handshake {
                    return Err(missing.into());
                }
                return Ok(if pin == Pin::TxReady {
                    self.bank.rail == Rail::Ready
                } else {
                    self.bank.rail != Rail::Unavailable
                });
            }
        };
        line.sense(self.pins, b, h).await.map_err(fault)
    }
}
