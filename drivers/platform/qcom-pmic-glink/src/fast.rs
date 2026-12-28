//! PPS and UFCS direct charging through the firmware's charge pump path.
//! `oplus_chg_adsp_ufcs_*`, `oplus_chg_set_pps_config` and
//! `oplus_adsp_pps_mos_ctrl` in `oplus_hal_adsp.c`.
//!
//! The caller chooses the setpoints. Each one is compared with the caller
//! limits and with the adapter's own objects, and the path stays closed
//! only while periodic supervision keeps passing.
use crate::{
    Error, Fault, Invalid, Property, Protection, Result, Trip, Unsupported, Wait,
    events::{code, exact},
    link::{Client, Role},
    wire::{Frame, Header, long, op, owner, word},
};
use charger::{Limits, Point};
use core::time::Duration;
use hw::{Bound, Diag, Instant, Sleep, wait::Paced};
use ipc::Packet;
use usb_pd::{power::Offer as Pdo, status::Pps};

/// Adapter protocol run by the firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protocol {
    /// USB PD programmable supply.
    Pps,
    /// Universal Fast Charging Specification.
    Ufcs,
}
/// One programmable output range of the adapter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Offer {
    /// Lowest voltage.
    pub min_mv: u32,
    /// Highest voltage.
    pub max_mv: u32,
    /// Voltage step from the lowest voltage.
    pub step_mv: u32,
    /// Lowest current.
    pub min_ma: u32,
    /// Highest current.
    pub max_ma: u32,
    /// Current step from the lowest current.
    pub step_ma: u32,
}
impl Offer {
    /// Decode a UFCS output mode. `UFCS_OUTPUT_MODE_*` in `ufcs_msg.h`.
    pub const fn ufcs(v: u64) -> Option<Self> {
        let o = Self {
            step_ma: ((v >> 57 & 7) as u32 + 1) * 10,
            step_mv: ((v >> 56 & 1) as u32 + 1) * 10,
            max_mv: (v >> 40 & 0xffff) as u32 * 10,
            min_mv: (v >> 24 & 0xffff) as u32 * 10,
            max_ma: (v >> 8 & 0xffff) as u32 * 10,
            min_ma: (v & 0xff) as u32 * 10,
        };
        if o.min_mv == 0 || o.min_mv > o.max_mv || o.max_ma == 0 || o.min_ma > o.max_ma {
            return None;
        }
        Some(o)
    }
    /// Decode a PPS object. Other power objects return none.
    pub fn pps(v: u32) -> Option<Self> {
        match Pdo::decode(v).ok()? {
            Pdo::Pps { min, max, ma, .. } => Some(Self {
                min_mv: min,
                max_mv: max,
                step_mv: 20,
                min_ma: 0,
                max_ma: ma,
                step_ma: 50,
            }),
            _ => None,
        }
    }
    /// The adapter can output exactly this setpoint.
    pub const fn allows(&self, mv: u32, ma: u32) -> bool {
        mv >= self.min_mv
            && mv <= self.max_mv
            && ma >= self.min_ma
            && ma <= self.max_ma
            && ma != 0
            && self.step_mv != 0
            && self.step_ma != 0
            && (mv - self.min_mv).is_multiple_of(self.step_mv)
            && (ma - self.min_ma).is_multiple_of(self.step_ma)
    }
}
/// Adapter reading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Output {
    /// Output voltage.
    pub mv: u32,
    /// Output current.
    pub ma: u32,
    /// Hotter of the adapter converter and connector in degrees Celsius,
    /// when the protocol reports them.
    pub temperature: Option<i32>,
}
impl Output {
    /// Decode UFCS source information. `UFCS_SOURCE_INFO_*`. A zero
    /// temperature byte means that sensor is absent.
    pub fn ufcs(v: u64) -> Option<Self> {
        let mv = (v >> 16 & 0xffff) as u32 * 10;
        let sensor = |shift: u32| match (v >> shift & 0xff) as i32 {
            0 => None,
            t => Some(t - 50),
        };
        (mv != 0).then_some(Self {
            mv,
            ma: (v & 0xffff) as u32 * 10,
            temperature: sensor(40).max(sensor(32)),
        })
    }
    /// Decode a PPS status word. Absent readings return none.
    pub fn pps(v: u32) -> Option<Self> {
        let s = Pps(v);
        Some(Self {
            mv: s.mv().filter(|mv| *mv != 0)?,
            ma: s.ma()?,
            temperature: None,
        })
    }
}
/// Limits of one fast charge session. The caller derives them from the
/// cable, connector, pump and battery ratings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FastLimits {
    /// Ceiling for setpoints and for the measured adapter output.
    pub source: Limits,
    /// Measured voltage allowed above the setpoint in mV.
    pub over_mv: u32,
    /// Measured current allowed above the setpoint in mA.
    pub over_ma: u32,
    /// Hottest adapter in degrees Celsius.
    pub source_temperature: i32,
    /// Battery limits.
    pub battery: Protection,
    /// Longest time between two passing checks while charging.
    pub interval: Duration,
}
/// Session progress.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// No protocol active and the path open.
    Idle,
    /// Adapter objects known.
    Offered,
    /// Adapter follows a setpoint with the path open.
    Requested,
    /// Path closed.
    Charging,
    /// The path or protocol state is unknown. Call [`Session::end`].
    Unknown,
}
/// Largest number of adapter objects.
pub const OFFERS: usize = 7;
/// Notifications that end a session, and the only one that stays latched
/// for [`crate::Charger::service`] is the VBUS ADC notice.
const STOPS: [u8; 7] = [
    code::VBUS_ADC,
    code::PD_SOFT_RESET,
    code::SWITCH_ERROR,
    code::UFCS_OPEN,
    code::BATTERY_RESET,
    code::UFCS_EXIT,
    code::HARD_RESET,
];

/// One direct charging session.
#[derive(Debug)]
pub struct Session {
    protocol: Protocol,
    limits: FastLimits,
    phase: Phase,
    offers: [Option<Offer>; OFFERS],
    setpoint: Option<(u32, u32)>,
    checked: Instant,
}
impl Session {
    /// Validate limits. Nothing is sent.
    pub fn new(protocol: Protocol, limits: FastLimits) -> Result<Self> {
        limits.battery.validate()?;
        let s = limits.source;
        if s.max_uv < 1000 || s.max_ua < 1000 || s.max_uw == 0 || limits.interval.is_zero() {
            return Err(Invalid::Limits.into());
        }
        Ok(Self {
            protocol,
            limits,
            phase: Phase::Idle,
            offers: [None; OFFERS],
            setpoint: None,
            checked: Instant::ZERO,
        })
    }
    /// Current phase.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Adapter objects found by [`Self::begin`].
    pub fn offers(&self) -> impl Iterator<Item = Offer> + '_ {
        self.offers.iter().copied().flatten()
    }
    /// Last accepted setpoint in mV and mA.
    pub const fn setpoint(&self) -> Option<(u32, u32)> {
        self.setpoint
    }
    /// Tighten or relax the limits, for example after a temperature range
    /// change. The present setpoint must still fit.
    pub fn set_limits(&mut self, limits: FastLimits) -> Result<()> {
        let next = Self::new(self.protocol, limits)?;
        if let Some((mv, ma)) = self.setpoint
            && !next.permits(mv, ma)
        {
            return Err(Invalid::Setpoint { mv, ma }.into());
        }
        self.limits = limits;
        Ok(())
    }
    fn permits(&self, mv: u32, ma: u32) -> bool {
        match (mv.checked_mul(1000), ma.checked_mul(1000)) {
            (Some(uv), Some(ua)) => self.limits.source.allows(Point { uv, ua }),
            _ => false,
        }
    }
    /// Compare an adapter reading with the ceiling and the setpoint.
    fn judge(&self, o: Output) -> core::result::Result<(), Trip> {
        let l = &self.limits;
        let (mv, ma) = self.setpoint.unwrap_or((0, 0));
        let max_mv = (l.source.max_uv / 1000).min(mv.saturating_add(l.over_mv));
        let max_ma = (l.source.max_ua / 1000).min(ma.saturating_add(l.over_ma));
        if o.mv > max_mv {
            return Err(Trip::SourceVoltage);
        }
        if o.ma > max_ma {
            return Err(Trip::SourceCurrent);
        }
        if o.temperature.is_some_and(|t| t > l.source_temperature) {
            return Err(Trip::SourceTemperature);
        }
        Ok(())
    }
    fn notified<P: Packet + ?Sized, H: Diag + ?Sized>(
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<Option<Trip>> {
        c.poll(h)?;
        Ok(STOPS
            .into_iter()
            .find(|n| c.events().contains(*n))
            .map(Trip::Notified))
    }
    /// Wait for a notification, giving up on unplug or a stop notice.
    async fn await_event<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        c: &mut Client<'_, '_, P>,
        h: &H,
        n: u8,
        what: Wait,
        bound: Bound,
    ) -> Result<()> {
        let mut wait = Paced::start(h, what, bound);
        loop {
            if let Some(trip) = Self::notified(c, h)? {
                return Err(Fault::Tripped(trip).into());
            }
            if c.events().take(n) {
                return wait.ready(Ok(()));
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Battery, plug and notification state. The outer error is a loss of
    /// the channel.
    async fn battery<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<core::result::Result<(), Trip>> {
        if let Some(trip) = Self::notified(c, h)? {
            return Ok(Err(trip));
        }
        match c.get(h, Property::USB_PRESENT).await {
            Ok(1) => (),
            Ok(_) => return Ok(Err(Trip::Unplugged)),
            Err(Error::Gone) => return Err(Error::Gone),
            Err(_) => return Ok(Err(Trip::Telemetry)),
        }
        match c.telemetry(h).await {
            Ok(t) => Ok(self.limits.battery.check(t)),
            Err(Error::Gone) => Err(Error::Gone),
            Err(_) => Ok(Err(Trip::Telemetry)),
        }
    }
    /// Read the adapter output.
    pub async fn output<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<Option<Output>> {
        Ok(match self.protocol {
            Protocol::Pps => Output::pps(c.get(h, Property::PPS_STATUS).await?),
            Protocol::Ufcs => {
                let low = c.get(h, Property::UFCS_SOURCE_LOW).await?;
                let high = c.get(h, Property::UFCS_SOURCE_HIGH).await?;
                Output::ufcs(u64::from(low) | u64::from(high) << 32)
            }
        })
    }
    async fn evaluate<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<core::result::Result<Output, Trip>> {
        if let Err(trip) = self.battery(c, h).await? {
            return Ok(Err(trip));
        }
        let output = match self.output(c, h).await {
            Ok(Some(o)) => o,
            Err(Error::Gone) => return Err(Error::Gone),
            Ok(None) | Err(_) => return Ok(Err(Trip::Source)),
        };
        if let Err(trip) = self.judge(output) {
            return Ok(Err(trip));
        }
        // A notice that arrived during the reads still counts.
        Ok(match Self::notified(c, h)? {
            Some(trip) => Err(trip),
            None => Ok(output),
        })
    }
    /// Open the path and leave the protocol. Every step is attempted.
    async fn shutdown<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<()> {
        self.phase = Phase::Unknown;
        self.setpoint = None;
        self.offers = [None; OFFERS];
        // An unanswered request to close the path could still take effect.
        let unsettled = c.unsettled(Property::PATH);
        let opened = c.put_off(h, Property::PATH, 0).await;
        // Otherwise the switch state decides, whatever the write returned.
        let open = opened != Err(Error::Gone)
            && c.get(h, Property::PATH).await == Ok(0)
            && (opened.is_ok() || !unsettled);
        hw::ignore(h, Wait::Shutdown, opened);
        let left = match self.protocol {
            Protocol::Pps => c.put_off(h, Property::FIXED_PDO, 5000).await,
            Protocol::Ufcs => Self::leave_ufcs(c, h).await,
        };
        if !open || left.is_err() {
            // Remove the input as the last means this channel offers.
            let cut = c.put_off(h, Property::USB_LIMIT, 0).await;
            if cut == Err(Error::Gone) {
                return Err(Error::Gone);
            }
            hw::ignore(h, Wait::Shutdown, cut);
        }
        // linux: oplus_chg_adsp_ufcs_exit_ufcs_mode only logs a failed exit
        hw::ignore(h, Wait::Shutdown, left);
        if !open {
            return Err(Fault::Unconfirmed.into());
        }
        for n in STOPS.into_iter().skip(1) {
            c.events().remove(n);
        }
        self.phase = Phase::Idle;
        Ok(())
    }
    async fn leave_ufcs<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<()> {
        c.put_off(h, Property::UFCS_EXIT, 1).await?;
        let mut wait = Paced::start(h, Wait::Exit, c.timeouts().exit);
        while c.get(h, Property::UFCS_RUNNING).await? != 0 {
            wait.not_yet_unread().await?;
        }
        wait.ready(());
        for n in [code::UFCS_READY, code::UFCS_HANDSHAKE, code::UFCS_OFFERS] {
            c.events().remove(n);
        }
        Ok(())
    }
    /// Stop because of `trip`. Success of the shutdown is still an error
    /// for the caller, who must not continue the session.
    async fn stop<P: Packet + ?Sized, H: Sleep + Diag + ?Sized, T>(
        &mut self,
        c: &mut Client<'_, '_, P>,
        h: &H,
        trip: Trip,
    ) -> Result<T> {
        self.shutdown(c, h).await?;
        Err(Fault::Tripped(trip).into())
    }
    async fn settle<P: Packet + ?Sized, H: Sleep + Diag + ?Sized, T>(
        &mut self,
        c: &mut Client<'_, '_, P>,
        h: &H,
        e: Error,
        otherwise: Trip,
    ) -> Result<T> {
        match e {
            Error::Gone => Err(Error::Gone),
            Error::Device(Fault::Tripped(trip)) => self.stop(c, h, trip).await,
            _ => self.stop(c, h, otherwise).await,
        }
    }
    async fn discover<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<()> {
        // A path left closed by an earlier owner has no supervision.
        if c.get(h, Property::PATH).await? != 0 {
            return Err(Fault::Verify(Property::PATH.id).into());
        }
        if self.protocol == Protocol::Pps {
            let b = c.buffer(h, op::PPS_BUFFER).await?;
            // Words 0 and 1 hold the firmware's own maxima.
            for (i, slot) in self.offers.iter_mut().enumerate() {
                *slot = word(b, i + 2).and_then(Offer::pps);
            }
            return Ok(());
        }
        for n in [
            code::UFCS_READY,
            code::UFCS_HANDSHAKE,
            code::UFCS_OFFERS,
            code::UFCS_EXIT,
        ] {
            c.events().remove(n);
        }
        let t = c.timeouts();
        c.put(h, Property::UFCS_START, 1).await?;
        Self::await_event(c, h, code::UFCS_HANDSHAKE, Wait::Handshake, t.handshake).await?;
        Self::await_event(c, h, code::UFCS_OFFERS, Wait::Offers, t.offers).await?;
        self.offers = c.ufcs_offers(h).await?;
        Ok(())
    }
    /// Check the battery, start the protocol and read the adapter
    /// objects. A failure leaves the protocol and the path stopped.
    pub async fn begin<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<()> {
        c.require(Role::Router)?;
        if self.phase != Phase::Idle {
            return Err(Invalid::Session.into());
        }
        self.phase = Phase::Unknown;
        if let Err(trip) = self.battery(c, h).await? {
            return self.stop(c, h, trip).await;
        }
        if let Err(e) = self.discover(c, h).await {
            return match e {
                Error::Gone => Err(Error::Gone),
                e => {
                    self.shutdown(c, h).await?;
                    Err(e)
                }
            };
        }
        if self.offers().next().is_none() {
            self.shutdown(c, h).await?;
            return Err(Unsupported::Adapter.into());
        }
        self.phase = Phase::Offered;
        Ok(())
    }
    /// Move the adapter to a setpoint after all checks. A setpoint outside
    /// the limits or offers is refused without any message. Every other
    /// failure stops the session.
    pub async fn request<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, '_, P>,
        h: &H,
        mv: u32,
        ma: u32,
    ) -> Result<()> {
        let phase = self.phase;
        if !matches!(phase, Phase::Offered | Phase::Requested | Phase::Charging) {
            return Err(Invalid::Session.into());
        }
        if !self.permits(mv, ma) {
            return Err(Invalid::Setpoint { mv, ma }.into());
        }
        if !self.offers().any(|o| o.allows(mv, ma)) {
            return Err(Invalid::Offer.into());
        }
        self.phase = Phase::Unknown;
        if phase == Phase::Charging && self.late(h) {
            return self.stop(c, h, Trip::Late).await;
        }
        if let Err(trip) = self.battery(c, h).await? {
            return self.stop(c, h, trip).await;
        }
        if let Err(e) = self.program(c, h, mv, ma).await {
            return self.settle(c, h, e, Trip::Command).await;
        }
        self.phase = if phase == Phase::Charging {
            phase
        } else {
            Phase::Requested
        };
        Ok(())
    }
    async fn program<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, '_, P>,
        h: &H,
        mv: u32,
        ma: u32,
    ) -> Result<()> {
        let (volt, current) = match self.protocol {
            Protocol::Pps => (Property::PPS_VOLTAGE, Property::PPS_CURRENT),
            Protocol::Ufcs => {
                let bound = c.timeouts().ready;
                Self::await_event(c, h, code::UFCS_READY, Wait::Ready, bound).await?;
                (Property::UFCS_VOLTAGE, Property::UFCS_CURRENT)
            }
        };
        c.put(h, volt, mv).await?;
        c.put(h, current, ma).await?;
        // While the adapter ramps down the old, higher setpoint is still
        // legitimate. The next check happens after the caller's interval.
        self.setpoint = Some((mv, ma));
        Ok(())
    }
    fn late<H: Sleep + Diag + ?Sized>(&self, h: &H) -> bool {
        h.now().since(self.checked) > self.limits.interval
    }
    /// Close the path after a complete check of battery and adapter.
    pub async fn connect<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<Output> {
        if self.phase != Phase::Requested {
            return Err(Invalid::Session.into());
        }
        self.phase = Phase::Unknown;
        let output = match self.evaluate(c, h).await? {
            Ok(o) => o,
            Err(trip) => return self.stop(c, h, trip).await,
        };
        let closed = match c.put(h, Property::PATH, 1).await {
            Ok(()) => c.get(h, Property::PATH).await,
            Err(e) => Err(e),
        };
        match closed {
            Ok(1) => (),
            Err(Error::Gone) => return Err(Error::Gone),
            _ => return self.stop(c, h, Trip::Command).await,
        }
        self.checked = h.now();
        self.phase = Phase::Charging;
        Ok(output)
    }
    /// Supervise the session. Call it at least once per interval while
    /// charging. Any limit, missing reading, stop notice, unplug or late
    /// call opens the path and ends the protocol.
    pub async fn check<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<Output> {
        if self.phase != Phase::Charging {
            return Err(Invalid::Session.into());
        }
        self.phase = Phase::Unknown;
        if self.late(h) {
            return self.stop(c, h, Trip::Late).await;
        }
        let output = match self.evaluate(c, h).await? {
            Ok(o) => o,
            Err(trip) => return self.stop(c, h, trip).await,
        };
        // The firmware can open the path by itself.
        match c.get(h, Property::PATH).await {
            Ok(1) => (),
            Err(Error::Gone) => return Err(Error::Gone),
            _ => return self.stop(c, h, Trip::Command).await,
        }
        self.checked = h.now();
        self.phase = Phase::Charging;
        Ok(output)
    }
    /// Open the path and end the protocol from any phase, including after
    /// a cancelled call or a new boot of the firmware.
    pub async fn end<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, '_, P>,
        h: &H,
    ) -> Result<()> {
        if self.phase == Phase::Idle {
            return Ok(());
        }
        self.shutdown(c, h).await
    }
}
/// UFCS buffer entries.
const ENTRIES: usize = 16;
impl<P: Packet + ?Sized> Client<'_, '_, P> {
    /// Read the UFCS output modes. A zero entry ends the list.
    async fn ufcs_offers<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
    ) -> Result<[Option<Offer>; OFFERS]> {
        let head = Header::request(owner::BATTERY, op::UFCS_BUFFER);
        let f = Frame::<20>::words(head, &[(ENTRIES * 8) as u32, 0]);
        let bound = self.timeouts().buffer;
        let b = self
            .request(h, f.bytes(), None, Wait::Buffer, bound)
            .await?;
        // The 64-bit array starts at byte 16 of the message.
        let b = &exact(b, 4 + ENTRIES * 8 + 8)?[4..];
        let used = word(b, ENTRIES * 2).map_or(0, |n| n as usize);
        if used == 0 || used > ENTRIES * 8 || word(b, ENTRIES * 2 + 1) != Some(0) {
            return Err(Fault::Response.into());
        }
        let mut out = [None; OFFERS];
        for (i, slot) in out.iter_mut().enumerate() {
            match long(&b[..used], i) {
                None | Some(0) => break,
                Some(v) => *slot = Offer::ufcs(v),
            }
        }
        Ok(out)
    }
}
