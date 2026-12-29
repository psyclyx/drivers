//! Independent QMI transaction and temperature report completion.
//!
//! linux: qmi_sensors.c qmi_ts_request, qmi_ts_ind_cb,
//! qmi_sensors_v2.c verify_sensor_and_register and qmi_cooling.c qmi_tmd_send_state_request.
use crate::{
    Action, Cause, Command, Config, Device, Error, Fault, Invalid, Levels, Name, Notice, Reading,
    Result, Service, State, Wait,
    device::decode,
    error::{DEVICE, INVENTORY, STATE, STORAGE, TEMPERATURE, channel, frame},
};
use hw::{Diag, Sleep, lifecycle::enter, wait::Paced};
use ipc::{
    Packet,
    qmi::{Channel, Step},
};
use qmi::{
    Kind, Message, Status,
    thermal::{self, cooling, sensor},
};
/// Completed command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Number of discovered devices.
    List(usize),
    /// Current reading.
    Temperature(Reading),
    /// Thresholds accepted.
    Trips,
    /// Updated cooling state.
    Cooling(Levels),
}

/// One dispatcher action.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// No packet available.
    Idle,
    /// A packet moved without completing a request.
    Progress,
    /// A command completed.
    Complete(Outcome),
}

#[derive(Clone, Copy)]
struct Pending {
    command: Command,
    sequence: u32,
    published: bool,
    accepted: bool,
    sample: Option<Reading>,
    changed: bool,
}
impl Pending {
    const fn new(command: Command, sequence: u32) -> Self {
        Self {
            command,
            sequence,
            published: false,
            accepted: false,
            sample: None,
            changed: false,
        }
    }
}
pub(crate) fn matches_read(
    request: Command,
    sequence: u32,
    index: usize,
    echo: Option<u32>,
    unnumbered: bool,
) -> bool {
    request == Command::Read(index) && echo.map_or(unnumbered, |s| s == sequence)
}
fn accept(status: Status) -> Result<()> {
    if status.is_ok() {
        Ok(())
    } else {
        Err(Error::Device(Fault::Status(status)))
    }
}
/// Append what is on one list to the devices before it.
fn install(
    devices: &mut [Device],
    mut count: usize,
    list: &thermal::Inventory<'_>,
) -> Result<usize> {
    accept(list.status)?;
    if !list.present {
        return Err(INVENTORY);
    }
    for item in list.devices() {
        if count == devices.len() {
            return Err(STORAGE);
        }
        if devices[..count].iter().any(|d| d.name.matches(item.name)) {
            return Err(INVENTORY);
        }
        devices[count] = Device::new(Name::new(item.name)?, item.maximum);
        count += 1;
    }
    Ok(count)
}
fn temperature(
    devices: &mut [Device],
    pending: Option<&mut Pending>,
    report: sensor::Report<'_>,
    unnumbered: bool,
    v2: bool,
) -> Result<Option<Notice>> {
    let Some(index) = devices.iter().position(|d| d.name.matches(report.name)) else {
        return Ok(None);
    };
    let matched = pending.filter(|p| {
        p.published
            && p.sample.is_none()
            && report.cause == Cause::Current
            && matches_read(p.command, p.sequence, index, report.sequence, unnumbered)
    });
    if report.cause == Cause::Current && report.sequence.is_some() && matched.is_none() {
        return Ok(None);
    }
    let raw = report.temperature.ok_or(TEMPERATURE)?;
    let sample = Reading {
        milli_celsius: if v2 { raw.cast_signed() } else { decode(raw)? },
        cause: report.cause,
        sequence: report.sequence,
    };
    let t = devices[index].thermal.as_mut().ok_or(INVENTORY)?;
    t.reading = Some(sample);
    if let Some(p) = matched {
        p.sample = Some(sample);
    }
    let trip = if report.cause != Cause::Current || report.sequence.is_some() {
        t.limits.trip(sample.milli_celsius)
    } else {
        None
    };
    Ok(Some(Notice::Temperature(index, sample, trip)))
}
fn mitigation(
    devices: &mut [Device],
    pending: Option<&mut Pending>,
    report: cooling::Report<'_>,
) -> Result<Option<Notice>> {
    let Some(index) = devices.iter().position(|d| d.name.matches(report.name)) else {
        return Ok(None);
    };
    let c = devices[index].cooling.as_mut().ok_or(INVENTORY)?;
    c.current = Some(c.check(report.current)?);
    if let Some(p) =
        pending.filter(|p| p.published && p.command == Command::Cool(index, Action::Get))
    {
        p.changed = true;
    }
    Ok(Some(Notice::Cooling(index, report.current)))
}
fn response(
    c: &mut Levels,
    action: Action,
    reply: cooling::Response,
    changed: bool,
) -> Result<Outcome> {
    accept(reply.status)?;
    match action {
        Action::Set(level) => {
            c.vote = Some(level);
            c.requested = Some(level);
        }
        Action::Get => {
            let current = reply.current.map(|v| c.check(v)).transpose()?;
            let requested = reply.requested.map(|v| c.check(v)).transpose()?;
            if !changed && current.is_some() {
                c.current = current;
            }
            if requested.is_some() {
                c.requested = requested;
            }
        }
        Action::Subscribe(on) => c.subscribed = on,
    }
    Ok(Outcome::Cooling(*c))
}
/// One TS or TMD endpoint. Use a separate controller for each instance.
#[must_use]
pub struct Controller<'a, R> {
    link: Channel<[u8; sensor::MAX_REQUEST], R>,
    service: Service,
    config: Config,
    devices: &'a mut [Device],
    count: usize,
    /// Pages of the inventory of version two, and the next one. The number
    /// of sensors comes before the first.
    pages: Option<(u32, u32)>,
    pending: Option<Pending>,
    sequence: u32,
    state: State,
}
impl<'a, R: AsMut<[u8]>> Controller<'a, R> {
    /// Reserve receive and device storage. The receive array or mutable
    /// slice must hold a full [`Service::receive`] packet.
    pub fn new(
        service: Service,
        mut rx: R,
        devices: &'a mut [Device],
        config: Config,
    ) -> Result<Self> {
        if rx.as_mut().len() < service.receive() || devices.is_empty() {
            return Err(STORAGE);
        }
        Ok(Self {
            link: Channel::new([0; sensor::MAX_REQUEST], rx).map_err(channel)?,
            service,
            config,
            devices,
            count: 0,
            pages: None,
            pending: None,
            sequence: 0,
            state: State::Attached,
        })
    }
    /// Connection lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Bound service.
    pub const fn service(&self) -> Service {
        self.service
    }
    /// Pending command, including while awaiting a sensor indication.
    pub fn pending(&self) -> Option<Command> {
        self.pending.map(|v| v.command)
    }
    /// Last published inventory. After loss use it only for diagnosis
    /// and to save local profiles before disconnecting.
    pub fn devices(&self) -> &[Device] {
        &self.devices[..self.count]
    }
    /// Confirm the transport boot before consulting cached readings or
    /// cooling levels. Same-boot service withdrawal requires [`Self::lost`].
    pub fn checked(
        &mut self,
        p: &(impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
    ) -> Result<&[Device]> {
        if self.state != State::Online {
            return Err(STATE);
        }
        if let Err(e) = self.link.verify_transport(p.generation(), h) {
            self.lost(h);
            return Err(channel(e));
        }
        Ok(self.devices())
    }
    /// Publication phase of a command interrupted by transport or service
    /// loss. An accepted temperature request awaiting an indication has
    /// already completed its QMI transaction. See [`Self::awaiting_sample`].
    pub const fn interruption(&self) -> Option<ipc::qmi::Interrupted> {
        self.link.interruption()
    }
    /// Sequence number of a current-temperature read whose request
    /// succeeded but whose sample has not yet arrived.
    pub fn awaiting_sample(&self) -> Option<u32> {
        self.pending
            .filter(|p| p.accepted && p.sample.is_none())
            .map(|p| p.sequence)
    }
    /// Lookup a remote identifier ignoring ASCII case.
    pub fn find(&self, name: &[u8]) -> Option<usize> {
        self.devices().iter().position(|d| d.name.matches(name))
    }
    fn device(&self, i: usize) -> Result<Device> {
        self.devices().get(i).copied().ok_or(DEVICE)
    }
    /// Encode a command. Read requests allocate a new sequence number
    /// independent of the QMI transaction ID.
    pub fn begin(&mut self, h: &(impl Diag + ?Sized), command: Command) -> Result<()> {
        let allowed = if command == Command::List {
            matches!(self.state, State::Attached | State::Stopped)
        } else {
            self.state == State::Online
        };
        if !allowed || self.pending.is_some() {
            return Err(STATE);
        }
        match command {
            Command::List => {
                self.count = 0;
                self.pages = None;
                if self.v2() {
                    self.link.begin(h, sensor::v2::count)
                } else {
                    self.link.begin(h, Service::list)
                }
                .map_err(channel)?;
                enter(h, &mut self.state, State::Attached);
            }
            Command::Read(i) => {
                let d = self.device(i)?;
                d.thermal.ok_or(DEVICE)?;
                self.sequence = self.sequence.wrapping_add(1);
                let req = sensor::Registration {
                    name: d.name.bytes(),
                    current: true,
                    low: None,
                    high: None,
                    sequence: Some(self.sequence),
                };
                self.register(h, req)?;
            }
            Command::Trip(i, limits) => {
                let d = self.device(i)?;
                d.thermal.ok_or(DEVICE)?;
                let req = limits.registration(d.name.bytes(), self.v2())?;
                self.register(h, req)?;
            }
            Command::Cool(i, action) => {
                let d = self.device(i)?;
                let c = d.cooling.ok_or(DEVICE)?;
                if matches!(action,Action::Set(value) if value>c.maximum) {
                    return Err(Error::Invalid(Invalid::Level));
                }
                let req = cooling::Request {
                    name: d.name.bytes(),
                    action,
                };
                self.link
                    .begin(h, |b, t| req.write(b, t))
                    .map_err(channel)?;
            }
        }
        self.pending = Some(Pending::new(command, self.sequence));
        Ok(())
    }
    fn v2(&self) -> bool {
        self.service == Service::SensorV2
    }
    fn register(&mut self, h: &(impl Diag + ?Sized), req: sensor::Registration<'_>) -> Result<()> {
        let v2 = self.v2();
        self.link
            .begin(h, |b, t| {
                if v2 {
                    req.write_v2(b, t)
                } else {
                    req.write(b, t)
                }
            })
            .map_err(channel)?;
        Ok(())
    }
    /// Version two gives the number of sensors, then so many pages. Ask for
    /// the next, or say that all are in.
    fn page(&mut self, h: &(impl Diag + ?Sized)) -> Result<bool> {
        let (next, pages) = self.pages.unwrap_or((0, 0));
        if next >= pages {
            return Ok(true);
        }
        self.pages = Some((next + 1, pages));
        self.link
            .begin(h, |b, t| sensor::v2::list(b, t, next))
            .map_err(channel)?;
        Ok(false)
    }
    fn reply(&mut self, h: &(impl Diag + ?Sized)) -> Result<Event> {
        let p = self.pending.as_mut().ok_or(STATE)?;
        let msg = self.link.complete(h).map_err(channel)?;
        let result = match p.command {
            Command::List => {
                if self.service == Service::SensorV2 && self.pages.is_none() {
                    let (status, total) = sensor::v2::total(msg).map_err(frame)?;
                    accept(status)?;
                    if total as usize > self.devices.len() {
                        return Err(STORAGE);
                    }
                    self.pages = Some((0, total.div_ceil(sensor::v2::PAGE as u32)));
                } else {
                    let list = self.service.parse(msg).map_err(frame)?;
                    self.count = install(self.devices, self.count, &list)?;
                }
                if !self.page(h)? {
                    return Ok(Event::Progress);
                }
                enter(h, &mut self.state, State::Online);
                Outcome::List(self.count)
            }
            Command::Read(_) => {
                accept(sensor::status(msg).map_err(frame)?)?;
                p.accepted = true;
                let Some(reading) = p.sample else {
                    return Ok(Event::Progress);
                };
                Outcome::Temperature(reading)
            }
            Command::Trip(i, limits) => {
                accept(sensor::status(msg).map_err(frame)?)?;
                self.devices[i].thermal.as_mut().ok_or(INVENTORY)?.limits = limits;
                Outcome::Trips
            }
            Command::Cool(i, action) => response(
                self.devices[i].cooling.as_mut().ok_or(INVENTORY)?,
                action,
                cooling::Response::parse(msg).map_err(frame)?,
                p.changed,
            )?,
        };
        self.pending = None;
        Ok(Event::Complete(result))
    }
    fn receive(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
        handle: &mut impl FnMut(Notice),
    ) -> Result<Event> {
        let mut update = Ok(None);
        let devices = &mut self.devices[..self.count];
        let step = self
            .link
            .step(p, h, &mut |msg: Message<'_>| {
                if msg.header.kind != Kind::Indication {
                    return;
                }
                update = match (self.service, msg.header.id) {
                    (Service::Sensor, sensor::REPORT) | (Service::SensorV2, sensor::v2::REPORT) => {
                        let v2 = self.service == Service::SensorV2;
                        let unnumbered = self.config.unnumbered;
                        sensor::Report::parse(msg).map_err(frame).and_then(|r| {
                            temperature(devices, self.pending.as_mut(), r, unnumbered, v2)
                        })
                    }
                    (Service::Cooling, cooling::REPORT) => cooling::Report::parse(msg)
                        .map_err(frame)
                        .and_then(|r| mitigation(devices, self.pending.as_mut(), r)),
                    _ => Ok(None),
                };
            })
            .map_err(channel)?;
        match step {
            Step::Idle | Step::Blocked => Ok(Event::Idle),
            Step::Sent => {
                self.pending.as_mut().ok_or(STATE)?.published = true;
                Ok(Event::Progress)
            }
            Step::Notice => {
                if let Some(notice) = update? {
                    handle(notice);
                }
                if let Some(sample) = self.pending.filter(|v| v.accepted).and_then(|v| v.sample) {
                    self.pending = None;
                    return Ok(Event::Complete(Outcome::Temperature(sample)));
                }
                Ok(Event::Progress)
            }
            Step::Reply => self.reply(h),
        }
    }
    /// Publish once or process a single receive. Dispatch asynchronous
    /// reports even when no operation is pending. A service rejection
    /// leaves the previous acknowledged settings unchanged.
    pub fn step(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
        handle: &mut impl FnMut(Notice),
    ) -> Result<Event> {
        if self.state != State::Online && !(self.state == State::Attached && self.pending.is_some())
        {
            return Err(STATE);
        }
        let result = self.receive(p, h, handle);
        match result {
            Err(Error::Device(Fault::Status(_))) => self.pending = None,
            Err(_) => self.lost(h),
            Ok(_) => {}
        }
        result
    }
    /// Finish a command, retaining it for resumption on timeout.
    pub async fn finish(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        handle: &mut impl FnMut(Notice),
    ) -> Result<Outcome> {
        if self.pending.is_none() {
            return Err(STATE);
        }
        let mut wait = Paced::start(h, Wait::Exchange, self.config.timeout);
        let mut pages = self.pages;
        loop {
            let event = self.step(p, h, handle)?;
            if self.pages != pages {
                // Each part of a list is an exchange of its own.
                pages = self.pages;
                wait = Paced::start(h, Wait::Exchange, self.config.timeout);
            }
            match event {
                Event::Complete(v) => return wait.ready(Ok(v)),
                Event::Idle | Event::Progress => wait.not_yet_unread().await?,
            }
        }
    }
    /// Submit and finish one thermal operation.
    pub async fn execute(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        command: Command,
        handle: &mut impl FnMut(Notice),
    ) -> Result<Outcome> {
        // begin checks the inventory and level limits of this endpoint.
        if self.state == State::Online {
            self.checked(p, h)?;
        }
        self.begin(h, command)?;
        self.finish(p, h, handle).await
    }
    /// Enumerate devices on a fresh endpoint.
    pub async fn start(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<usize> {
        self.begin(h, Command::List)?;
        self.finish(p, h, &mut |_| {}).await?;
        Ok(self.count)
    }
    fn next_release(&self) -> Option<Command> {
        self.devices()
            .iter()
            .enumerate()
            .find_map(|(i, d)| d.release(i))
    }
    /// Disable local trips and subscriptions and withdraw nonzero votes.
    /// On cancellation finish the pending command, then repeat this call.
    pub async fn release(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        handle: &mut impl FnMut(Notice),
    ) -> Result<()> {
        if self.state != State::Online || self.pending.is_some() {
            return Err(STATE);
        }
        self.checked(p, h)?;
        while let Some(command) = self.next_release() {
            self.execute(p, h, command, handle).await?;
        }
        Ok(())
    }
    /// Stop after releasing active settings.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Online || self.pending.is_some() || self.next_release().is_some() {
            return Err(STATE);
        }
        self.disconnect(h);
        Ok(())
    }
    /// Block new work on service withdrawal without touching the peer.
    /// Save authorized [`Device::profile`] settings and inspect any
    /// [`Self::interruption`] before discarding this connection.
    pub fn lost(&mut self, h: &(impl Diag + ?Sized)) {
        if self.state != State::Failed {
            self.link.disconnect(h);
            enter(h, &mut self.state, State::Failed);
        }
    }
    /// Invalidate the current session after peer loss. This does not send
    /// any release commands. Ensure all old packets are gone before reuse.
    pub fn disconnect(&mut self, h: &(impl Diag + ?Sized)) {
        self.link.reset(h);
        self.count = 0;
        self.pending = None;
        enter(h, &mut self.state, State::Stopped);
    }
}
