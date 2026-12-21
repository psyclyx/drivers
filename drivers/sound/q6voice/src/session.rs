//! CVD resource transitions. A sent request reserves its effects until
//! matching completion. Reset is the only way to retire uncertain DMA.
use crate::{
    Completion, Controller, Error, Invalid, Result, Role, State,
    data::Host,
    error::{BUSY, CONNECT, IDENTITY, MAPPING, OWNED, STATE},
};
use hw::{Barrier, Diag, DmaBuffer, lifecycle};
use q6::voice::{
    Access, Area, Calibration, Command, Device, Exchange, Property, Reply, Service, State as Call,
    Target,
};
#[derive(Clone, Copy)]
pub(crate) struct Pending {
    pub(crate) header: apr::Header,
    pub(crate) reply: Reply,
    pub(crate) effect: Effect,
}
impl Pending {
    pub(crate) const fn maps(self) -> bool {
        matches!(self.effect, Effect::Map(_))
    }
}
#[derive(Clone, Copy)]
pub(crate) enum Effect {
    None,
    Version,
    Open(Service, Option<Device>),
    Destroy(Service),
    Dual(bool),
    Bound(Target, bool),
    Call(Call),
    Mode(bool),
    Exchange(Exchange),
    Device(Device),
    Commit,
    Enabled(bool),
    Playback(bool),
    Recording(bool),
    Dtmf(bool),
    Activity(bool),
    Hd(bool),
    Map(usize),
    Unmap(usize),
    Register(usize, Option<(Calibration, u32)>),
    Pcm(Option<Host>),
    Source(Area),
}
const fn slot(kind: Calibration) -> usize {
    match kind {
        Calibration::Stream | Calibration::StreamStatic => 0,
        Calibration::Device => 1,
        Calibration::Processor | Calibration::Static => 2,
        Calibration::Volume | Calibration::Dynamic => 3,
    }
}
fn require(ok: bool) -> Result<()> {
    if ok { Ok(()) } else { Err(STATE) }
}
impl<D: DmaBuffer> Controller<'_, D> {
    fn check_destroy(&self, service: Service) -> Result<()> {
        let s = &self.session;
        let busy = match service {
            Service::Manager => {
                s.stream.is_some()
                    || s.processor.is_some()
                    || self.windows.iter().any(crate::Window::assigned)
            }
            Service::Stream => {
                s.stream_bound
                    || s.processor.is_some()
                    || s.playback
                    || s.recording
                    || s.shared
                    || s.dtmf
            }
            Service::Processor => s.processor_bound || s.enabled || self.data.host.is_some(),
        };
        if busy
            || s.call != Call::Stopped
            || self
                .registrations()
                .any(|(cal, _)| cal.route(true).0.service() == service)
        {
            return Err(BUSY);
        }
        Ok(())
    }
    fn check_link(&self, target: Target, handle: u16, attach: bool) -> Result<()> {
        let s = &self.session;
        if s.handle(target.service()) != Some(handle) {
            return Err(CONNECT);
        }
        require(s.call == Call::Stopped)?;
        match target {
            Target::Stream => require(self.control.full() && s.stream_bound != attach),
            Target::Processor => require(s.processor_bound != attach && (!attach || s.enabled)),
        }
    }
    fn check_state(&self, target: Call) -> Result<()> {
        let s = &self.session;
        require(match target {
            Call::Running => s.ready() && s.call != Call::Running,
            Call::Standby | Call::Paused => s.call == Call::Running,
            Call::Stopped => s.call != Call::Stopped,
        })
    }
    fn graph_idle(&self) -> Result<()> {
        require(matches!(self.session.call, Call::Stopped | Call::Paused))
    }
    fn setting(&self, t: Target, p: Property<'_>) -> Result<()> {
        match p {
            Property::External(a) => {
                self.checked(a, Role::Tables)?;
            }
            Property::Channels(..)
            | Property::Endpoint(..)
            | Property::Mfc(_)
            | Property::Stereo(_) => {
                if t != Target::Processor {
                    return Err(CONNECT);
                }
                self.graph_idle()?;
                if matches!(p, Property::Endpoint(..)) && !self.session.version.endpoints() {
                    return Err(Error::Invalid(Invalid::Version));
                }
            }
            _ => (),
        }
        Ok(())
    }
    pub(crate) fn effect(&mut self, cmd: Command<'_>) -> Result<Effect> {
        let s = &self.session;
        let route = cmd.route();
        if route.reply.session() && s.handle(route.service).is_none() {
            return Err(CONNECT);
        }
        let effect = match cmd {
            Command::Version => {
                require(self.state == State::Starting)?;
                Effect::Version
            }
            Command::Manager(c) => {
                require(c == self.control && s.manager.is_none())?;
                Effect::Open(Service::Manager, None)
            }
            Command::Stream(c) => {
                require(c == self.control && s.stream.is_none() && s.manager.is_some())?;
                Effect::Open(Service::Stream, None)
            }
            Command::Processor(v, d) => {
                require(s.stream.is_some() && s.processor.is_none() && v == s.version)?;
                Effect::Open(Service::Processor, Some(d))
            }
            Command::Destroy(service) => {
                self.check_destroy(service)?;
                Effect::Destroy(service)
            }
            Command::Dual(v) => {
                require(!self.control.full() && s.call == Call::Stopped)?;
                Effect::Dual(v)
            }
            Command::Attach(t, h) | Command::Detach(t, h) => {
                let attach = matches!(cmd, Command::Attach(..));
                self.check_link(t, h, attach)?;
                Effect::Bound(t, attach)
            }
            Command::State(v) => {
                self.check_state(v)?;
                Effect::Call(v)
            }
            Command::Map(m) => Effect::Map(self.begin_map(m, Access::ReadWrite)?),
            Command::MapWithAccess(m, a) => Effect::Map(self.begin_map(m, a)?),
            Command::Unmap(h) => {
                if self.registrations().any(|(_, v)| v == h)
                    || self.data.host.is_some_and(|p| p.handle == h)
                    || s.exchange.is_some_and(|x| x.handle == h)
                {
                    return Err(OWNED);
                }
                Effect::Unmap(self.index(h)?)
            }
            Command::OutOfBand(on) => {
                require(self.control.full() && s.call == Call::Stopped)?;
                if on && s.exchange.is_some() {
                    return Err(BUSY);
                }
                Effect::Mode(on)
            }
            Command::Exchange(x) => {
                require(s.shared && s.call == Call::Stopped && s.exchange.is_none())?;
                for encoder in [true, false] {
                    self.checked(
                        Area {
                            handle: x.handle,
                            data: x.page(encoder),
                        },
                        Role::Exchange,
                    )?;
                }
                Effect::Exchange(x)
            }
            Command::Device(v, d) => {
                self.graph_idle()?;
                require(s.version == v && self.data.host.is_none())?;
                if self.registrations[1..].iter().any(Option::is_some) {
                    return Err(BUSY);
                }
                Effect::Device(d)
            }
            Command::Channels(_) => {
                self.graph_idle()?;
                require(s.version.commit() && !s.committed)?;
                Effect::None
            }
            Command::Commit => {
                self.graph_idle()?;
                require(s.version.commit() && !s.committed)?;
                Effect::Commit
            }
            Command::Enable(on) => {
                require(s.call == Call::Stopped && s.enabled != on)?;
                if on {
                    require(s.committed)?;
                } else if s.processor_bound || self.data.host.is_some() {
                    return Err(BUSY);
                }
                Effect::Enabled(on)
            }
            Command::Register(r) => {
                let i = slot(r.kind);
                if self.registrations[i].is_some() {
                    return Err(BUSY);
                }
                self.checked(r.area, Role::Tables)?;
                Effect::Register(i, Some((r.kind, r.area.handle)))
            }
            Command::Unregister(kind) => {
                let i = slot(kind);
                if !matches!(self.registrations[i],Some((k,_)) if k==kind) {
                    return Err(MAPPING);
                }
                Effect::Register(i, None)
            }
            Command::Set(t, _, p) => {
                self.setting(t, p)?;
                Effect::None
            }
            Command::Pcm(handle, taps) => {
                require(s.enabled && self.data.host.is_none())?;
                let index = self.index(handle)?;
                if self.windows[index].role() != Role::Pcm
                    || taps.iter().any(|t| {
                        !self.windows[index]
                            .access()
                            .permits(Access::pcm(t.transfer))
                    })
                {
                    return Err(MAPPING);
                }
                Effect::Pcm(Some(Host::new(handle, index, taps)))
            }
            Command::EndPcm => {
                require(self.data.host.is_some())?;
                Effect::Pcm(None)
            }
            Command::Playback(p) => {
                require(s.playback != p.is_some())?;
                Effect::Playback(p.is_some())
            }
            Command::Record(r) => {
                require(s.recording != r.is_some())?;
                Effect::Recording(r.is_some())
            }
            Command::Dtmf(on) => Effect::Dtmf(on),
            Command::Activity(on) => Effect::Activity(on),
            Command::Hd(on) => Effect::Hd(on),
            Command::Source(a) => {
                self.checked(a, Role::Activity)?;
                Effect::Source(a)
            }
            Command::Network(_)
            | Command::CalNetwork(_)
            | Command::CalMedia(_)
            | Command::Timing(_)
            | Command::Media(..)
            | Command::Rate(_)
            | Command::Dtx(_) => {
                require(self.control.full())?;
                Effect::None
            }
            Command::Tty(_)
            | Command::Mute(..)
            | Command::Volume(..)
            | Command::Ui(..)
            | Command::Focus(_)
            | Command::GetFocus => Effect::None,
        };
        Ok(effect)
    }
    pub(crate) fn reject<B: Barrier + ?Sized>(&mut self, h: &B, effect: Effect) {
        if let Effect::Map(i) = effect {
            self.table_done(h);
            self.windows[i].reclaim(h);
        }
        self.pending = None;
    }
    pub(crate) fn commit<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        effect: Effect,
        completion: Completion,
    ) -> Result<()> {
        let s = &mut self.session;
        match effect {
            Effect::None => {}
            Effect::Version => {
                let Completion::Version(v) = completion else {
                    return Err(IDENTITY);
                };
                s.version = v;
                lifecycle::enter(h, &mut self.state, State::Running);
            }
            Effect::Open(service, dev) => {
                let Completion::Opened(handle) = completion else {
                    return Err(IDENTITY);
                };
                match service {
                    Service::Manager => s.manager = Some(handle),
                    Service::Stream => s.stream = Some(handle),
                    Service::Processor => {
                        s.processor = Some(handle);
                        s.device = dev;
                        s.committed = !s.version.commit();
                    }
                }
            }
            Effect::Destroy(service) => match service {
                Service::Manager => {
                    *s = crate::Session::empty(s.version);
                    self.data = crate::data::Transfers::default();
                }
                Service::Stream => {
                    s.stream = None;
                    self.data.stream_reset();
                }
                Service::Processor => {
                    s.processor = None;
                    s.device = None;
                    s.committed = false;
                    self.data.activity = None;
                }
            },
            Effect::Call(call) => {
                s.call = call;
                if call == Call::Stopped {
                    self.data.stream_reset();
                }
            }
            Effect::Dual(v) => s.dual = v,
            Effect::Bound(Target::Stream, v) => s.stream_bound = v,
            Effect::Bound(Target::Processor, v) => s.processor_bound = v,
            Effect::Device(d) => {
                s.device = Some(d);
                s.committed = !s.version.commit();
                self.data.activity = None;
            }
            Effect::Commit => s.committed = true,
            Effect::Enabled(on) => s.enabled = on,
            Effect::Map(index) => {
                let Completion::Mapped(handle) = completion else {
                    return Err(IDENTITY);
                };
                if self.index(handle).is_ok() {
                    return Err(IDENTITY);
                }
                self.table_done(h);
                self.windows[index].confirmed(handle);
            }
            Effect::Unmap(index) => {
                let w = &mut self.windows[index];
                if self
                    .data
                    .activity
                    .is_some_and(|a| Some(a.handle) == w.handle())
                {
                    self.data.activity = None;
                }
                w.reclaim(h);
            }
            Effect::Register(i, value) => self.registrations[i] = value,
            Effect::Mode(on) => {
                s.shared = on;
                s.exchange = None;
                self.data.stream_reset();
            }
            Effect::Exchange(x) => s.exchange = Some(x),
            Effect::Playback(on) => s.playback = on,
            Effect::Recording(on) => s.recording = on,
            Effect::Dtmf(on) => s.dtmf = on,
            Effect::Activity(on) => s.activity = on,
            Effect::Hd(on) => s.hd = on,
            Effect::Pcm(host) => {
                if let Some(old) = self.data.host {
                    self.windows[old.index].sync(h);
                }
                self.data.set_host(host);
            }
            Effect::Source(area) => self.data.activity = Some(area),
        }
        self.pending = None;
        Ok(())
    }
}
