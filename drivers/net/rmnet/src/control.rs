//! MAP flow gates, response correlation and two-path acknowledgements.
//! linux: rmnet_map_do_flow_control, dfc_qmap_cmd_handler, dfc_send_ack.
use crate::{
    Commands, Control, Controller, Error, Fault, Key, Result, State,
    error::{BEARER, OP, PENDING, STATE, STORAGE, map},
    flow::{Active, End, Task, Update},
};
use hw::{ByteSource, Clock, Diag, Instant};
use qmap::{
    Mode,
    control::{self, Command as Wire, Kind, Marker, Pending},
    dfc::{self, Body, Packet, Trigger},
};

/// Destination for a pending MAP command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Path {
    /// Ordinary packet queue with the same ordering as uplink data.
    Data,
    /// Dedicated modem control port.
    Control,
}
/// One inbound command and the result of applying it.
#[derive(Debug)]
pub enum Command<'a, S: ?Sized> {
    /// Whole-interface gate transition.
    Flow(u8, control::Flow),
    /// Burst marker and source identity.
    Marker(control::Header, Marker<'a, S>),
    /// Configuration or query acknowledgement, or a grant notification.
    Dfc(Packet),
    /// Unmatched response, including a late reply after a timeout.
    Stale(control::Header),
    /// Uplink bytes the modem still holds ([`Commands::Extended`]).
    Pending(control::Header, Pending),
    /// A request that takes no reply ([`Commands::Extended`]): a data
    /// report, a performance command or an unusable one on the data path.
    Ignored(control::Header),
    /// An invalid or unsupported request. A negative acknowledgement is queued.
    Rejected(control::Header, Kind),
}
const MAX: usize = dfc::MAX + 63;
/// Commands sm8850 hands to its performance and steering modules, which
/// never answer. linux: rmnet_qmap.c rmnet_qmap_cmd_handler.
const fn unanswered(code: u8) -> bool {
    matches!(code, 31 | 32 | 34 | 40..=44)
}
#[derive(Clone, Copy)]
pub(crate) struct Echo {
    path: Path,
    bytes: [u8; MAX],
    n: usize,
}
impl Echo {
    const fn new(path: Path) -> Self {
        Self {
            path,
            bytes: [0; MAX],
            n: 0,
        }
    }
    fn reply<S: ByteSource + ?Sized>(c: Wire<'_, S>, kind: Kind, path: Path) -> Result<Self> {
        let mut out = Self::new(path);
        out.n = if qmap::HEADER + usize::from(c.frame().header().length) > MAX {
            // Unknown extensions may have a body larger than our retained reply.
            // Only a negative response can discard that body.
            if kind == Kind::Ack {
                return Err(STORAGE);
            }
            control::Header { kind, ..c.header() }.write(c.mux(), &[], &mut out.bytes)
        } else {
            c.reply(kind, &mut out.bytes)
        }
        .map_err(map)?;
        Ok(out)
    }
    /// An end marker confirmation, in band with the data it follows.
    fn confirm(p: Packet, v5: bool) -> Result<Self> {
        let mut out = Self::new(Path::Data);
        out.n = if v5 {
            p.write_v5(&mut out.bytes)
        } else {
            p.write(&mut out.bytes)
        }
        .map_err(map)?;
        Ok(out)
    }
    fn packet(p: Packet, path: Path) -> Result<Self> {
        let mut out = Self::new(path);
        out.n = p.write(&mut out.bytes).map_err(map)?;
        Ok(out)
    }
}
#[derive(Clone, Copy)]
enum Effect {
    Echo,
    Setup,
    Query(usize),
    Low(usize),
    Disable(usize),
    Marker(usize),
}
/// Exclusive publication loan. Dropping this value without sending
/// leaves the same action pending. A response timer starts on publication.
pub struct Feedback<'c, 'a> {
    owner: &'c mut Controller<'a>,
    out: Echo,
    effect: Effect,
    id: u32,
}
impl Feedback<'_, '_> {
    /// Select the physical transmitter before publishing.
    pub const fn path(&self) -> Path {
        self.out.path
    }
    /// Complete MAP wire bytes for this action.
    pub fn wire(&self) -> &[u8] {
        &self.out.bytes[..self.out.n]
    }
    /// Commit an accepted DMA transfer.
    pub fn sent(self, now: Instant) {
        let c = self.owner;
        match self.effect {
            Effect::Echo => {
                c.echo = None;
                return;
            }
            Effect::Setup => c.setup = Task::Sent(self.id, now),
            Effect::Query(i) => {
                if let Some(b) = &mut c.tables.bearers[i].0 {
                    b.query = Task::Sent(self.id, now);
                }
            }
            Effect::Low(i) => {
                if let Some(b) = &mut c.tables.bearers[i].0 {
                    b.low = None;
                }
            }
            Effect::Disable(i) => {
                if let Some(b) = &mut c.tables.bearers[i].0 {
                    b.disable = None;
                }
            }
            Effect::Marker(i) => {
                if let Some(b) = &mut c.tables.bearers[i].0 {
                    b.marker = None;
                }
                return;
            }
        }
        c.transaction = self.id;
    }
    /// Use the endpoint selected by [`Self::path`]. Backpressure retains
    /// the message, including its original transaction identity.
    pub fn try_send<P: ipc::Packet + ?Sized, H: Clock + Diag + ?Sized>(
        self,
        h: &H,
        p: &mut P,
    ) -> Result<bool> {
        let sent = self
            .owner
            .send_packet(h, self.out.path, p, &self.out.bytes[..self.out.n])?;
        if sent {
            self.sent(h.now());
        }
        Ok(sent)
    }
}
fn action(b: &Active, i: usize, id: u32, v5: bool) -> Result<(Echo, Effect)> {
    let Key { mux, bearer } = b.key;
    if b.query == Task::Ready {
        let p = Packet::request(mux, id, Body::Query(bearer));
        return Ok((Echo::packet(p, Path::Control)?, Effect::Query(i)));
    }
    let (sequence, trigger, effect) = if let Some(seq) = b.low {
        (seq, Trigger::Threshold, Effect::Low(i))
    } else if let Some(seq) = b.disable {
        (seq, Trigger::Disable, Effect::Disable(i))
    } else if let Some(end) = b.marker {
        let p = Packet {
            mux,
            transaction: end.id,
            kind: Kind::Ack,
            body: Body::End(bearer, end.sequence),
        };
        return Ok((Echo::confirm(p, v5)?, Effect::Marker(i)));
    } else {
        return Err(STATE);
    };
    let mut out = Echo::new(Path::Data);
    out.n = dfc::Event {
        mux,
        transaction: id,
        bearer,
        sequence,
        trigger,
    }
    .write(&mut out.bytes)
    .map_err(map)?;
    Ok((out, effect))
}
impl<'a> Controller<'a> {
    fn setup_packet(&self, id: u32) -> Result<Packet> {
        let Control::Map(ep) = self.config.control else {
            return Err(OP);
        };
        Ok(Packet::request(
            0,
            id,
            Body::Configure(dfc::Config {
                endpoint: ep.kind,
                interface: ep.interface,
                link: true,
            }),
        ))
    }
    /// Retry an expired or rejected MAP configuration.
    pub fn configure(&mut self) -> Result<()> {
        self.ready()?;
        if !matches!(self.config.control, Control::Map(_)) {
            return Err(OP);
        }
        if self.setup != Task::Idle {
            return Err(PENDING);
        }
        self.configured = false;
        self.setup = Task::Ready;
        Ok(())
    }
    /// Request an in-band credit snapshot.
    pub fn query(&mut self, key: Key) -> Result<()> {
        self.online()?;
        if !matches!(self.config.control, Control::Map(_)) {
            return Err(OP);
        }
        let b = self.tables.find(key).ok_or(BEARER)?;
        if b.query != Task::Idle {
            return Err(PENDING);
        }
        b.query = Task::Ready;
        Ok(())
    }
    /// Borrow the next response or service request. Echo responses take
    /// priority over host requests. A threshold crossing precedes an end ack.
    pub fn feedback(&mut self) -> Result<Option<Feedback<'_, 'a>>> {
        self.online()?;
        let v5 = self.confirm_v5();
        let id = self.transaction.wrapping_add(1).max(1);
        let (out, effect) = if let Some(e) = self.echo {
            (e, Effect::Echo)
        } else if self.setup == Task::Ready {
            (
                Echo::packet(self.setup_packet(id)?, Path::Control)?,
                Effect::Setup,
            )
        } else if let Some((i, b)) = self
            .tables
            .bearers
            .iter()
            .enumerate()
            .find_map(|(i, s)| s.0.as_ref().filter(|b| b.pending()).map(|b| (i, b)))
        {
            action(b, i, id, v5)?
        } else {
            return Ok(None);
        };
        Ok(Some(Feedback {
            owner: self,
            out,
            effect,
            id,
        }))
    }
    /// Decode a control-port packet. The dedicated port has plain MAP
    /// framing even when the data queues use checksum metadata.
    pub fn control<'b, S: ByteSource + ?Sized>(
        &mut self,
        now: Instant,
        bytes: &'b S,
    ) -> Result<Command<'b, S>> {
        let f = Mode::Plain.parse(bytes).map_err(map)?;
        self.dispatch(now, Wire::parse(f).map_err(map)?, Path::Control)
    }
    fn reject<'b, S: ByteSource + ?Sized>(
        &mut self,
        c: Wire<'b, S>,
        kind: Kind,
        path: Path,
    ) -> Result<Command<'b, S>> {
        self.echo = Some(Echo::reply(c, kind, path)?);
        Ok(Command::Rejected(c.header(), kind))
    }
    /// Apply one command from the control port. If [`crate::Invalid::Pending`]
    /// is returned, drain preceding feedback before retrying this command.
    pub fn command<'b, S: ByteSource + ?Sized>(
        &mut self,
        now: Instant,
        c: Wire<'b, S>,
    ) -> Result<Command<'b, S>> {
        self.dispatch(now, c, Path::Control)
    }
    const fn extended(&self) -> bool {
        matches!(self.config.commands, Commands::Extended)
    }
    /// Does an end marker confirmation carry the v5 uplink header?
    fn confirm_v5(&self) -> bool {
        self.extended() && self.format().is_some_and(|f| f.up.mode == Mode::V5)
    }
    pub(crate) fn dispatch<'b, S: ByteSource + ?Sized>(
        &mut self,
        now: Instant,
        c: Wire<'b, S>,
        from: Path,
    ) -> Result<Command<'b, S>> {
        self.ready()?;
        let header = c.header();
        if header.kind != Kind::Request {
            return self.response(now, c);
        }
        let extended = self.extended();
        // Where Linux answers a grant, and a marker it cannot place.
        let answer = if extended { Path::Control } else { Path::Data };
        match header.code {
            control::ENABLE | control::DISABLE => {
                let Ok(flow) = control::Flow::parse(c) else {
                    return self.reject(c, Kind::Invalid, Path::Data);
                };
                let Some(link) = self
                    .tables
                    .interfaces
                    .iter_mut()
                    .filter_map(|s| s.0.as_mut())
                    .find(|l| l.mux == c.mux())
                else {
                    return self.reject(c, Kind::Unsupported, Path::Data);
                };
                let echo = Echo::reply(c, Kind::Ack, Path::Data)?;
                link.enabled = flow.enabled;
                self.echo = Some(echo);
                self.notice = true;
                Ok(Command::Flow(c.mux(), flow))
            }
            control::START | control::END => {
                let marker = Marker::parse(c, self.config.marker_order).map_err(map)?;
                self.notice = true;
                Ok(Command::Marker(header, marker))
            }
            control::PENDING_BYTES if extended => {
                let v = Pending::parse(c, self.config.marker_order).map_err(map)?;
                Ok(Command::Pending(header, v))
            }
            code if extended && unanswered(code) => Ok(Command::Ignored(header)),
            dfc::INDICATION | dfc::END_MARKER if matches!(self.config.control, Control::Map(_)) => {
                let Ok(p) = Packet::parse(c) else {
                    return self.reject(c, Kind::Invalid, Path::Control);
                };
                match p.body {
                    Body::Indication(v) => {
                        let echo = Echo::reply(c, Kind::Ack, answer)?;
                        self.apply_map(now, p.mux, p.transaction, v)?;
                        self.echo = Some(echo);
                        self.notice = true;
                    }
                    Body::End(id, sequence) => {
                        let k = Key {
                            mux: p.mux,
                            bearer: id,
                        };
                        let end = End {
                            id: p.transaction,
                            sequence,
                        };
                        let held = self.tables.find(k).map(|b| b.mark(end));
                        if extended && held == Some(false) {
                            let done = Packet {
                                kind: Kind::Ack,
                                ..p
                            };
                            self.echo = Some(Echo::confirm(done, self.confirm_v5())?);
                        } else if held != Some(true) {
                            self.echo = Some(Echo::reply(c, Kind::Ack, answer)?);
                        }
                    }
                    _ => return Err(Error::Device(Fault::Format)),
                }
                Ok(Command::Dfc(p))
            }
            _ if extended && from == Path::Data => Ok(Command::Ignored(header)),
            _ => self.reject(
                c,
                Kind::Unsupported,
                if matches!(self.config.control, Control::Map(_)) {
                    Path::Control
                } else {
                    Path::Data
                },
            ),
        }
    }
    fn apply_map(&mut self, now: Instant, mux: u8, id: u32, v: dfc::Indication) -> Result<()> {
        let key = Key {
            mux,
            bearer: v.bearer,
        };
        if self.tables.link(mux).is_none() || self.state == State::Sleeping && v.link.is_none() {
            return Ok(());
        }
        if v.bearer != qmi::dfc::ALL && v.link.is_none() && v.grant.bytes != 0 {
            self.activate(key)?;
        }
        for b in self
            .tables
            .active_mut()
            .filter(|b| b.key.mux == mux && (key == b.key || v.bearer == qmi::dfc::ALL))
        {
            if b.last_indication == Some((id, v)) {
                continue;
            }
            b.last_indication = Some((id, v));
            if let Some(up) = v.link {
                b.link(up, self.config);
            } else {
                b.grant(
                    self.config,
                    Update {
                        grant: v.grant,
                        sequence: v.sequence,
                        switching: false,
                        ack: false,
                        query: false,
                    },
                    now,
                );
            }
        }
        Ok(())
    }
    fn response<'b, S: ByteSource + ?Sized>(
        &mut self,
        now: Instant,
        c: Wire<'b, S>,
    ) -> Result<Command<'b, S>> {
        let h = c.header();
        let stale = || Ok(Command::Stale(h));
        if !matches!(self.config.control, Control::Map(_))
            || !matches!(h.code, dfc::CONFIG | dfc::QUERY)
        {
            return stale();
        }
        let reply = Packet::parse(c).map_err(map)?;
        let id = h.transaction;
        if h.code == dfc::CONFIG {
            if !self.setup.matches(id) || !reply.answers(self.setup_packet(id)?) {
                return stale();
            }
            self.setup = Task::Idle;
            self.configured = h.kind == Kind::Ack;
        } else {
            let Some(b) = self
                .tables
                .active_mut()
                .find(|b| b.query.matches(id) && b.key.mux == c.mux())
            else {
                return stale();
            };
            let req = Packet::request(c.mux(), id, Body::Query(b.key.bearer));
            if !reply.answers(req) {
                return stale();
            }
            b.query = Task::Idle;
            if let Body::Reply(_, Some(grant)) = reply.body {
                b.grant(
                    self.config,
                    Update {
                        grant,
                        sequence: u16::MAX,
                        switching: false,
                        ack: false,
                        query: true,
                    },
                    now,
                );
            }
        }
        Ok(Command::Dfc(reply))
    }
}
