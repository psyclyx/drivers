//! One explicitly approved GO negotiation at a time. The control reply,
//! over-the-air TX status and off-channel release share a ring but can
//! arrive in any order. A peer answer can also arrive before any of them.
//!
//! linux: `wl_cfgp2p.c` wl_cfgp2p_tx_action_frame,
//! wl_cfgp2p_action_tx_complete and wl_cfg80211_abort_action_frame.
use super::{
    Completion, Fault, GroupConfig, Invalid, Lease, MacAddr, Port, Request, Result, Role, Session,
    Signal, State, Wlc, enter, vif,
};
use crate::{
    Buffer, Error,
    wire::wl::p2p::action::{Candidate, Format, Incoming},
};
use hw::{Barrier, Diag, DmaBuffer, Hal, Mmio, Sleep};
use wlan::{
    Definition,
    p2p::{Action, Group, Kind, Profile},
};

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, H: Barrier + Diag + Sleep + ?Sized, N: FnMut(Completion)>
    Session<'_, '_, M, B, D, H, N>
{
    /// Query WLC and actframe on the primary MAC. On cancellation
    /// drain the pending query with `finish` and 16 bytes of output,
    /// then repeat this read-only query.
    pub async fn p2p_format(&mut self) -> Result<Format> {
        let wlc = self.wlc_version().await?;
        let ver = match self.read(Wlc::get("actframe_ver", &[])).await {
            Ok(bytes) => Some(super::super::config::major(bytes)?),
            Err(Error::Device(Fault::Command { status: -23, .. })) => None,
            Err(e) => return Err(e),
        };
        Format::new(wlc.major, ver)
    }
}

/// Host-selected transmission. All variants require prior peer consent.
/// One call issues at most one addressed negotiation message. The
/// controller never searches, retries or accepts a new peer on its own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Negotiation<'a> {
    /// Start with an approved device observed in the current discovery.
    Request {
        /// Current firmware ABI.
        format: Format,
        /// Approved P2P device and exchange channel.
        peer: Candidate,
        /// Local identity, intent and allowed channel.
        local: Profile<'a>,
        /// Initial tie breaker. Alternate for new requests to this peer.
        tie: bool,
    },
    /// Respond to an invitation on this discovery BSS.
    Response {
        /// Current firmware ABI.
        format: Format,
        /// Device that agreed to negotiate.
        approved: MacAddr,
        /// Local identity, intent and allowed channel.
        local: Profile<'a>,
        /// Incoming Group Owner request from the approved device.
        request: Incoming,
    },
    /// Confirm a successful reply to our request.
    Confirmation(Incoming),
}

/// Mutually negotiated group. The caller arranges provisioning before
/// normal association or AP startup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Agreement {
    local: MacAddr,
    role: Role,
    group: Group,
}
impl Agreement {
    fn new(tx: &Action, group: Group) -> Self {
        let role = if group.owner() == tx.device() {
            Role::Owner
        } else {
            Role::Client
        };
        Self {
            local: MacAddr(tx.interface()),
            role,
            group,
        }
    }
    /// Group selected by both endpoints.
    pub const fn group(&self) -> &Group {
        &self.group
    }
    /// Group role on this device.
    pub const fn role(&self) -> Role {
        self.role
    }
    /// Build the corresponding group allocation. No BSS is started yet.
    pub fn add(&self, slot: usize) -> Result<Request<'static>> {
        Ok(Request::Add {
            slot,
            address: self.local,
            config: GroupConfig {
                role: self.role,
                channel: Definition::single(self.group.channel()).ok_or(Invalid::Channel)?,
            },
        })
    }
}

/// The channel dwell can be shortened after a received response, a
/// failed unicast or explicit host cancellation. Reserve the command
/// owner across the abort, including any interrupted WLC completion.
#[derive(Debug, Default)]
struct Flight {
    status: Option<u32>,
    released: bool,
    shortening: bool,
    cancelled: bool,
}
#[derive(Debug)]
struct Round {
    format: Format,
    tx: Action,
    channel: Definition,
    bss: u8,
    early: Option<Incoming>,
    flight: Option<Flight>,
}
impl Round {
    fn validate(&self, rx: Incoming) -> Result<()> {
        let expected = match self.tx.kind() {
            Kind::Request => Kind::Response,
            Kind::Response => Kind::Confirmation,
            Kind::Confirmation => return Err(Invalid::State.into()),
        };
        let msg = rx.message();
        if !rx.matches(self.bss, MacAddr(self.tx.device()), MacAddr(self.tx.peer()))
            || rx.channel() != self.channel
            || msg.token() != self.tx.token()
            || msg.kind() != expected
            || self.early.is_some_and(|v| v != rx)
        {
            return Err(Invalid::Event.into());
        }
        Ok(())
    }
    fn observe(&mut self, signal: Signal) {
        match signal {
            Signal::Delivery(d)
                if d.bss == self.bss && (d.peer.0 == [0; 6] || d.peer.0 == self.tx.peer()) =>
            {
                if let Some(f) = &mut self.flight {
                    if let Some(status) = d.status {
                        f.status.get_or_insert(status);
                    } else {
                        f.released = true;
                    }
                }
            }
            Signal::Incoming(rx) if self.early.is_none() && self.validate(rx).is_ok() => {
                // An unrelated or malformed answer must not release
                // the channel or displace a later matching one.
                let msg = rx.message();
                if msg.status() != 0
                    || match self.tx.kind() {
                        Kind::Request => self.tx.confirm(msg).is_ok(),
                        Kind::Response => self.tx.accepted(msg).is_ok(),
                        Kind::Confirmation => false,
                    }
                {
                    self.early = Some(rx);
                }
            }
            _ => {}
        }
    }
    fn advance(&self) -> Progress {
        let Some(f) = &self.flight else {
            return Progress::Idle;
        };
        if f.released && (f.status.is_some() || f.cancelled) {
            return Progress::Done;
        }
        if !f.released
            && !f.shortening
            && (f.cancelled
                || f.status
                    .is_some_and(|status| status != 0 || self.early.is_some()))
        {
            return Progress::Shorten;
        }
        Progress::Wait
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Progress {
    Idle,
    Wait,
    Shorten,
    Done,
}

#[derive(Debug, Default)]
pub(super) struct Air {
    packet: u32,
    token: u8,
    pub(super) scan: Option<u16>,
    current: Option<Round>,
}
impl Air {
    pub(super) const fn busy(&self) -> bool {
        self.current.is_some()
    }
    pub(super) fn reset(&mut self) {
        self.current = None;
        self.scan = None;
    }
    pub(super) fn observe(&mut self, signal: Signal) {
        if let Some(round) = &mut self.current {
            round.observe(signal);
        }
    }
    fn round(&self) -> Result<&Round> {
        self.current.as_ref().ok_or_else(|| Invalid::State.into())
    }
    fn flight(&mut self) -> Result<&mut Flight> {
        self.current
            .as_mut()
            .and_then(|r| r.flight.as_mut())
            .ok_or_else(|| Invalid::State.into())
    }
    fn prepare(&self, local_addr: MacAddr, bss: u8, op: Negotiation<'_>) -> Result<Round> {
        let (tx, format, channel) = match op {
            Negotiation::Request {
                format,
                peer,
                local,
                tie,
            } if !self.busy() => {
                if self.scan != Some(peer.sync) || peer.bss != bss {
                    return Err(Invalid::State.into());
                }
                let token = self.token.wrapping_add(1).max(1);
                let action = Action::request(local, peer.peer().0, token, tie)
                    .map_err(|_| Invalid::Command)?;
                (action, format, peer.channel())
            }
            Negotiation::Response {
                format,
                approved,
                local,
                request,
            } if !self.busy() => {
                if !request.matches(bss, local_addr, approved) {
                    return Err(Invalid::Event.into());
                }
                let action = Action::response(local, approved.0, request.message())
                    .map_err(|_| Invalid::Event)?;
                (action, format, request.channel())
            }
            Negotiation::Confirmation(reply) => {
                let prev = self.round()?;
                prev.validate(reply)?;
                let action = prev
                    .tx
                    .confirm(reply.message())
                    .map_err(|_| Invalid::Event)?;
                (action, prev.format, prev.channel)
            }
            _ => return Err(Invalid::Busy.into()),
        };
        if tx.device() != local_addr.0 || tx.interface() == local_addr.0 {
            return Err(Invalid::Command.into());
        }
        Ok(Round {
            tx,
            format,
            channel,
            bss,
            early: None,
            flight: Some(Flight::default()),
        })
    }
}

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, N: FnMut(Completion) -> Option<Signal>>
    Port<'_, '_, '_, M, B, D, N>
{
    /// Send one GO negotiation message on the discovery BSS. Supply
    /// [V1](crate::wire::wl::p2p::action::V1_BYTES) or
    /// [V2](crate::wire::wl::p2p::action::V2_BYTES) scratch. Prepost
    /// two event buffers and a third for the expected response. Reserve
    /// enough room for your peer's management frames. Finish any prior
    /// scan or listen and drain old event completions before starting.
    pub fn negotiate(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: Negotiation<'_>,
        scratch: &mut [u8],
    ) -> Result<()> {
        let bss = self.bss()?;
        let d = &mut *self.direct;
        let round = d.air.prepare(d.address, bss, op)?;
        if d.groups
            .iter()
            .any(|s| s.0.is_some_and(|g| g.address.0 == round.tx.interface()))
        {
            return Err(Invalid::State.into());
        }
        let reply = round.tx.kind() != Kind::Confirmation;
        self.device
            .require_event(if reply { 36 + 192 } else { 0 })?;
        if self.device.posted(Buffer::Event) < if reply { 3 } else { 2 } {
            return Err(Invalid::Busy.into());
        }
        let packet = d.air.packet.wrapping_add(1).max(1);
        let n = round
            .format
            .encode(&round.tx, round.channel, packet, scratch)?;
        let cmd = Wlc::set("actframe", &scratch[..n]).indexed(bss.into());
        let id = self
            .control
            .session(self.device, h, 0, |_| {})
            .begin(cmd, 0)?;
        d.air.packet = packet;
        d.air.scan = None;
        if round.tx.kind() == Kind::Request {
            d.air.token = round.tx.token();
        }
        d.air.current = Some(round);
        d.transaction = Some(id);
        self.device.direct = Lease::Pending;
        enter(h, &mut d.state, State::Changing);
        Ok(())
    }

    /// Inspect any reply received during `finish`. The caller still
    /// explicitly chooses whether to advance.
    pub fn incoming(&self) -> Result<Option<Incoming>> {
        self.ready()?;
        Ok(self.direct.air.round()?.early)
    }
    /// Take an agreed group after the final transmission, or after
    /// receiving the peer's matching confirmation as responder. Supply
    /// `None` on the initiating side.
    pub fn agreement(&mut self, confirmation: Option<Incoming>) -> Result<Agreement> {
        self.ready()?;
        let round = self.direct.air.round()?;
        let group = if let Some(rx) = confirmation {
            round.validate(rx)?;
            round
                .tx
                .accepted(rx.message())
                .map_err(|_| Invalid::Event)?
        } else {
            round.tx.confirmed().ok_or(Invalid::State)?
        };
        let result = Agreement::new(&round.tx, group);
        self.direct.air.reset();
        Ok(result)
    }
    /// Stop negotiating with this peer. If a transmission is pending,
    /// call `finish` to drain its control reply and release the dwell.
    /// Keep mappings and power until that succeeds or the radio is reset.
    pub fn cancel_negotiation(&mut self) -> Result<()> {
        self.check_owner()?;
        if self.direct.state == State::Ready {
            self.direct.air.reset();
        } else {
            self.direct.air.flight()?.cancelled = true;
        }
        Ok(())
    }
    fn end_dwell(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        let bss = self.direct.air.round()?.bss;
        self.device.require_event(0)?;
        // The same owner holds an exclusive synchronous borrow. Open a
        // single WLC submission and restore the pending lease on failure.
        self.device.direct = Lease::Active;
        let command = self.control.session(self.device, h, 0, |_| {}).begin(
            Wlc::set("actframe_abort", &1u32.to_le_bytes()).indexed(bss.into()),
            0,
        );
        self.device.direct = Lease::Pending;
        self.direct.transaction = Some(command?);
        self.direct.air.flight()?.shortening = true;
        Ok(())
    }
    fn conclude(&mut self, h: &(impl Hal + ?Sized), keep: bool) {
        if keep {
            if let Some(r) = &mut self.direct.air.current {
                r.flight = None;
            }
        } else {
            self.direct.air.reset();
        }
        self.device.direct = Lease::Active;
        enter(h, &mut self.direct.state, State::Ready);
    }
    pub(super) async fn finish_action(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        loop {
            if self.direct.transaction.is_some() {
                let reply = self.reply(h, 0, &mut []).await;
                if self.direct.transaction.is_some() {
                    return reply.map(|_| ());
                }
                if let Err(e) = reply {
                    if !self.direct.air.flight()?.shortening {
                        self.conclude(h, false);
                        return Err(e);
                    }
                    // A simultaneous natural release wins. Otherwise
                    // retain ownership and wait for a release on retry.
                    if !self.direct.air.flight()?.released {
                        return Err(e);
                    }
                }
            }
            match self.direct.air.round()?.advance() {
                Progress::Idle => return Err(Invalid::State.into()),
                Progress::Done => {
                    let flight = self.direct.air.flight()?;
                    let status = flight.status.unwrap_or_default();
                    let cancelled = flight.cancelled;
                    self.conclude(h, !cancelled && status == 0);
                    if !cancelled && status != 0 {
                        return Err(Fault::Action { status }.into());
                    }
                    return Ok(());
                }
                Progress::Shorten => self.end_dwell(h)?,
                Progress::Wait => {
                    let round = self.direct.air.current.as_mut().ok_or(Invalid::State)?;
                    vif::wait(self.device, h, self.direct.bound, |c| {
                        if let Some(signal) = (self.notify)(c) {
                            round.observe(signal);
                        }
                        round.advance() != Progress::Wait
                    })
                    .await?;
                }
            }
        }
    }
}
