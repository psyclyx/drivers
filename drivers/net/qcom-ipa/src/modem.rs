//! IPA v01 modem handshaking and data-path control. The caller supplies
//! two separate QRTR endpoints. Alternate [`Link::client`] on a bound port
//! with [`Link::server`] on a listening socket. This also works when the
//! two endpoints share a single non-reentrant physical transport.
//! linux: ipa_qmi.c, ipa_qmi_service.c and rmnet_ipa.c.
use crate::{Area, Controller, Error, Fault, Invalid, Result, Wait};
use hw::{Bound, Diag, Mmio, Sleep, lifecycle::enter, wait::Paced};
use ipa::{Ip, Table};
use ipc::{BusError, qmi::Channel};
use qmi::{
    HEADER, Transactions,
    ipa::{self as wire, Bounds, Counters, Extended, Init, Ready, Registration, Span},
};
use qrtr::{Address, Service};
mod client;
pub mod filters;
pub mod recovery;
mod server;
pub mod signals;
pub use client::{Event, Reply, Request};
pub use server::{Interruption, Order, ServerLoss, ServerStep};

// Rule counters the modem owns, 16 bytes each. The numbers before belong to
// the AP. linux: IPA_Q6_FNR_START_IDX and IPA_Q6_FNR_IDX_CNT in the
// downstream ipa_i.h.
const COUNTER: u32 = 16;
const FIRST: u8 = 64;
const LAST: u8 = 254;

/// QRTR service advertised by the AP.
pub const HOST: Service = Service::qmi(wire::SERVICE, wire::VERSION, wire::HOST).unwrap();
/// QRTR service discovered on the modem.
pub const MODEM: Service = Service::qmi(wire::SERVICE, wire::VERSION, wire::MODEM).unwrap();
/// Maximum packed initialization command size for the supported fields.
pub const INIT_BYTES: usize = HEADER + 162;
/// Maximum packed size of [`Request::Describe`].
pub const DESCRIBE_BYTES: usize = INIT_BYTES + 35;
/// Maximum client response including a full per-client statistics set.
pub const REPLY_BYTES: usize = HEADER + 3595;
/// Downstream receive limit for extended filter provisioning.
pub const SERVER_BYTES: usize = HEADER + 34021;
/// Maximum response size for filter installation.
pub const RESPONSE_BYTES: usize = HEADER + 783;
/// Caller-owned packet buffers. Use smaller buffers if the integration
/// permits a restricted message set.
#[derive(Debug)]
pub struct Buffers<T, R, I, O> {
    /// Outgoing client requests.
    pub tx: T,
    /// Incoming replies and indications.
    pub rx: R,
    /// Incoming remote requests to the AP.
    pub inbox: I,
    /// Outgoing responses and indications.
    pub outbox: O,
}
/// Firmware handshake state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Host service is listening for a modem boot.
    Listening,
    /// Memory description queued or awaiting one or both readiness messages.
    Starting,
    /// Waiting for initial indication registration or transmission.
    Offering,
    /// Both sides may exchange data.
    Ready,
    /// At least one of the two service endpoints has been withdrawn.
    Failed,
}
hw::staged! {
State {
Listening=>Attached,
Starting=>Handoff,
Offering=>Configured,
Ready=>Running,
Failed=>Failed,
}
}
struct Session {
    state: State,
    node: u32,
    first: bool,
    loaded: bool,
    fresh: bool,
    remote: Option<Ready>,
    subscription: Option<(Address, Registration)>,
    indicated: bool,
    generation: u64,
    sending: bool,
}
impl Session {
    const fn new(node: u32) -> Self {
        Self {
            state: State::Listening,
            node,
            first: true,
            loaded: false,
            fresh: false,
            remote: None,
            subscription: None,
            indicated: false,
            generation: 0,
            sending: false,
        }
    }
    fn lost(&mut self, h: &impl Diag, inbox: &mut [u8], outbox: &mut [u8], sending: bool) {
        if self.state == State::Failed {
            return;
        }
        self.subscription = None;
        self.remote = None;
        self.indicated = false;
        self.sending = sending;
        inbox.fill(0);
        outbox.fill(0);
        enter(h, &mut self.state, State::Failed);
    }
    // A pending modem driver is no reason to wait. A restarted SM4350 modem
    // reports it and never sends another load completion. Neither reference
    // driver reads the field.
    // linux: ipa_qmi_ready, ipa3_q6_clnt_svc_arrive.
    const fn established(&self) -> bool {
        matches!(self.remote, Some(r) if r.status.is_ok() && self.loaded)
    }
    // Whoever registers hears of it, whatever the flag for it says.
    // linux: ipa3_handle_indication_req, ipa_server_indication_register.
    fn offer(&self) -> Option<Address> {
        self.subscription
            .filter(|_| self.established() && !self.indicated)
            .map(|(p, _)| p)
    }
    fn refresh(&mut self, h: &impl Diag) {
        let next = if self.established() {
            if !self.first || self.indicated {
                self.first = false;
                State::Ready
            } else {
                State::Offering
            }
        } else if self.state == State::Listening {
            State::Listening
        } else {
            State::Starting
        };
        if self.state != next {
            enter(h, &mut self.state, next);
        }
    }
}
/// One modem session, including ongoing transactions and the peer's
/// indication registration. The connected client address can differ
/// from the address requesting notifications.
#[must_use]
pub struct Link<T, R, I, O> {
    channel: Channel<T, R>,
    session: Session,
    inbox: I,
    outbox: O,
    outgoing: Option<server::Pending>,
    order: Option<server::Incoming>,
    indications: Transactions,
}
pub(super) fn transport(e: impl BusError) -> Error {
    if e.bus_kind() == hw::Kind::Gone {
        Error::Gone
    } else {
        Fault::Transport.into()
    }
}
pub(super) fn encode(e: qmi::ServiceError) -> Error {
    if matches!(e, qmi::ServiceError::Wire(qmi::Error::Space)) {
        Invalid::Capacity.into()
    } else {
        Invalid::Message.into()
    }
}
impl<T: AsMut<[u8]>, R: AsMut<[u8]>, I: AsMut<[u8]>, O: AsMut<[u8]>> Link<T, R, I, O> {
    /// Bind host memory to one trusted remote QRTR node. Ports are assigned
    /// by the router and may change on each restart.
    pub fn new(node: u32, mut buffers: Buffers<T, R, I, O>) -> Result<Self> {
        if node == qrtr::BROADCAST {
            return Err(Invalid::Target.into());
        }
        if buffers.inbox.as_mut().len() < HEADER || buffers.outbox.as_mut().len() < HEADER + 7 {
            return Err(Invalid::Capacity.into());
        }
        Ok(Self {
            channel: Channel::new(buffers.tx, buffers.rx).map_err(|_| Invalid::Capacity)?,
            session: Session::new(node),
            inbox: buffers.inbox,
            outbox: buffers.outbox,
            outgoing: None,
            order: None,
            indications: Transactions::new(),
        })
    }
    /// Current handshake phase.
    pub const fn state(&self) -> State {
        self.session.state
    }
    /// Binding generation. This changes only after a confirmed reset.
    pub const fn generation(&self) -> u64 {
        self.session.generation
    }
    fn active(&self) -> Result<()> {
        if self.state() == State::Failed {
            return Err(Error::Gone);
        }
        Ok(())
    }
    /// Freeze both endpoints as soon as either service is withdrawn.
    /// A transport failure also does this. Keep all hardware grants
    /// and mappings until the peer has been quiesced and the modem
    /// recovery procedure has completed. Call [Self::interruption]
    /// before [Self::reset] to inspect unsettled ownership.
    pub fn disconnect(&mut self, h: &impl Diag) {
        self.lost(h, false);
    }
    fn lost(&mut self, h: &impl Diag, sending: bool) {
        self.channel.disconnect(h);
        self.session
            .lost(h, self.inbox.as_mut(), self.outbox.as_mut(), sending);
    }
    /// Latest successful initialization reply.
    pub const fn remote(&self) -> Option<Ready> {
        self.session.remote
    }
    /// Current modem client address and indication preferences.
    pub const fn subscription(&self) -> Option<(Address, Registration)> {
        self.session.subscription
    }
    /// The microcontroller image was reported ready in this or a retained session.
    pub const fn loaded(&self) -> bool {
        self.session.loaded
    }
    /// Rebind both endpoints after confirmed peer shutdown and discard stale
    /// transactions. Preserve the microcontroller only across modem-only resets.
    pub fn reset(&mut self, h: &impl Diag, node: u32, retain: bool) -> Result<()> {
        if node == qrtr::BROADCAST {
            return Err(Invalid::Target.into());
        }
        self.channel.reset(h);
        self.outgoing = None;
        self.order = None;
        let first = self.session.first || !retain;
        let loaded = self.session.loaded && retain;
        enter(h, &mut self.session.state, State::Listening);
        self.session = Session {
            generation: self.session.generation.wrapping_add(1),
            first,
            loaded,
            ..Session::new(node)
        };
        Ok(())
    }
    /// Recover host storage after the router has quiesced both endpoints.
    pub fn into_buffers(self) -> Buffers<T, R, I, O> {
        let (tx, rx) = self.channel.into_buffers();
        Buffers {
            tx,
            rx,
            inbox: self.inbox,
            outbox: self.outbox,
        }
    }
    /// Bound a handshake, polling both services with the caller's router.
    /// Queue the initialization request first. Resume with the same owner
    /// after cancellation. Continue servicing registrations after readiness.
    pub async fn wait<H: Sleep + Diag>(
        &mut self,
        h: &H,
        bound: Bound,
        mut poll: impl FnMut(&mut Self) -> Result<()>,
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Modem, bound);
        loop {
            self.active()?;
            if self.state() == State::Ready {
                return wait.ready(Ok(()));
            }
            poll(self)?;
            self.active()?;
            if self.state() == State::Ready {
                return wait.ready(Ok(()));
            }
            wait.not_yet(self.state() as u8).await?;
        }
    }
}

impl<M: Mmio, S: Mmio> Controller<'_, M, S> {
    /// Build the modem memory description from the validated SRAM contract.
    /// Endpoints and platform selection belong to the caller. A route limit is
    /// an inclusive index, a header limit an inclusive local byte address.
    /// Omit the optional SSR flag on cold boot. An already loaded
    /// microcontroller asks the modem to skip reloading it.
    /// linux: ipa3_qmi_init_modem_send_sync_msg.
    pub fn modem(&self, platform: u32, control: Option<u8>) -> Result<Init> {
        if !(1..=6).contains(&platform) {
            return Err(Invalid::Message.into());
        }
        if let Some(id) = control
            && self.config.pipe(id)?.local()?.transmit()
        {
            return Err(Invalid::Direction.into());
        }
        self.check_guards()?;
        let layout = self.config.layout;
        let routes = layout.modem_routes.checked_sub(1).ok_or(Invalid::Table)?;
        let start = |area| self.local(area, 0, 1).map(u32::from);
        let memory = |area| -> Result<Bounds> {
            let first = start(area)?;
            Ok(Bounds {
                start: first,
                end: first + u32::from(layout.get(area)?.size) - 1,
            })
        };
        let route = |area| -> Result<Bounds> {
            Ok(Bounds {
                start: start(area)?,
                end: u32::from(routes),
            })
        };
        let region = |area| -> Result<Option<Span>> {
            layout
                .find(area)
                .map(|p| {
                    Ok(Span {
                        start: start(area)?,
                        size: u32::from(p.size),
                    })
                })
                .transpose()
        };
        let quota = region(Area::ModemQuota)?;
        let drops = region(Area::Drops)?;
        Ok(Init {
            platform: Some(platform),
            headers: Some(memory(Area::ModemHeader)?),
            route_v4: Some(route(Area::Plain(Table::Route(Ip::V4)))?),
            route_v6: Some(route(Area::Plain(Table::Route(Ip::V6)))?),
            filter_v4: Some(start(Area::Plain(Table::Filter(Ip::V4)))?),
            filter_v6: Some(start(Area::Plain(Table::Filter(Ip::V6)))?),
            memory: region(Area::Modem)?,
            destination: control.map(u32::from),
            skip: self.uc_loaded().then_some(true),
            contexts: Some(memory(Area::ModemContexts)?),
            compression: None,
            hashed_route_v4: Some(route(Area::Hashed(Table::Route(Ip::V4)))?),
            hashed_route_v6: Some(route(Area::Hashed(Table::Route(Ip::V6)))?),
            hashed_filter_v4: Some(start(Area::Hashed(Table::Filter(Ip::V4)))?),
            hashed_filter_v6: Some(start(Area::Hashed(Table::Filter(Ip::V6)))?),
            quota: quota.map(|p| p.start),
            quota_size: quota.map(|p| p.size),
            drops: drops.map(|p| p.start),
            drops_size: drops.map(|p| p.size),
        })
    }
    /// [`Self::modem`] with the fields IPA 5.5 firmware reads. `shared` is the
    /// modem driver's part of its reserved memory and `periodic` a bus
    /// address for traffic samples, which the platform allocates.
    /// linux: ipa3_qmi_init_modem_send_sync_msg in the downstream driver.
    pub fn describe(
        &self,
        platform: u32,
        control: Option<u8>,
        shared: Option<Span>,
        periodic: Option<Span>,
    ) -> Result<Extended> {
        // The offset leaves out the reserved start of SRAM, unlike every
        // other one here, because the downstream driver does.
        let counters = self
            .config
            .layout
            .find(Area::Counters)
            .map(|p| {
                let size = COUNTER * (u32::from(LAST - FIRST) + 1);
                if u32::from(p.size) < COUNTER * u32::from(LAST) {
                    return Err(Invalid::Geometry);
                }
                Ok(Counters {
                    start: u32::from(p.offset),
                    size,
                    first: FIRST,
                    last: LAST,
                })
            })
            .transpose()?;
        Ok(Extended {
            init: self.modem(platform, control)?,
            counters,
            shared,
            periodic,
        })
    }
}

#[cfg(kani)]
#[kani::proof]
fn handshaking_requires_all_positive_acknowledgements() {
    use qmi::Status;
    let first = kani::any();
    let indicated = kani::any();
    let pending = kani::any();
    let accepted = kani::any();
    let loaded = kani::any();
    let fresh = kani::any();
    let subscribed = kani::any();
    let mut session = Session::new(1);
    session.state = State::Starting;
    session.first = first;
    session.indicated = indicated;
    session.loaded = loaded;
    session.fresh = fresh;
    session.remote = Some(Ready {
        pending: Some(pending),
        status: if accepted {
            Status::OK
        } else {
            Status::failure(2)
        },
        ..Ready::OK
    });
    session.subscription = Some((
        Address::new(1, 2),
        Registration {
            complete: Some(subscribed),
            ..Registration::default()
        },
    ));
    session.refresh(&hw::NopHal::new());
    let established = accepted && loaded;
    assert_eq!(session.offer().is_some(), established && !indicated);
    assert_eq!(
        session.state == State::Ready,
        established && (!first || indicated)
    );
    assert_eq!(
        session.state == State::Offering,
        established && first && !indicated
    );
    assert_eq!(session.state == State::Starting, !established);
}
#[cfg(kani)]
#[kani::proof]
#[kani::unwind(6)]
fn withdrawal_never_reoffers_an_old_subscription() {
    let mut session = Session::new(kani::any());
    session.state = State::Ready;
    session.indicated = kani::any();
    session.loaded = kani::any();
    session.first = kani::any();
    session.generation = kani::any();
    session.remote = Some(Ready::OK);
    session.subscription = Some((
        Address {
            node: session.node,
            port: kani::any(),
        },
        Registration {
            complete: Some(true),
            endpoints: Some(true),
            ..Registration::default()
        },
    ));
    let old = (session.loaded, session.first, session.generation);
    let sending = kani::any();
    let mut rx = [kani::any(); 4];
    let mut tx = [kani::any(); 4];
    session.lost(&hw::NopHal, &mut rx, &mut tx, sending);
    session.lost(&hw::NopHal, &mut rx, &mut tx, !sending);
    assert_eq!(session.state, State::Failed);
    assert!(!session.established() && session.offer().is_none() && session.subscription.is_none());
    assert_eq!(session.sending, sending);
    assert_eq!((session.loaded, session.first, session.generation), old);
    assert_eq!((rx, tx), ([0; 4], [0; 4]));
}
