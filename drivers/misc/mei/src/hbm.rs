//! The host bus protocol (`hbm.c`) as a pure state machine: no registers,
//! no waiting. [`Hbm::start`] returns the version request to send;
//! [`Hbm::on_message`] takes each message the ME sends on address pair
//! `(0, 0)` and returns what to send next and what happened
//! ([`Step`]). The ME client table it fills during enumeration
//! ([`MeClients`]) holds at most `N` clients, the caller's choice.
//!
//! Linux's handshake (`mei_hbm_dispatch()`):
//!
//! ```text
//! IDLE --start--> STARTING --version res--> CAP_SETUP --caps res--> ENUM_CLIENTS
//!                       \_____(version < 2.2)_________________________/^
//! ENUM_CLIENTS --enum res--> CLIENT_PROPERTIES --props res (each)--> STARTED
//! any --ME stop req / version mismatch--> STOPPED --stop res--> (link reset)
//! ```
//!
//! The DMA ring setup (`DR_SETUP`) is skipped: this driver allocates no
//! ring, which is Linux's "running w/o dma ring" path.

use crate::error::{Error, Fault};
use crate::wire::addr::AddrMap;
use crate::wire::hbm::{
    ClientProperties, DRIVER_STOP_REQUEST, Features, Message, Request, Status, Version, cap,
    enum_flags,
};
use crate::wire::uuid::Uuid;

/// `enum mei_hbm_state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum HbmState {
    /// `MEI_HBM_IDLE`: messages are ignored.
    Idle,
    /// `MEI_HBM_STARTING`: the version request is out.
    Starting,
    /// `MEI_HBM_CAP_SETUP`: the capabilities request is out.
    CapSetup,
    /// `MEI_HBM_ENUM_CLIENTS`: the enumeration request is out.
    EnumClients,
    /// `MEI_HBM_CLIENT_PROPERTIES`: asking each client's properties.
    ClientProperties,
    /// `MEI_HBM_STARTED`: the bus is up.
    Started,
    /// `MEI_HBM_STOPPED`: a stop request is out.
    Stopped,
}

/// One enumerated ME client (`struct mei_me_client`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MeClient {
    /// `client_id`: its ME address.
    pub addr: u8,
    /// `props`.
    pub props: ClientProperties,
    /// `tx_flow_ctrl_creds`: credits for a single-receive-buffer client,
    /// shared by all its connections.
    pub tx_creds: u8,
}

/// `dev->me_clients`: at most `N` enumerated clients.
#[derive(Debug, Clone)]
pub struct MeClients<const N: usize> {
    slots: [Option<MeClient>; N],
    /// Clients the ME offered that did not fit in `N`.
    pub dropped: u16,
}

impl<const N: usize> Default for MeClients<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> MeClients<N> {
    /// Empty.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            slots: [None; N],
            dropped: 0,
        }
    }
    /// `mei_me_cl_rm_all()`.
    pub fn clear(&mut self) {
        self.slots = [None; N];
        self.dropped = 0;
    }
    /// `mei_hbm_me_cl_add()`: replace any client with the same UUID, then
    /// add. `false` when the table is full.
    pub fn add(&mut self, addr: u8, props: ClientProperties) -> bool {
        for s in &mut self.slots {
            if s.is_some_and(|c| c.props.uuid == props.uuid || c.addr == addr) {
                *s = None;
            }
        }
        let Some(free) = self.slots.iter_mut().find(|s| s.is_none()) else {
            self.dropped = self.dropped.saturating_add(1);
            return false;
        };
        *free = Some(MeClient {
            addr,
            props,
            tx_creds: 0,
        });
        true
    }
    /// `mei_me_cl_del()` by address.
    pub fn remove(&mut self, addr: u8) {
        for s in &mut self.slots {
            if s.is_some_and(|c| c.addr == addr) {
                *s = None;
            }
        }
    }
    /// `mei_me_cl_by_id()`.
    #[must_use]
    pub fn by_addr(&self, addr: u8) -> Option<&MeClient> {
        self.slots.iter().flatten().find(|c| c.addr == addr)
    }
    /// The same, mutable.
    pub fn by_addr_mut(&mut self, addr: u8) -> Option<&mut MeClient> {
        self.slots.iter_mut().flatten().find(|c| c.addr == addr)
    }
    /// `mei_me_cl_by_uuid()`.
    #[must_use]
    pub fn by_uuid(&self, uuid: &Uuid) -> Option<&MeClient> {
        self.slots.iter().flatten().find(|c| c.props.uuid == *uuid)
    }
    /// Every client, in table order.
    pub fn iter(&self) -> impl Iterator<Item = &MeClient> {
        self.slots.iter().flatten()
    }
    /// How many clients the table holds.
    #[must_use]
    pub fn len(&self) -> usize {
        self.iter().count()
    }
    /// Is the table empty?
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// What a message about one host connection said; the owner of the
/// [`Connection`](crate::client::Connection) applies it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClientEvent {
    /// ME client address.
    pub me_addr: u8,
    /// Host client address (0 for a single-receive-buffer credit or a
    /// fixed-address client).
    pub host_addr: u8,
    /// What happened.
    pub kind: ClientEventKind,
}

/// The kinds of [`ClientEvent`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClientEventKind {
    /// `CLIENT_CONNECT_RES_CMD`.
    ConnectResponse(Status),
    /// `CLIENT_DISCONNECT_RES_CMD`.
    DisconnectResponse(Status),
    /// `CLIENT_DISCONNECT_REQ_CMD`: the ME disconnects the client; the
    /// host must answer ([`Controller::disconnect_reply`](crate::Controller::disconnect_reply)).
    DisconnectRequest,
    /// `MEI_FLOW_CONTROL_CMD`: one more message may be sent.
    FlowControl,
    /// `hbm_notification_response`.
    NotifyResponse {
        /// The outcome.
        status: Status,
        /// Answering a start (true) or a stop.
        start: bool,
    },
    /// `hbm_notification`: an event for the client.
    Notification,
}

/// Bus-level news from the handshake or the ME.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BusEvent {
    /// `MEI_HBM_STARTED`: enumeration finished.
    Started {
        /// The negotiated version.
        version: Version,
    },
    /// `MEI_HBM_ADD_CLIENT_REQ_CMD`: a client appeared (Linux rescans the
    /// bus); `added` is false when the table had no room.
    ClientAdded {
        /// Its address.
        me_addr: u8,
        /// Whether it is in the table.
        added: bool,
    },
    /// A connect answered `CLIENT_NOT_FOUND`: the client was removed from
    /// the table (Linux rescans the bus).
    ClientRemoved {
        /// Its address.
        me_addr: u8,
    },
    /// `ME_STOP_REQ_CMD`: the ME stops the bus; the host stop request was
    /// sent and the stop response will reset the link.
    MeStop,
    /// `MEI_PG_ISOLATION_ENTRY_RES_CMD`.
    PgIsolationEntry,
    /// `MEI_PG_ISOLATION_EXIT_REQ_CMD`: the ME left power gating.
    PgIsolationExit,
}

/// What [`Hbm::on_message`] decided.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Step {
    /// Send this next (directly: a handshake message does not wait for
    /// the host buffer to drain).
    pub send: Option<Request>,
    /// Report this.
    pub event: Option<Event>,
}

/// An event [`Step`] reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// For the bus.
    Bus(BusEvent),
    /// For one connection.
    Client(ClientEvent),
}

impl Step {
    const NONE: Self = Self {
        send: None,
        event: None,
    };
    const fn send(r: Request) -> Self {
        Self {
            send: Some(r),
            event: None,
        }
    }
    const fn bus(e: BusEvent) -> Self {
        Self {
            send: None,
            event: Some(Event::Bus(e)),
        }
    }
    const fn client(me_addr: u8, host_addr: u8, kind: ClientEventKind) -> Self {
        Self {
            send: None,
            event: Some(Event::Client(ClientEvent {
                me_addr,
                host_addr,
                kind,
            })),
        }
    }
}

/// The host bus protocol state, the negotiated version and features, and
/// the ME client table.
#[derive(Debug, Clone)]
pub struct Hbm<const N: usize> {
    state: HbmState,
    version: Version,
    features: Features,
    me_map: AddrMap,
    clients: MeClients<N>,
    want: u8,
}

impl<const N: usize> Hbm<N> {
    /// Idle, asking for the `HBM_CAP_*` capabilities in `want` when the
    /// version allows the capabilities message.
    #[must_use]
    pub const fn new(want: u8) -> Self {
        Self {
            state: HbmState::Idle,
            version: Version::new(0, 0),
            features: Features::NONE,
            me_map: AddrMap::EMPTY,
            clients: MeClients::new(),
            want,
        }
    }

    /// The protocol state.
    #[must_use]
    pub const fn state(&self) -> HbmState {
        self.state
    }
    /// The negotiated version (meaningful past `Starting`).
    #[must_use]
    pub const fn version(&self) -> Version {
        self.version
    }
    /// The negotiated features.
    #[must_use]
    pub const fn features(&self) -> Features {
        self.features
    }
    /// The ME client table.
    #[must_use]
    pub const fn clients(&self) -> &MeClients<N> {
        &self.clients
    }
    /// The ME client table, mutable (credits).
    pub const fn clients_mut(&mut self) -> &mut MeClients<N> {
        &mut self.clients
    }
    /// The addresses the enumeration response listed.
    #[must_use]
    pub const fn enumerated(&self) -> &AddrMap {
        &self.me_map
    }

    /// `mei_hbm_idle()`: ignore messages until the next start.
    pub const fn idle(&mut self) {
        self.state = HbmState::Idle;
    }

    /// `mei_hbm_reset()`: forget the clients, then idle.
    pub fn reset(&mut self) {
        self.clients.clear();
        self.me_map = AddrMap::EMPTY;
        self.features = Features::NONE;
        self.idle();
    }

    /// `mei_hbm_start_req()`: reset and return the version request. The
    /// caller sends it; if that fails it calls [`idle`](Self::idle).
    pub fn start(&mut self) -> Request {
        self.reset();
        self.state = HbmState::Starting;
        Request::HostVersion(Version::HOST)
    }

    /// `mei_hbm_enum_clients_req()`.
    fn enumerate(&mut self) -> Step {
        let mut flags = 0;
        if self.features.contains(Features::DC) {
            flags |= enum_flags::ALLOW_ADD;
        }
        if self.features.contains(Features::IE) {
            flags |= enum_flags::IMMEDIATE_ENUM;
        }
        self.state = HbmState::EnumClients;
        Step::send(Request::Enumerate(flags))
    }

    /// `mei_hbm_prop_req()`: ask about the next enumerated address at or
    /// above `from`, or finish.
    fn next_properties(&mut self, from: usize) -> Step {
        if let Some(a) = self.me_map.next_from(from) {
            Step::send(Request::Properties(a))
        } else {
            self.state = HbmState::Started;
            Step::bus(BusEvent::Started {
                version: self.version,
            })
        }
    }

    /// The state check every handshake response makes (`-EPROTO` on a
    /// mismatch).
    const fn expect(&self, state: HbmState, cmd: u8) -> Result<(), Error> {
        if self.state as u8 == state as u8 {
            Ok(())
        } else {
            Err(Error::Device(Fault::Protocol { cmd }))
        }
    }

    /// `mei_hbm_dispatch()` for one decoded message.
    pub fn on_message(&mut self, msg: &Message) -> Result<Step, Error> {
        // "ignore spurious message and prevent reset nesting"
        if self.state == HbmState::Idle {
            return Ok(Step::NONE);
        }
        let cmd = msg.cmd();
        Ok(match *msg {
            Message::VersionResponse { supported, me_max } => {
                self.expect(HbmState::Starting, cmd)?;
                self.version = if supported { Version::HOST } else { me_max };
                if !self.version.is_supported() {
                    // "version mismatch - stopping the driver"
                    self.state = HbmState::Stopped;
                    return Ok(Step::send(Request::HostStop {
                        reason: DRIVER_STOP_REQUEST,
                    }));
                }
                self.features = Features::for_version(self.version);
                if self.features.contains(Features::CAP) {
                    self.state = HbmState::CapSetup;
                    Step::send(Request::Capabilities(
                        self.want & (cap::VT | cap::CD | cap::GSC),
                    ))
                } else {
                    // No DMA ring is allocated: Linux's "running w/o dma ring".
                    self.features = self.features.without(Features::DR);
                    self.enumerate()
                }
            }
            Message::CapabilitiesResponse(granted) => {
                self.expect(HbmState::CapSetup, cmd)?;
                self.features = self.features.granted(granted).without(Features::DR);
                self.enumerate()
            }
            Message::EnumResponse(map) => {
                self.me_map = map;
                self.expect(HbmState::EnumClients, cmd)?;
                self.state = HbmState::ClientProperties;
                self.next_properties(0)
            }
            Message::PropertiesResponse {
                me_addr,
                status,
                props,
            } => {
                self.expect(HbmState::ClientProperties, cmd)?;
                if status == Status::CLIENT_NOT_FOUND {
                    // "failed to get properties of client": skip it.
                } else if !status.is_ok() {
                    return Err(Fault::Properties { me_addr, status }.into());
                } else {
                    self.clients.add(me_addr, props);
                }
                self.next_properties(usize::from(me_addr) + 1)
            }
            Message::AddClientRequest { me_addr, props } => {
                if self.state <= HbmState::EnumClients || self.state >= HbmState::Stopped {
                    return Err(Fault::Protocol { cmd }.into());
                }
                let added = self.clients.add(me_addr, props);
                Step {
                    send: Some(Request::AddClientResponse {
                        me_addr,
                        status: if added {
                            Status::SUCCESS
                        } else {
                            Status::REJECTED
                        },
                    }),
                    event: Some(Event::Bus(BusEvent::ClientAdded { me_addr, added })),
                }
            }
            Message::ConnectResponse {
                me_addr,
                host_addr,
                status,
            } => {
                if status == Status::CLIENT_NOT_FOUND {
                    self.clients.remove(me_addr);
                }
                Step::client(me_addr, host_addr, ClientEventKind::ConnectResponse(status))
            }
            Message::DisconnectResponse {
                me_addr,
                host_addr,
                status,
            } => Step::client(
                me_addr,
                host_addr,
                ClientEventKind::DisconnectResponse(status),
            ),
            Message::DisconnectRequest { me_addr, host_addr } => {
                Step::client(me_addr, host_addr, ClientEventKind::DisconnectRequest)
            }
            Message::FlowControl { me_addr, host_addr } => {
                // `mei_hbm_add_single_tx_flow_ctrl_creds()`: host address 0
                // credits a single-receive-buffer client as a whole.
                if host_addr == 0
                    && let Some(c) = self.clients.by_addr_mut(me_addr)
                    && c.props.single_recv_buf
                {
                    c.tx_creds = c.tx_creds.saturating_add(1);
                }
                Step::client(me_addr, host_addr, ClientEventKind::FlowControl)
            }
            Message::NotifyResponse {
                me_addr,
                host_addr,
                status,
                start,
            } => Step::client(
                me_addr,
                host_addr,
                ClientEventKind::NotifyResponse { status, start },
            ),
            Message::Notification { me_addr, host_addr } => {
                Step::client(me_addr, host_addr, ClientEventKind::Notification)
            }
            Message::PgIsolationEntryResponse => Step::bus(BusEvent::PgIsolationEntry),
            Message::PgIsolationExitRequest => Step::bus(BusEvent::PgIsolationExit),
            Message::StopResponse => {
                self.expect(HbmState::Stopped, cmd)?;
                // "hbm: stop response: resetting."
                return Err(Fault::Stopped.into());
            }
            Message::MeStopRequest { .. } => {
                self.state = HbmState::Stopped;
                Step {
                    send: Some(Request::HostStop {
                        reason: DRIVER_STOP_REQUEST,
                    }),
                    event: Some(Event::Bus(BusEvent::MeStop)),
                }
            }
            // Never requested: no DMA ring, no client DMA.
            Message::DmaSetupResponse(_) => return Err(Fault::Protocol { cmd }.into()),
            Message::ClientDmaResponse { .. } => Step::NONE,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::uuid::Uuid;

    fn props(n: u8) -> ClientProperties {
        ClientProperties {
            uuid: Uuid([n; 16]),
            max_connections: 1,
            max_msg_length: 512,
            ..ClientProperties::default()
        }
    }

    /// The whole handshake against a 2.2 ME with clients at 2 and 7.
    #[test]
    fn handshake_to_started() {
        let mut h = Hbm::<4>::new(cap::VT);
        assert_eq!(h.start(), Request::HostVersion(Version::HOST));
        let s = h
            .on_message(&Message::VersionResponse {
                supported: true,
                me_max: Version::new(2, 2),
            })
            .unwrap();
        assert_eq!(s.send, Some(Request::Capabilities(cap::VT)));
        let s = h
            .on_message(&Message::CapabilitiesResponse(cap::VT))
            .unwrap();
        assert_eq!(s.send, Some(Request::Enumerate(3)));
        assert!(h.features().contains(Features::VT));
        assert!(!h.features().contains(Features::DR));
        let mut map = AddrMap::EMPTY;
        map.insert(2);
        map.insert(7);
        let s = h.on_message(&Message::EnumResponse(map)).unwrap();
        assert_eq!(s.send, Some(Request::Properties(2)));
        let s = h
            .on_message(&Message::PropertiesResponse {
                me_addr: 2,
                status: Status::SUCCESS,
                props: props(2),
            })
            .unwrap();
        assert_eq!(s.send, Some(Request::Properties(7)));
        let s = h
            .on_message(&Message::PropertiesResponse {
                me_addr: 7,
                status: Status::CLIENT_NOT_FOUND,
                props: props(7),
            })
            .unwrap();
        assert_eq!(
            s.event,
            Some(Event::Bus(BusEvent::Started {
                version: Version::HOST
            }))
        );
        assert_eq!(h.state(), HbmState::Started);
        assert_eq!(h.clients().len(), 1);
        assert!(h.clients().by_uuid(&Uuid([2; 16])).is_some());
    }

    #[test]
    fn older_me_skips_capabilities_and_newer_is_stopped() {
        let mut h = Hbm::<4>::new(cap::VT);
        h.start();
        let s = h
            .on_message(&Message::VersionResponse {
                supported: false,
                me_max: Version::new(2, 0),
            })
            .unwrap();
        assert_eq!(s.send, Some(Request::Enumerate(3)));
        let mut h = Hbm::<4>::new(0);
        h.start();
        let s = h
            .on_message(&Message::VersionResponse {
                supported: false,
                me_max: Version::new(3, 0),
            })
            .unwrap();
        assert_eq!(s.send, Some(Request::HostStop { reason: 0 }));
        assert_eq!(h.state(), HbmState::Stopped);
        assert_eq!(
            h.on_message(&Message::StopResponse),
            Err(Error::Device(Fault::Stopped))
        );
    }

    #[test]
    fn out_of_order_is_a_protocol_error_and_idle_ignores() {
        let mut h = Hbm::<4>::new(0);
        assert_eq!(
            h.on_message(&Message::CapabilitiesResponse(0)),
            Ok(Step::NONE)
        );
        h.start();
        assert_eq!(
            h.on_message(&Message::EnumResponse(AddrMap::EMPTY)),
            Err(Error::Device(Fault::Protocol { cmd: 0x84 }))
        );
    }

    #[test]
    fn table_full_counts_dropped_and_single_buffer_credits() {
        let mut c = MeClients::<1>::new();
        assert!(c.add(1, props(1)));
        assert!(!c.add(2, props(2)));
        assert_eq!(c.dropped, 1);
        // Same UUID replaces.
        assert!(c.add(3, props(1)));
        assert_eq!(c.by_addr(3).unwrap().addr, 3);

        let mut h = Hbm::<2>::new(0);
        h.start();
        h.state = HbmState::Started;
        let mut p = props(5);
        p.single_recv_buf = true;
        h.clients.add(5, p);
        h.on_message(&Message::FlowControl {
            me_addr: 5,
            host_addr: 0,
        })
        .unwrap();
        assert_eq!(h.clients().by_addr(5).unwrap().tx_creds, 1);
    }
}
