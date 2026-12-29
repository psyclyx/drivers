//! # halos-mei-model
//!
//! A software Intel ME behind the MEI (HECI) register interface,
//! implementing [`sim::Device`]:
//!
//! * the two circular buffers: the host writes slots through `H_CB_WW`
//!   (advancing `H_CBWP`, overrunning a full buffer is counted and dropped),
//!   the firmware consumes them after `H_IG` (advancing `H_CBRP` and
//!   raising `H_IS`); the firmware writes whole fragments into its own
//!   buffer as room allows and the host reads them through `ME_CB_RW`
//!   (advancing `ME_CBRP_HRA`);
//! * `H_CSR` semantics: `H_IS`/`H_D0I3C_IS` write-one-to-clear, `H_IG` a
//!   pulse, `H_RST` resetting the link (both buffers flushed, `ME_RDY` and
//!   `H_RDY` dropped), the ME becoming ready after
//!   [`ModelConfig::ready_latency`] with an interrupt, `H_RDY` from the
//!   host opening the bus;
//! * the firmware's half of HBM: version (answering `host_version_supported`
//!   by comparing with its own maximum), capabilities, enumeration,
//!   properties, connect/disconnect with per-client connection limits,
//!   flow control in both directions (one host credit per message, one
//!   firmware credit granted on connect and after each message consumed,
//!   per connection or, for a single-receive-buffer client, per client),
//!   notifications, PGI entry, stop;
//! * firmware clients ([`App`]): an echo, an MKHI client answering
//!   `GEN_GET_FW_VERSION`, and a sink; fixed-address clients talk without a
//!   connection or credits;
//! * `H_D0I3C`: a request sets `CIP`, completes after
//!   [`ModelConfig::d0i3_latency`] and raises `H_D0I3C_IS` when `IR` asked;
//! * configuration space ([`pci_config`]) with the firmware status
//!   registers;
//! * faults ([`Fault`], [`MeiModel::inject`]) and firmware-initiated events
//!   ([`MeiModel::me_reset`], [`MeiModel::fw_disconnect`],
//!   [`MeiModel::me_stop`], [`MeiModel::add_client`], [`MeiModel::notify`]),
//!   and surprise removal ([`MeiModel::vanish`]).
//!
//! The model decodes with `mei::wire` and the driver's register names;
//! its behaviour is written here, from the firmware's side.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::VecDeque;
use std::time::Duration;

use hw::Instant;
use hw::pci::{PciId, vendor};
use mei::regs::cfg::{
    PCI_CFG_HFS_1, PCI_CFG_HFS_2, PCI_CFG_HFS_3, PCI_CFG_HFS_4, PCI_CFG_HFS_5, PCI_CFG_HFS_6,
};
use mei::regs::{D0i3c, H_CB_WW, H_CSR, H_D0I3C, H_HPG_CSR, Hcsr, ME_CB_RW, ME_CSR_HA, ME_TRC};
use mei::wire::hbm::{ClientProperties, Message, Request, Status, Version};
use mei::wire::hdr::MsgHdr;
use mei::wire::{AddrMap, Uuid};
use sim::pci::ConfigBytes;
use sim::{Ctx, Device, Presence, Width};

/// The echo client's UUID (made up).
pub const ECHO_UUID: Uuid = Uuid::le(
    0x6d6f_6465,
    0x6c65,
    0x6368,
    [0x6f, 0x63, 0x6c, 0x69, 0x65, 0x6e, 0x74, 0x31],
);
/// The single-receive-buffer echo client's UUID (made up).
pub const SRB_UUID: Uuid = Uuid::le(
    0x6d6f_6465,
    0x6c65,
    0x7372,
    [0x62, 0x63, 0x6c, 0x69, 0x65, 0x6e, 0x74, 0x32],
);
/// The sink client's UUID (made up).
pub const SINK_UUID: Uuid = Uuid::le(
    0x6d6f_6465,
    0x6c73,
    0x696e,
    [0x6b, 0x63, 0x6c, 0x69, 0x65, 0x6e, 0x74, 0x33],
);

/// `MKHI_GEN_GROUP_ID`.
pub const MKHI_GEN_GROUP_ID: u8 = 0xff;
/// `MKHI_GEN_GET_FW_VERSION_CMD`.
pub const MKHI_GEN_GET_FW_VERSION_CMD: u8 = 0x02;

/// What a firmware client does with a message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum App {
    /// Answers every message with the same bytes.
    Echo,
    /// MKHI: `GEN_GET_FW_VERSION` answered with the firmware version
    /// blocks (`struct mkhi_fw_ver_block`), anything else with result 0x89.
    Mkhi,
    /// Consumes and never answers.
    Sink,
}

/// One firmware client.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwClient {
    /// Its ME address.
    pub addr: u8,
    /// Its properties (fixed address, connections, MTU, ..).
    pub props: ClientProperties,
    /// Its behaviour.
    pub app: App,
}

/// What the ME is and how fast it reacts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// PCI device id (`8086:xxxx`); the default is Tiger Lake LP (`0xa0e0`).
    pub device_id: u16,
    /// Host buffer depth in slots (`H_CBD`).
    pub hbuf_depth: u8,
    /// ME buffer depth in slots (`ME_CBD_HRA`).
    pub me_depth: u8,
    /// The newest HBM version the firmware speaks.
    pub version: Version,
    /// The `HBM_CAP_*` bits the firmware grants when asked.
    pub capabilities: u8,
    /// The clients.
    pub clients: Vec<FwClient>,
    /// Link reset to `ME_RDY`.
    pub ready_latency: Duration,
    /// `H_IG` to the firmware consuming the host buffer.
    pub fw_latency: Duration,
    /// `H_D0I3C` request to completion.
    pub d0i3_latency: Duration,
    /// `PCI_CFG_HFS_1..6`.
    pub hfs: [u32; 6],
    /// `ME_PGIC_HRA`.
    pub pgic: bool,
    /// The MKHI firmware version blocks: `(platform, major, minor, hotfix, buildno)`.
    pub fw_version: [(u8, u8, u16, u16, u16); 3],
}

impl ModelConfig {
    /// `HFS_1` of a healthy client SKU: normal working state, init
    /// complete, D0i3 supported.
    pub const HFS_1: u32 = 0x9000_0245;
}

impl Default for ModelConfig {
    fn default() -> Self {
        let props = |uuid, fixed: u8, conns, mtu, srb| ClientProperties {
            uuid,
            protocol_version: 1,
            max_connections: conns,
            fixed_address: fixed,
            single_recv_buf: srb,
            vt_supported: true,
            max_msg_length: mtu,
        };
        Self {
            device_id: 0xa0e0,
            hbuf_depth: 128,
            me_depth: 128,
            version: Version::new(2, 2),
            capabilities: mei::wire::hbm::cap::VT,
            clients: vec![
                FwClient {
                    addr: 3,
                    props: props(ECHO_UUID, 0, 2, 4096, false),
                    app: App::Echo,
                },
                FwClient {
                    addr: 5,
                    props: props(SRB_UUID, 0, 2, 256, true),
                    app: App::Echo,
                },
                FwClient {
                    addr: 7,
                    props: props(Uuid::MKHIF_FIX, 7, 1, 512, false),
                    app: App::Mkhi,
                },
                FwClient {
                    addr: 9,
                    props: props(SINK_UUID, 0, 1, 64, false),
                    app: App::Sink,
                },
            ],
            ready_latency: Duration::from_micros(300),
            fw_latency: Duration::from_micros(20),
            d0i3_latency: Duration::from_micros(200),
            hfs: [Self::HFS_1, 0x8611_0126, 0x0000_0030, 0, 0, 0],
            pgic: false,
            fw_version: [
                (0, 15, 0, 30, 2164),
                (0, 15, 0, 30, 2164),
                (0, 15, 0, 30, 2164),
            ],
        }
    }
}

/// A fault to inject. Faults stay until [`MeiModel::clear_faults`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The ME never becomes ready after a link reset.
    NeverReady,
    /// Requests with this HBM command byte get no answer.
    DropHbm(u8),
    /// Every connect is answered with this status.
    ConnectStatus(Status),
    /// The firmware stops consuming the host buffer.
    Stall,
    /// The firmware never grants send credits.
    NoCredits,
    /// The next message to the host has reserved header bits set.
    CorruptNextHeader,
    /// The ME buffer's write pointer jumps past its depth (overflow).
    BadPointers,
    /// `H_D0I3C` changes complete without raising `H_D0I3C_IS`.
    SilentD0i3,
    /// The version response says the host.s version is not supported
    /// (`host_version_supported = 0`), offering the firmware.s maximum.
    RejectHostVersion,
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Link resets (`H_RST` raised).
    pub resets: u64,
    /// HBM requests received.
    pub hbm_requests: u64,
    /// Client messages received whole.
    pub client_messages: u64,
    /// Client fragments received.
    pub client_fragments: u64,
    /// Fragments written to the ME buffer.
    pub fragments_to_host: u64,
    /// Host writes to a full host buffer.
    pub overruns: u64,
    /// Client messages dropped (no connection, no credit, over MTU).
    pub dropped: u64,
    /// D0i3 entries completed.
    pub d0i3_entries: u64,
}

/// One firmware-side connection.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Conn {
    me: u8,
    host: u8,
    /// Host read credits (the host's flow-control grants).
    rx_credits: u32,
    /// Messages for the host, waiting for a credit.
    outbox: VecDeque<Vec<u8>>,
    /// A message from the host being reassembled.
    inbox: Vec<u8>,
}

/// The ME.
#[derive(Debug, Clone)]
pub struct MeiModel {
    cfg: ModelConfig,
    faults: Vec<Fault>,
    /// Counters.
    pub stats: Stats,
    /// Every HBM request received, decoded.
    pub hbm_log: Vec<Request>,
    /// Every complete client message received, as `(me, host, bytes)`.
    pub messages: Vec<(u8, u8, Vec<u8>)>,
    // H_CSR
    h_ie: bool,
    h_is: bool,
    h_rdy: bool,
    h_rst: bool,
    h_d0i3_ie: bool,
    h_d0i3_is: bool,
    h_cb: VecDeque<u32>,
    h_rp: u8,
    h_wp: u8,
    // ME side
    me_rdy: bool,
    me_cb: VecDeque<u32>,
    me_rp: u8,
    me_wp: u8,
    /// Whole fragments waiting for room in the ME buffer.
    to_host: VecDeque<Vec<u32>>,
    ready_at: Option<Instant>,
    consume_at: Option<Instant>,
    // HBM
    hbm_up: bool,
    conns: Vec<Conn>,
    /// Fixed-address clients' reassembly, keyed by ME address.
    fixed_inbox: Vec<(u8, Vec<u8>)>,
    /// Single-receive-buffer clients' firmware credit outstanding.
    srb_credit: Vec<u8>,
    // D0i3
    d0i3: D0i3c,
    d0i3_at: Option<Instant>,
    hpg: u32,
    bus: Presence,
}

impl MeiModel {
    /// An ME in reset, waiting for the host's link reset.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            faults: Vec::new(),
            stats: Stats::default(),
            hbm_log: Vec::new(),
            messages: Vec::new(),
            h_ie: false,
            h_is: false,
            h_rdy: false,
            h_rst: false,
            h_d0i3_ie: false,
            h_d0i3_is: false,
            h_cb: VecDeque::new(),
            h_rp: 0,
            h_wp: 0,
            // Firmware left the ME ready (as after boot).
            me_rdy: true,
            me_cb: VecDeque::new(),
            me_rp: 0,
            me_wp: 0,
            to_host: VecDeque::new(),
            ready_at: None,
            consume_at: None,
            hbm_up: false,
            conns: Vec::new(),
            fixed_inbox: Vec::new(),
            srb_credit: Vec::new(),
            d0i3: D0i3c(0),
            d0i3_at: None,
            hpg: 0,
            bus: Presence::new(0x1000),
        }
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject `f`.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }
    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }
    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }
    /// Surprise removal: every read is all ones from now on.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// Open connections as `(me, host)`.
    #[must_use]
    pub fn connections(&self) -> Vec<(u8, u8)> {
        self.conns.iter().map(|c| (c.me, c.host)).collect()
    }
    /// Is the device in D0i3?
    #[must_use]
    pub const fn in_d0i3(&self) -> bool {
        self.d0i3.0 & 4 != 0 && self.d0i3_at.is_none()
    }

    /// The ME resets itself: `ME_RDY` drops (the host sees "FW not ready")
    /// and returns after `ready_latency`.
    pub fn me_reset(&mut self, now: Instant) {
        self.me_rdy = false;
        self.hbm_up = false;
        self.conns.clear();
        self.to_host.clear();
        self.ready_at = Some(now + self.cfg.ready_latency);
    }
    /// The firmware disconnects `(me, host)` (`CLIENT_DISCONNECT_REQ_CMD`).
    pub fn fw_disconnect(&mut self, me: u8, host: u8) {
        self.send_hbm(&Message::DisconnectRequest {
            me_addr: me,
            host_addr: host,
        });
        self.pump();
    }
    /// The firmware stops the bus (`ME_STOP_REQ_CMD`).
    pub fn me_stop(&mut self) {
        self.send_hbm(&Message::MeStopRequest { reason: 0 });
        self.pump();
    }
    /// A client appears (`MEI_HBM_ADD_CLIENT_REQ_CMD`).
    pub fn add_client(&mut self, c: FwClient) {
        self.cfg.clients.push(c);
        self.send_hbm(&Message::AddClientRequest {
            me_addr: c.addr,
            props: c.props,
        });
        self.pump();
    }
    /// An asynchronous notification for `(me, host)`.
    pub fn notify(&mut self, me: u8, host: u8) {
        self.send_hbm(&Message::Notification {
            me_addr: me,
            host_addr: host,
        });
        self.pump();
    }
    /// A client message to the host, unsolicited (a fixed-address client's
    /// event, or a second answer).
    pub fn push_to_host(&mut self, me: u8, host: u8, bytes: &[u8]) {
        self.queue_client(me, host, bytes.to_vec());
        self.pump();
    }

    fn client(&self, addr: u8) -> Option<FwClient> {
        self.cfg.clients.iter().copied().find(|c| c.addr == addr)
    }

    // --------------------------------------------------------------
    // Registers
    // --------------------------------------------------------------

    fn read_hcsr(&self) -> u32 {
        u32::from(self.h_ie)
            | u32::from(self.h_is) << 1
            | u32::from(self.h_rdy) << 3
            | u32::from(self.h_rst) << 4
            | u32::from(self.h_d0i3_ie) << 5
            | u32::from(self.h_d0i3_is) << 6
            | u32::from(self.h_rp) << 8
            | u32::from(self.h_wp) << 16
            | u32::from(self.cfg.hbuf_depth) << 24
    }

    fn read_mecsr(&self) -> u32 {
        let wp = if self.has(Fault::BadPointers) {
            self.me_rp.wrapping_add(self.cfg.me_depth).wrapping_add(1)
        } else {
            self.me_wp
        };
        u32::from(self.me_rdy) << 3
            | u32::from(self.ready_at.is_some()) << 4
            | u32::from(self.cfg.pgic) << 6
            | u32::from(self.me_rp) << 8
            | u32::from(wp) << 16
            | u32::from(self.cfg.me_depth) << 24
    }

    fn write_hcsr(&mut self, v: u32, now: Instant) {
        let h = Hcsr(v);
        self.h_ie = h.is_set(Hcsr::H_IE);
        self.h_d0i3_ie = h.is_set(Hcsr::H_D0I3C_IE);
        if h.is_set(Hcsr::H_IS) {
            self.h_is = false;
        }
        if h.is_set(Hcsr::H_D0I3C_IS) {
            self.h_d0i3_is = false;
        }
        let rst = h.is_set(Hcsr::H_RST);
        if rst && !self.h_rst {
            self.link_reset(now);
        }
        self.h_rst = rst;
        // H_RDY reads back what the host wrote, except through a reset.
        self.h_rdy = h.is_set(Hcsr::H_RDY) && !rst;
        if self.h_rdy && self.me_rdy && !self.hbm_up && !rst {
            // The host is ready: the bus is open for HBM.
            self.hbm_up = true;
        }
        if h.is_set(Hcsr::H_IG) && !rst && self.consume_at.is_none() && !self.has(Fault::Stall) {
            self.consume_at = Some(now + self.cfg.fw_latency);
        }
        self.pump();
    }

    /// The host asserted `H_RST`: everything on the link is gone.
    fn link_reset(&mut self, now: Instant) {
        self.stats.resets += 1;
        self.me_rdy = false;
        self.h_rdy = false;
        self.hbm_up = false;
        self.h_cb.clear();
        self.me_cb.clear();
        self.h_rp = 0;
        self.h_wp = 0;
        self.me_rp = 0;
        self.me_wp = 0;
        self.to_host.clear();
        self.conns.clear();
        self.fixed_inbox.clear();
        self.srb_credit.clear();
        self.consume_at = None;
        self.ready_at = if self.has(Fault::NeverReady) {
            None
        } else {
            Some(now + self.cfg.ready_latency)
        };
    }

    fn write_d0i3c(&mut self, v: u32, now: Instant) {
        let want = D0i3c(v);
        let before = self.d0i3.is_set(D0i3c::I3);
        self.d0i3 = want.with(D0i3c::CIP, 0);
        if want.is_set(D0i3c::I3) != before {
            self.d0i3 = self.d0i3.with(D0i3c::CIP, 1);
            self.d0i3_at = Some(now + self.cfg.d0i3_latency);
        }
    }

    fn advance(&mut self, now: Instant) -> Option<Instant> {
        if self.ready_at.is_some_and(|t| t <= now) {
            self.ready_at = None;
            self.me_rdy = true;
            // The ME interrupts the host once ready.
            self.h_is = true;
        }
        if self.consume_at.is_some_and(|t| t <= now) {
            self.consume_at = None;
            self.consume();
        }
        if self.d0i3_at.is_some_and(|t| t <= now) {
            self.d0i3_at = None;
            self.d0i3 = self.d0i3.with(D0i3c::CIP, 0);
            if self.d0i3.is_set(D0i3c::I3) {
                self.stats.d0i3_entries += 1;
            }
            if self.d0i3.is_set(D0i3c::IR) && !self.has(Fault::SilentD0i3) {
                self.h_d0i3_is = true;
            }
        }
        [self.ready_at, self.consume_at, self.d0i3_at]
            .into_iter()
            .flatten()
            .min()
    }

    // --------------------------------------------------------------
    // Firmware: the host buffer
    // --------------------------------------------------------------

    /// Take every whole message out of the host buffer.
    fn consume(&mut self) {
        if !self.me_rdy {
            return;
        }
        let mut took = false;
        while let Some(&raw) = self.h_cb.front() {
            let hdr = MsgHdr(raw);
            let slots = 1 + hdr.length().div_ceil(4);
            if self.h_cb.len() < slots {
                break;
            }
            let words: Vec<u32> = self.h_cb.drain(..slots).collect();
            self.h_rp = self.h_rp.wrapping_add(slots as u8);
            took = true;
            let bytes: Vec<u8> = words[1..].iter().flat_map(|w| w.to_le_bytes()).collect();
            let body = &bytes[..hdr.length()];
            if hdr.is_hbm() {
                self.on_hbm(body);
            } else {
                self.on_client(hdr, body);
            }
        }
        if took && self.h_rdy {
            // The buffer drained: tell the host.
            self.h_is = true;
        }
        self.pump();
    }

    fn on_hbm(&mut self, body: &[u8]) {
        if !self.hbm_up {
            return;
        }
        let Ok(req) = Request::decode(body) else {
            return;
        };
        self.stats.hbm_requests += 1;
        self.hbm_log.push(req);
        if self.has(Fault::DropHbm(req.cmd())) {
            return;
        }
        let rsp = match req {
            Request::HostVersion(v) => Some(Message::VersionResponse {
                supported: v <= self.cfg.version && !self.has(Fault::RejectHostVersion),
                me_max: self.cfg.version,
            }),
            Request::Capabilities(want) => {
                Some(Message::CapabilitiesResponse(want & self.cfg.capabilities))
            }
            Request::Enumerate(_) => {
                let mut m = AddrMap::EMPTY;
                for c in &self.cfg.clients {
                    m.insert(c.addr);
                }
                Some(Message::EnumResponse(m))
            }
            Request::Properties(a) => Some(match self.client(a) {
                Some(c) => Message::PropertiesResponse {
                    me_addr: a,
                    status: Status::SUCCESS,
                    props: c.props,
                },
                None => Message::PropertiesResponse {
                    me_addr: a,
                    status: Status::CLIENT_NOT_FOUND,
                    props: ClientProperties::default(),
                },
            }),
            Request::Connect { me_addr, host_addr } => {
                let status = self.connect(me_addr, host_addr);
                self.send_hbm(&Message::ConnectResponse {
                    me_addr,
                    host_addr,
                    status,
                });
                if status.is_ok() {
                    self.grant(me_addr, host_addr);
                }
                None
            }
            Request::Disconnect { me_addr, host_addr } => {
                let had = self.conns.len();
                self.conns
                    .retain(|c| !(c.me == me_addr && c.host == host_addr));
                Some(Message::DisconnectResponse {
                    me_addr,
                    host_addr,
                    status: if had == self.conns.len() {
                        Status::CLIENT_NOT_FOUND
                    } else {
                        Status::SUCCESS
                    },
                })
            }
            Request::DisconnectResponse { me_addr, host_addr } => {
                self.conns
                    .retain(|c| !(c.me == me_addr && c.host == host_addr));
                None
            }
            Request::FlowControl { me_addr, host_addr } => {
                if let Some(c) = self
                    .conns
                    .iter_mut()
                    .find(|c| c.me == me_addr && c.host == host_addr)
                {
                    c.rx_credits += 1;
                }
                None
            }
            Request::Notify {
                me_addr,
                host_addr,
                start,
            } => Some(Message::NotifyResponse {
                me_addr,
                host_addr,
                status: Status::SUCCESS,
                start,
            }),
            Request::PgIsolationEntry => Some(Message::PgIsolationEntryResponse),
            Request::PgIsolationExitResponse | Request::AddClientResponse { .. } => None,
            Request::HostStop { .. } => Some(Message::StopResponse),
        };
        if let Some(m) = rsp {
            self.send_hbm(&m);
        }
    }

    fn connect(&mut self, me: u8, host: u8) -> Status {
        if let Some(s) = self.faults.iter().find_map(|f| match f {
            Fault::ConnectStatus(s) => Some(*s),
            _ => None,
        }) {
            return s;
        }
        let Some(c) = self.client(me) else {
            return Status::CLIENT_NOT_FOUND;
        };
        if c.props.fixed_address != 0 {
            return Status::NOT_ALLOWED;
        }
        if self.conns.iter().any(|k| k.me == me && k.host == host) {
            return Status::ALREADY_EXISTS;
        }
        if self.conns.iter().filter(|k| k.me == me).count() >= usize::from(c.props.max_connections)
        {
            return Status::REJECTED;
        }
        self.conns.push(Conn {
            me,
            host,
            rx_credits: 0,
            outbox: VecDeque::new(),
            inbox: Vec::new(),
        });
        Status::SUCCESS
    }

    /// Give the host one send credit for `(me, host)`: per connection, or
    /// for a single-receive-buffer client once for the client.
    fn grant(&mut self, me: u8, host: u8) {
        if self.has(Fault::NoCredits) {
            return;
        }
        let Some(c) = self.client(me) else { return };
        if c.props.single_recv_buf {
            if !self.srb_credit.contains(&me) {
                self.srb_credit.push(me);
                self.send_hbm(&Message::FlowControl {
                    me_addr: me,
                    host_addr: 0,
                });
            }
        } else {
            self.send_hbm(&Message::FlowControl {
                me_addr: me,
                host_addr: host,
            });
        }
    }

    fn on_client(&mut self, hdr: MsgHdr, body: &[u8]) {
        self.stats.client_fragments += 1;
        let (me, host) = (hdr.me_addr(), hdr.host_addr());
        let Some(client) = self.client(me) else {
            self.stats.dropped += 1;
            return;
        };
        // An extended header (a vtag) is the firmware's to strip.
        let body = if hdr.extended() {
            if let Ok(e) = mei::wire::ext::parse(body) {
                &body[e.len..]
            } else {
                self.stats.dropped += 1;
                return;
            }
        } else {
            body
        };
        let whole = if hdr.is_fixed() {
            let i = if let Some(i) = self.fixed_inbox.iter().position(|(a, _)| *a == me) {
                i
            } else {
                self.fixed_inbox.push((me, Vec::new()));
                self.fixed_inbox.len() - 1
            };
            self.fixed_inbox[i].1.extend_from_slice(body);
            hdr.complete()
                .then(|| std::mem::take(&mut self.fixed_inbox[i].1))
        } else {
            let Some(c) = self.conns.iter_mut().find(|c| c.me == me && c.host == host) else {
                self.stats.dropped += 1;
                return;
            };
            c.inbox.extend_from_slice(body);
            hdr.complete().then(|| std::mem::take(&mut c.inbox))
        };
        let Some(msg) = whole else { return };
        if msg.len() > client.props.max_msg_length as usize {
            self.stats.dropped += 1;
            return;
        }
        self.stats.client_messages += 1;
        self.messages.push((me, host, msg.clone()));
        if !hdr.is_fixed() {
            // The message was consumed: the host may send another.
            if client.props.single_recv_buf {
                self.srb_credit.retain(|&a| a != me);
            }
            self.grant(me, host);
        }
        if let Some(reply) = self.run(client, &msg) {
            self.queue_client(me, host, reply);
        }
    }

    fn run(&self, client: FwClient, msg: &[u8]) -> Option<Vec<u8>> {
        match client.app {
            App::Echo => Some(msg.to_vec()),
            App::Sink => None,
            App::Mkhi => {
                let (group, cmd) = (msg.first().copied()?, msg.get(1).copied()? & 0x7f);
                let mut rsp = vec![group, cmd | 0x80, 0, 0];
                if group == MKHI_GEN_GROUP_ID && cmd == MKHI_GEN_GET_FW_VERSION_CMD {
                    for (platform, major, minor, hotfix, build) in self.cfg.fw_version {
                        rsp.extend_from_slice(&minor.to_le_bytes());
                        rsp.push(major);
                        rsp.push(platform);
                        rsp.extend_from_slice(&build.to_le_bytes());
                        rsp.extend_from_slice(&hotfix.to_le_bytes());
                    }
                } else {
                    rsp[3] = 0x89;
                }
                Some(rsp)
            }
        }
    }

    // --------------------------------------------------------------
    // Firmware: the ME buffer
    // --------------------------------------------------------------

    fn queue_client(&mut self, me: u8, host: u8, msg: Vec<u8>) {
        if host == 0 {
            self.queue_fragments(me, 0, &msg);
        } else if let Some(c) = self.conns.iter_mut().find(|c| c.me == me && c.host == host) {
            c.outbox.push_back(msg);
        } else {
            self.stats.dropped += 1;
        }
    }

    fn send_hbm(&mut self, m: &Message) {
        let (b, n) = m.encode();
        let mut words = vec![MsgHdr::hbm(n as u16).0];
        words.extend(b[..n].chunks(4).map(|c| {
            let mut s = [0u8; 4];
            s[..c.len()].copy_from_slice(c);
            u32::from_le_bytes(s)
        }));
        self.to_host.push_back(words);
    }

    /// Split a client message into fragments that fit the ME buffer.
    fn queue_fragments(&mut self, me: u8, host: u8, msg: &[u8]) {
        let max = (usize::from(self.cfg.me_depth) * 4 - 4).min(0x1ff);
        let mut chunks: Vec<&[u8]> = msg.chunks(max).collect();
        if chunks.is_empty() {
            chunks.push(&[]);
        }
        let n = chunks.len();
        for (i, c) in chunks.into_iter().enumerate() {
            let mut words = vec![MsgHdr::new(me, host, c.len() as u16, i + 1 == n).0];
            words.extend(c.chunks(4).map(|c| {
                let mut s = [0u8; 4];
                s[..c.len()].copy_from_slice(c);
                u32::from_le_bytes(s)
            }));
            self.to_host.push_back(words);
        }
    }

    /// Move whatever may go to the host into the ME buffer: credited
    /// connection messages, then whole fragments while they fit.
    fn pump(&mut self) {
        if !self.me_rdy || !self.hbm_up {
            return;
        }
        let mut ready = Vec::new();
        for c in &mut self.conns {
            while c.rx_credits > 0 {
                let Some(m) = c.outbox.pop_front() else { break };
                c.rx_credits -= 1;
                ready.push((c.me, c.host, m));
            }
        }
        for (me, host, m) in ready {
            self.queue_fragments(me, host, &m);
        }
        let mut wrote = false;
        while let Some(f) = self.to_host.front() {
            let free = usize::from(self.cfg.me_depth) - self.me_cb.len();
            if f.len() > free {
                break;
            }
            let mut f = self.to_host.pop_front().unwrap_or_default();
            if self.faults.contains(&Fault::CorruptNextHeader) {
                self.faults.retain(|x| *x != Fault::CorruptNextHeader);
                f[0] |= 1 << 25;
            }
            self.me_wp = self.me_wp.wrapping_add(f.len() as u8);
            self.me_cb.extend(f);
            self.stats.fragments_to_host += 1;
            wrote = true;
        }
        if wrote {
            self.h_is = true;
        }
    }
}

impl Device for MeiModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        sim::catch_up(self, cx);
        let v = match offset {
            o if o == H_CB_WW.offset => 0,
            o if o == H_CSR.offset => self.read_hcsr(),
            o if o == ME_CB_RW.offset => {
                // Reading an empty buffer returns zero and moves nothing.
                match self.me_cb.pop_front() {
                    Some(v) => {
                        self.me_rp = self.me_rp.wrapping_add(1);
                        v
                    }
                    None => 0,
                }
            }
            o if o == ME_CSR_HA.offset => self.read_mecsr(),
            o if o == H_HPG_CSR.offset => self.hpg,
            o if o == ME_TRC.offset => 0,
            o if o == H_D0I3C.offset => self.d0i3.0,
            _ => 0,
        };
        u64::from(v)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.bus.accepts(offset, width) {
            return;
        }
        sim::catch_up(self, cx);
        let now = cx.now();
        let v = value as u32;
        match offset {
            o if o == H_CB_WW.offset => {
                if self.h_cb.len() >= usize::from(self.cfg.hbuf_depth) || self.h_rst {
                    self.stats.overruns += 1;
                } else {
                    self.h_cb.push_back(v);
                    self.h_wp = self.h_wp.wrapping_add(1);
                }
            }
            o if o == H_CSR.offset => self.write_hcsr(v, now),
            o if o == H_HPG_CSR.offset => self.hpg = v,
            o if o == H_D0I3C.offset => self.write_d0i3c(v, now),
            _ => {}
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.advance(now)
    }

    fn irq_asserted(&self) -> bool {
        (self.h_ie && self.h_is) || (self.h_d0i3_ie && self.h_d0i3_is)
    }
}

/// Configuration space of the ME function: `8086:device_id`, class
/// `0x078000` (simple communication controller, other), with the firmware
/// status registers.
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ConfigBytes {
    let c = ConfigBytes::new()
        .with_id(PciId::new(vendor::INTEL, cfg.device_id))
        .with_class(0x07_8000);
    for (off, v) in [
        PCI_CFG_HFS_1,
        PCI_CFG_HFS_2,
        PCI_CFG_HFS_3,
        PCI_CFG_HFS_4,
        PCI_CFG_HFS_5,
        PCI_CFG_HFS_6,
    ]
    .into_iter()
    .zip(cfg.hfs)
    {
        c.set32(off, v);
    }
    c
}
