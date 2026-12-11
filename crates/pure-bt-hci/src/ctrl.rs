//! The control path: configuration, the command channel and the
//! controller bring-up of `net/bluetooth/hci_sync.c`, and the
//! discovery/connection procedures, as `async fn`s on [`Controller`].
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `hci_alloc_dev` + `hci_register_dev` (no I/O) |
//! | [`Controller::open`] | `hci_dev_open_sync` up to `hdev->open` |
//! | [`Controller::init`] | `hci_dev_init_sync` after `hdev->setup`: `hci_init_sync` (stages 1–4) or `hci_unconf_init_sync` |
//! | [`Controller::command`], [`run`](Controller::run) | `__hci_cmd_sync`, `__hci_cmd_sync_status` |
//! | [`Controller::command_event`] | `__hci_cmd_sync_ev` / `__hci_cmd_sync_status_sk` with an event |
//! | [`Controller::close`] | `hci_dev_close_sync` (Reset with `RESET_ON_CLOSE`, `hdev->close`) |
//! | [`Controller::recover`] | `hci_error_reset` (close + open after a hardware error) |
//! | [`Controller::inquiry`] | `hci_inquiry` (ioctl): `hci_inquiry_sync` + wait for Inquiry Complete |
//! | [`Controller::le_scan`] | `hci_active_scan_sync`'s legacy path: scan parameters, enable, collect, disable |
//! | [`Controller::create_connection`] | `hci_acl_create_conn_sync` |
//! | [`Controller::le_create_connection`] | `hci_le_create_conn_sync` (legacy command) |
//! | [`Controller::disconnect`] | `hci_disconnect_sync` |
//!
//! The data path ([`Controller::poll`], [`send_data`](Controller::send_data))
//! never waits.

use core::time::Duration;

use pure_hw::{Hal, Segment, log, wait::wait_for};

use crate::error::{Error, Invalid, Result, Unsupported, Wait};
use crate::flow::{CmdFlow, DataFlow, LinkType, SendError};
use crate::info::{ControllerInfo, ERR_REMOTE_USER_TERM};
use crate::init::{self, Host};
use crate::quirks::{BROKEN_TABLE, Quirks};
use crate::transport::{Packet, Transport, XportError};
use crate::wire::cmd::{
    self, CreateConn, Disconnect, Inquiry, LeCreateConn, LeScanEnable, LeScanParam,
};
use crate::wire::data::{AclHeader, IsoHeader, ScoHeader};
use crate::wire::event::{
    self, AdvReport, ConnComplete, Event, InquiryResponse, LeConnComplete, LeEvent, MAX_AD_LENGTH,
};
use crate::wire::{BdAddr, COMMAND_HDR_SIZE, MAX_COMMAND_PLEN, Opcode, PacketType, encode_command};

/// Every bounded wait and fixed delay, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// A command's Command Complete/Status (`HCI_CMD_TIMEOUT`, 2 s).
    pub cmd: Duration,
    /// Commands a vendor setup sends during bring-up
    /// (`HCI_INIT_TIMEOUT`, 10 s; `__hci_reset_sync`).
    pub init_cmd: Duration,
    /// Command credits stuck at zero (`HCI_NCMD_TIMEOUT`, 4 s).
    pub ncmd: Duration,
    /// A BR/EDR connection attempt (`HCI_ACL_CONN_TIMEOUT`, 20 s).
    pub acl_conn: Duration,
    /// An LE connection attempt (`HCI_LE_CONN_TIMEOUT`, 20 s).
    pub le_conn: Duration,
    /// Disconnection Complete (`HCI_DISCONN_TIMEOUT`, 2 s).
    pub disconn: Duration,
    /// ACL pool empty with nothing sent (`HCI_ACL_TX_TIMEOUT`, 45 s).
    pub acl_tx: Duration,
    /// One unit of Inquiry_Length (1.28 s, Vol 4 Part E §7.1.1).
    pub inquiry_unit: Duration,
    /// Slack on top of an inquiry's announced length before giving up on
    /// Inquiry Complete (Linux waits on the `HCI_INQUIRY` bit without a
    /// bound; one `HCI_CMD_TIMEOUT` here).
    pub inquiry_slack: Duration,
    /// How often the transport is polled while a control-path wait is
    /// outstanding (an interrupt-driven caller wakes the future itself).
    pub event_poll: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        cmd: Duration::from_secs(2),
        init_cmd: Duration::from_secs(10),
        ncmd: Duration::from_secs(4),
        acl_conn: Duration::from_secs(20),
        le_conn: Duration::from_secs(20),
        disconn: Duration::from_secs(2),
        acl_tx: Duration::from_secs(45),
        inquiry_unit: Duration::from_millis(1280),
        inquiry_slack: Duration::from_secs(2),
        event_poll: Duration::from_micros(100),
    };

    /// The bound on an inquiry of `length` units.
    #[must_use]
    pub fn inquiry(&self, length: u8) -> Duration {
        self.inquiry_unit * u32::from(length) + self.inquiry_slack
    }
}

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// LE scan and connection defaults (`hci_alloc_dev`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LeDefaults {
    /// `le_scan_interval` (`DISCOV_LE_SCAN_INT_FAST`, 0x0060).
    pub scan_interval: u16,
    /// `le_scan_window` (`DISCOV_LE_SCAN_WIN_FAST`, 0x0030).
    pub scan_window: u16,
    /// `le_scan_int_connect` (`DISCOV_LE_SCAN_INT_CONN`, 0x0060).
    pub conn_scan_interval: u16,
    /// `le_scan_window_connect` (`DISCOV_LE_SCAN_WIN_CONN`, 0x0060).
    pub conn_scan_window: u16,
    /// `le_conn_min_interval` (0x0018).
    pub conn_min_interval: u16,
    /// `le_conn_max_interval` (0x0028).
    pub conn_max_interval: u16,
    /// `le_conn_latency` (0).
    pub conn_latency: u16,
    /// `le_supv_timeout` (0x002a).
    pub supervision_timeout: u16,
}

impl LeDefaults {
    /// Linux's values.
    pub const LINUX: Self = Self {
        scan_interval: 0x0060,
        scan_window: 0x0030,
        conn_scan_interval: 0x0060,
        conn_scan_window: 0x0060,
        conn_min_interval: 0x0018,
        conn_max_interval: 0x0028,
        conn_latency: 0x0000,
        supervision_timeout: 0x002a,
    };
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The controller's quirks (from the transport's id table).
    pub quirks: Quirks,
    /// Bounds and delays.
    pub timeouts: Timeouts,
    /// Host-side settings.
    pub host: Host,
    /// LE parameters.
    pub le: LeDefaults,
}

impl Config {
    /// Linux's defaults with no quirks.
    pub const LINUX: Self = Self {
        quirks: Quirks::NONE,
        timeouts: Timeouts::LINUX,
        host: Host::LINUX,
        le: LeDefaults::LINUX,
    };

    /// Linux's defaults with `quirks` (what a transport's id table gives).
    #[must_use]
    pub const fn with_quirks(quirks: Quirks) -> Self {
        Self {
            quirks,
            ..Self::LINUX
        }
    }
}

impl Default for Config {
    fn default() -> Self {
        Self::LINUX
    }
}

/// Where the controller is in its lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum State {
    /// Transport closed.
    Closed,
    /// Transport open; setup may run (`HCI_RUNNING`, before init).
    Open,
    /// Initialised and usable (`HCI_UP`).
    Up,
    /// Up but unconfigured (`HCI_UNCONFIGURED`): only the basic reads ran.
    Unconfigured,
}

/// Counters (`hdev->stat`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Stats {
    /// Commands sent.
    pub cmd_tx: u32,
    /// Events received.
    pub evt_rx: u32,
    /// ACL packets sent.
    pub acl_tx: u32,
    /// ACL packets received.
    pub acl_rx: u32,
    /// SCO/ISO packets received.
    pub sync_rx: u32,
    /// Malformed packets dropped.
    pub err_rx: u32,
    /// Command timeouts.
    pub cmd_timeouts: u32,
    /// Packets dropped because the backlog was full.
    pub backlog_dropped: u32,
    /// Number Of Completed Packets entries that reported more than was in
    /// flight.
    pub nocp_overrun: u32,
}

/// One inbound packet after the core has accounted for it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Inbound<'a> {
    /// An event (command completions included).
    Event(Event<'a>),
    /// An ACL data packet.
    Acl {
        /// Its header.
        header: AclHeader,
        /// The payload.
        payload: &'a [u8],
    },
    /// A SCO data packet.
    Sco {
        /// Its header.
        header: ScoHeader,
        /// The payload.
        payload: &'a [u8],
    },
    /// An ISO data packet.
    Iso {
        /// Its header.
        header: IsoHeader,
        /// The payload.
        payload: &'a [u8],
    },
    /// A packet that did not decode (counted in [`Stats::err_rx`]).
    Malformed {
        /// Its type.
        kind: PacketType,
        /// Its bytes.
        bytes: &'a [u8],
    },
}

/// Why a data packet was not sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TxError {
    /// No connection with this handle.
    UnknownHandle,
    /// No controller buffer free: wait for Number Of Completed Packets.
    NoCredit,
    /// The transport refused it (the credit was returned).
    Transport(XportError),
}

impl From<SendError> for TxError {
    fn from(e: SendError) -> Self {
        match e {
            SendError::UnknownHandle => Self::UnknownHandle,
            SendError::NoCredit => Self::NoCredit,
        }
    }
}

/// A command's answer: the Command Complete return parameters (status
/// first) or, for a command answered by Command Status, just the status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reply<'a> {
    /// The status the request completes with (`hci_cc_*`'s return value,
    /// or the Command Status).
    pub status: u8,
    /// Return parameters; empty for a Command Status.
    pub params: &'a [u8],
}

/// One device seen by [`Controller::le_scan`] (the last report wins).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct AdvSummary {
    /// `LE_ADV_IND` ..
    pub evt_type: u8,
    /// Address type.
    pub addr_type: u8,
    /// Address.
    pub addr: BdAddr,
    /// RSSI.
    pub rssi: i8,
    /// Advertising data.
    pub data: [u8; MAX_AD_LENGTH],
    /// Bytes of `data` used.
    pub len: u8,
}

impl AdvSummary {
    /// The advertising data.
    #[must_use]
    pub fn data(&self) -> &[u8] {
        &self.data[..usize::from(self.len).min(MAX_AD_LENGTH)]
    }

    fn from_report(r: &AdvReport<'_>) -> Self {
        let mut data = [0u8; MAX_AD_LENGTH];
        let n = r.data.len().min(MAX_AD_LENGTH);
        data[..n].copy_from_slice(&r.data[..n]);
        Self {
            evt_type: r.evt_type,
            addr_type: r.addr_type,
            addr: r.addr,
            rssi: r.rssi,
            data,
            len: n as u8,
        }
    }
}

impl Default for AdvSummary {
    fn default() -> Self {
        Self {
            evt_type: 0,
            addr_type: 0,
            addr: BdAddr::ANY,
            rssi: 0,
            data: [0; MAX_AD_LENGTH],
            len: 0,
        }
    }
}

/// A fixed-size FIFO of whole packets that arrived while a control-path
/// wait was looking for something else (Linux queues them on `rx_q`
/// without a bound). When full, the newest packet is dropped and counted.
#[derive(Debug, Clone)]
pub struct Backlog<const B: usize> {
    buf: [u8; B],
    head: usize,
    tail: usize,
}

impl<const B: usize> Default for Backlog<B> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const B: usize> Backlog<B> {
    /// Empty.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            buf: [0; B],
            head: 0,
            tail: 0,
        }
    }

    /// Nothing queued?
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.head == self.tail
    }

    /// Queue a packet; `false` if it does not fit.
    pub fn push(&mut self, kind: PacketType, bytes: &[u8]) -> bool {
        let need = 3 + bytes.len();
        if bytes.len() > usize::from(u16::MAX) || need > B {
            return false;
        }
        if self.tail + need > B {
            self.buf.copy_within(self.head..self.tail, 0);
            self.tail -= self.head;
            self.head = 0;
            if self.tail + need > B {
                return false;
            }
        }
        let t = self.tail;
        let l = (bytes.len() as u16).to_le_bytes();
        self.buf[t] = kind as u8;
        self.buf[t + 1] = l[0];
        self.buf[t + 2] = l[1];
        self.buf[t + 3..t + need].copy_from_slice(bytes);
        self.tail += need;
        true
    }

    /// The oldest packet.
    pub fn pop(&mut self) -> Option<Packet<'_>> {
        if self.is_empty() {
            return None;
        }
        let h = self.head;
        let kind = PacketType::from_u8(self.buf[h])?;
        let len = usize::from(u16::from_le_bytes([self.buf[h + 1], self.buf[h + 2]]));
        self.head = h + 3 + len;
        if self.head == self.tail {
            self.head = 0;
            self.tail = 0;
        }
        Some(Packet {
            kind,
            bytes: &self.buf[h + 3..h + 3 + len],
        })
    }
}

/// What a control-path wait wants done with an event it was shown.
enum Seen<T> {
    /// Not for us: keep it for the caller.
    Keep,
    /// Consumed (or of no interest to anyone).
    Drop,
    /// The wait is over.
    Done(T),
}

/// The part of [`Controller`] that is not the transport, so a packet
/// borrowed from the transport can be accounted for against it.
#[derive(Debug, Clone)]
struct Core<const B: usize> {
    cfg: Config,
    info: ControllerInfo,
    cmd: CmdFlow,
    data: DataFlow<MAX_CONNECTIONS>,
    state: State,
    /// Effective `HCI_BREDR_ENABLED` / `HCI_LE_ENABLED` after init.
    bredr_enabled: bool,
    le_enabled: bool,
    /// `HCI_AUTH`.
    auth: bool,
    /// `HCI_INQUIRY`.
    inquiry: bool,
    /// `HCI_LE_SCAN`.
    le_scan: bool,
    hw_error: Option<u8>,
    reply: [u8; 256],
    reply_len: usize,
    reply_status: u8,
    stats: Stats,
    backlog: Backlog<B>,
}

/// Connections the core tracks for flow control.
pub const MAX_CONNECTIONS: usize = 8;

/// The outcome of accounting for one inbound packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Accounted {
    /// The outstanding command was answered (reply stored).
    Answer,
    /// State updated; nothing for anyone else (credits-only completions,
    /// stale replies, Number Of Completed Packets inside a wait).
    Internal,
    /// For the caller.
    Surface,
}

impl<const B: usize> Core<B> {
    /// Account for one inbound packet: command credits and replies,
    /// data credits, connection table, hardware errors (`hci_event_packet`
    /// + `hci_rx_work`'s bookkeeping).
    fn account(&mut self, p: &Packet<'_>, now: pure_hw::Instant) -> Accounted {
        match p.kind {
            PacketType::Event => self.stats.evt_rx += 1,
            PacketType::Acl => {
                self.stats.acl_rx += 1;
                return Accounted::Surface;
            }
            _ => {
                self.stats.sync_rx += 1;
                return Accounted::Surface;
            }
        }
        let Ok(ev) = Event::parse(p.bytes) else {
            self.stats.err_rx += 1;
            return Accounted::Internal;
        };
        match ev {
            Event::CmdComplete {
                ncmd,
                opcode,
                params,
            } => {
                if self.cmd.answered(opcode, ncmd, now) {
                    self.reply_status = self.info.apply(opcode, params, self.cfg.quirks);
                    let n = params.len().min(self.reply.len());
                    self.reply[..n].copy_from_slice(&params[..n]);
                    self.reply_len = n;
                    if opcode == Opcode::WRITE_AUTH_ENABLE && self.reply_status == 0 {
                        // hci_cc_write_auth_enable mirrors the parameter.
                        self.auth = !self.auth;
                    }
                    return Accounted::Answer;
                }
                Accounted::Internal
            }
            Event::CmdStatus {
                status,
                ncmd,
                opcode,
            } => {
                if self.cmd.answered(opcode, ncmd, now) {
                    self.reply_status = status;
                    self.reply_len = 0;
                    return Accounted::Answer;
                }
                Accounted::Internal
            }
            Event::NumCompPkts(n) => {
                for (h, c) in n.iter() {
                    if !self.data.completed(h, c) {
                        self.stats.nocp_overrun += 1;
                    }
                }
                Accounted::Surface
            }
            Event::HardwareError { code } => {
                self.hw_error = Some(code);
                Accounted::Surface
            }
            Event::ConnComplete(c) if c.status == 0 => {
                let link = if c.link_type == 0x01 {
                    LinkType::Acl
                } else {
                    LinkType::Sco
                };
                let _ = self.data.add(c.handle, link);
                Accounted::Surface
            }
            Event::Le(LeEvent::ConnComplete(c)) if c.status == 0 => {
                let _ = self.data.add(c.handle, LinkType::Le);
                Accounted::Surface
            }
            Event::DisconnComplete {
                status: 0, handle, ..
            } => {
                self.data.remove(handle);
                Accounted::Surface
            }
            Event::InquiryComplete { .. } => {
                self.inquiry = false;
                Accounted::Surface
            }
            _ => Accounted::Surface,
        }
    }

    fn keep(&mut self, p: &Packet<'_>) {
        if !self.backlog.push(p.kind, p.bytes) {
            self.stats.backlog_dropped += 1;
        }
    }
}

/// Decode an inbound packet for the caller.
fn inbound(p: Packet<'_>) -> Inbound<'_> {
    let malformed = Inbound::Malformed {
        kind: p.kind,
        bytes: p.bytes,
    };
    let body = |n: usize, dlen: usize| p.bytes.get(n..).filter(|b| b.len() == dlen);
    match p.kind {
        PacketType::Event => Event::parse(p.bytes).map_or(malformed, Inbound::Event),
        PacketType::Acl => match AclHeader::parse(p.bytes) {
            Some(h) => body(4, usize::from(h.dlen)).map_or(malformed, |b| Inbound::Acl {
                header: h,
                payload: b,
            }),
            None => malformed,
        },
        PacketType::Sco => match ScoHeader::parse(p.bytes) {
            Some(h) => body(3, usize::from(h.dlen)).map_or(malformed, |b| Inbound::Sco {
                header: h,
                payload: b,
            }),
            None => malformed,
        },
        PacketType::Iso => match IsoHeader::parse(p.bytes) {
            Some(h) => body(4, usize::from(h.dlen)).map_or(malformed, |b| Inbound::Iso {
                header: h,
                payload: b,
            }),
            None => malformed,
        },
        PacketType::Command => malformed,
    }
}

/// One HCI controller behind transport `X`: the command channel, the
/// data-path credits and connection table, what bring-up learnt, and a
/// backlog of `B` bytes for packets that arrive during control-path
/// waits.
#[derive(Debug)]
pub struct Controller<X, const B: usize = 2048> {
    xport: X,
    core: Core<B>,
}

impl<X: Transport, const B: usize> Controller<X, B> {
    /// Attach: keep the transport and configuration; touches nothing.
    pub fn new(xport: X, cfg: Config) -> Self {
        Self {
            xport,
            core: Core {
                cfg,
                info: ControllerInfo::NEW,
                cmd: CmdFlow::new(),
                data: DataFlow::new(),
                state: State::Closed,
                bredr_enabled: cfg.host.bredr,
                le_enabled: cfg.host.le,
                auth: false,
                inquiry: false,
                le_scan: false,
                hw_error: None,
                reply: [0; 256],
                reply_len: 0,
                reply_status: 0,
                stats: Stats::default(),
                backlog: Backlog::new(),
            },
        }
    }

    /// The configuration.
    pub const fn config(&self) -> &Config {
        &self.core.cfg
    }
    /// The quirks in force.
    pub const fn quirks(&self) -> Quirks {
        self.core.cfg.quirks
    }
    /// Change the quirks (a vendor setup hook does, as Linux's
    /// `hci_set_quirk` in `hdev->setup`).
    pub fn set_quirks(&mut self, q: Quirks) {
        self.core.cfg.quirks = q;
    }
    /// The bounds in force.
    pub const fn timeouts(&self) -> &Timeouts {
        &self.core.cfg.timeouts
    }
    /// What bring-up read.
    pub const fn info(&self) -> &ControllerInfo {
        &self.core.info
    }
    /// The data-path credits and connections.
    pub const fn flow(&self) -> &DataFlow<MAX_CONNECTIONS> {
        &self.core.data
    }
    /// Command credit state.
    pub const fn cmd_flow(&self) -> &CmdFlow {
        &self.core.cmd
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.core.state
    }
    /// Counters.
    pub const fn stats(&self) -> &Stats {
        &self.core.stats
    }
    /// Effective `HCI_LE_ENABLED`.
    pub const fn le_enabled(&self) -> bool {
        self.core.le_enabled
    }
    /// Effective `HCI_BREDR_ENABLED`.
    pub const fn bredr_enabled(&self) -> bool {
        self.core.bredr_enabled
    }
    /// The transport.
    pub const fn transport(&self) -> &X {
        &self.xport
    }
    /// The transport, mutably (for its own control operations).
    pub fn transport_mut(&mut self) -> &mut X {
        &mut self.xport
    }
    /// Give the transport back.
    pub fn into_transport(self) -> X {
        self.xport
    }

    // ---------------------------------------------------------------
    // Data path
    // ---------------------------------------------------------------

    /// The next inbound packet, after the core has accounted for it
    /// (command credits, Number Of Completed Packets, connection table,
    /// hardware errors). Packets held back during control-path waits come
    /// first. Never waits.
    #[inline]
    pub fn poll<H: Hal>(&mut self, hal: &H) -> Result<Option<Inbound<'_>>> {
        if !self.core.backlog.is_empty() {
            return Ok(self.core.backlog.pop().map(inbound));
        }
        let now = hal.now();
        let Some(p) = self.xport.recv(hal)? else {
            return Ok(None);
        };
        // Credits-only completions and stale replies are shown too: the
        // caller may log them; nothing is owed to anyone.
        self.core.account(&p, now);
        // The caller sees the Hardware Error event itself.
        self.core.hw_error = None;
        Ok(Some(inbound(p)))
    }

    /// Send one data packet laid out at `packet` (header and payload) on
    /// connection `handle`: take a controller buffer credit, then hand it
    /// to the transport (`hci_sched_acl`/`_le`/`_sco`/`_iso` for one
    /// packet). `kind` is `Acl`, `Sco` or `Iso`. Never waits.
    #[inline]
    pub fn send_data<H: Hal>(
        &mut self,
        hal: &H,
        kind: PacketType,
        handle: u16,
        packet: Segment,
        token: u32,
    ) -> core::result::Result<(), TxError> {
        self.core.data.try_send(handle, hal.now())?;
        match self.xport.send_data(hal, kind, packet, token) {
            Ok(()) => {
                if kind == PacketType::Acl {
                    self.core.stats.acl_tx += 1;
                }
                Ok(())
            }
            Err(e) => {
                self.core.data.unsend(handle);
                Err(TxError::Transport(e))
            }
        }
    }

    /// The next finished outbound data packet from the transport.
    #[inline]
    pub fn take_sent(&mut self) -> Option<(u32, core::result::Result<(), XportError>)> {
        self.xport.take_sent()
    }

    // ---------------------------------------------------------------
    // Command channel
    // ---------------------------------------------------------------

    /// Drain the transport until `seen` finishes the wait, accounting for
    /// every packet and keeping the ones nobody consumed. Bounded by
    /// `timeout`; `on_timeout` decides what a timeout is.
    async fn wait<H: Hal, T>(
        &mut self,
        hal: &H,
        timeout: Duration,
        waiting_for: Wait,
        mut seen: impl FnMut(&mut Core<B>, Accounted, &Packet<'_>) -> Seen<T>,
    ) -> Result<T> {
        let poll = self.core.cfg.timeouts.event_poll;
        let xport = &mut self.xport;
        let core = &mut self.core;
        let r = wait_for(hal, timeout, poll, || {
            loop {
                let now = hal.now();
                let p = match xport.recv(hal) {
                    Ok(Some(p)) => p,
                    Ok(None) => return None,
                    Err(e) => return Some(Err(Error::from(e))),
                };
                let a = core.account(&p, now);
                if let Some(code) = core.hw_error.take() {
                    core.keep(&p);
                    return Some(Err(Error::HardwareError { code }));
                }
                match seen(core, a, &p) {
                    Seen::Done(v) => return Some(Ok(v)),
                    Seen::Keep => core.keep(&p),
                    Seen::Drop => {}
                }
            }
        })
        .await;
        match r {
            Ok(v) => v,
            Err(t) => Err(Error::Timeout {
                waiting_for,
                timeout: t,
            }),
        }
    }

    /// Send `op` with `params` and wait for its Command Complete or Command
    /// Status (`__hci_cmd_sync`), bounded by `timeout`. Waits first for a
    /// command credit (`HCI_NCMD_TIMEOUT`). On a timeout the command is
    /// forgotten and the credit restored (`hci_cmd_timeout`). The reply's
    /// return parameters have already been applied to
    /// [`info`](Self::info).
    pub async fn command_timeout<H: Hal>(
        &mut self,
        hal: &H,
        op: Opcode,
        params: &[u8],
        timeout: Duration,
    ) -> Result<Reply<'_>> {
        if matches!(self.core.state, State::Closed) {
            return Err(Invalid::State.into());
        }
        if params.len() > MAX_COMMAND_PLEN {
            return Err(crate::wire::EncodeError::ParamsTooLong { len: params.len() }.into());
        }
        if !self.core.cmd.can_send() {
            let ncmd = self.core.cfg.timeouts.ncmd;
            self.wait(hal, ncmd, Wait::CommandCredit, |c, _, _| {
                if c.cmd.can_send() {
                    Seen::Done(())
                } else {
                    Seen::Keep
                }
            })
            .await?;
        }
        let mut pkt = [0u8; COMMAND_HDR_SIZE + MAX_COMMAND_PLEN];
        let n = encode_command(&mut pkt, op, params)?;
        self.core.cmd.sent(op);
        if let Err(e) = self.xport.send_command(hal, &pkt[..n]).await {
            // Nothing reached the controller: take the credit back.
            self.core.cmd.timed_out();
            return Err(e.into());
        }
        self.core.stats.cmd_tx += 1;
        let r = self
            .wait(hal, timeout, Wait::Command(op), |_, a, p| match a {
                Accounted::Answer => Seen::Done(()),
                Accounted::Internal => Seen::Drop,
                Accounted::Surface if is_credit_event(p) => Seen::Drop,
                Accounted::Surface => Seen::Keep,
            })
            .await;
        if let Err(e) = r {
            if matches!(e, Error::Timeout { .. }) {
                log!(hal, Error, "bt-hci: command {op} tx timeout");
                self.core.stats.cmd_timeouts += 1;
                self.core.cmd.timed_out();
            }
            return Err(e);
        }
        Ok(Reply {
            status: self.core.reply_status,
            params: &self.core.reply[..self.core.reply_len],
        })
    }

    /// [`command_timeout`](Self::command_timeout) with `HCI_CMD_TIMEOUT`.
    pub async fn command<H: Hal>(
        &mut self,
        hal: &H,
        op: Opcode,
        params: &[u8],
    ) -> Result<Reply<'_>> {
        let t = self.core.cfg.timeouts.cmd;
        self.command_timeout(hal, op, params, t).await
    }

    /// `__hci_cmd_sync_status`: send and require status 0.
    pub async fn run<H: Hal>(&mut self, hal: &H, op: Opcode, params: &[u8]) -> Result<()> {
        let r = self.command(hal, op, params).await?;
        match r.status {
            0 => Ok(()),
            status => Err(Error::Status { opcode: op, status }),
        }
    }

    /// `__hci_cmd_sync_status_sk` with an event: send `op`, require a
    /// successful Command Status, then wait up to `timeout` for the event
    /// `pick` accepts; the event's parameters (LE subevent code first for
    /// an LE meta event) are returned. `event` names it for a timeout.
    pub async fn command_event<H: Hal, T>(
        &mut self,
        hal: &H,
        op: Opcode,
        params: &[u8],
        event: u8,
        timeout: Duration,
        mut pick: impl FnMut(&Event<'_>) -> Option<T>,
    ) -> Result<T> {
        let r = self.command(hal, op, params).await?;
        if r.status != 0 {
            return Err(Error::Status {
                opcode: op,
                status: r.status,
            });
        }
        self.wait(
            hal,
            timeout,
            Wait::Event { opcode: op, event },
            |_, a, p| {
                if a != Accounted::Surface || p.kind != PacketType::Event {
                    return if a == Accounted::Surface {
                        Seen::Keep
                    } else {
                        Seen::Drop
                    };
                }
                match Event::parse(p.bytes).ok().and_then(|e| pick(&e)) {
                    Some(v) => Seen::Done(v),
                    None if is_credit_event(p) => Seen::Drop,
                    None => Seen::Keep,
                }
            },
        )
        .await
    }

    // ---------------------------------------------------------------
    // Lifecycle
    // ---------------------------------------------------------------

    /// `hci_dev_open_sync` up to `hdev->open`: open the transport, one
    /// command credit (`atomic_set(&hdev->cmd_cnt, 1)`). A vendor setup
    /// may now send commands; then call [`init`](Self::init).
    pub async fn open<H: Hal>(&mut self, hal: &H) -> Result<()> {
        if !matches!(self.core.state, State::Closed) {
            return Err(Invalid::State.into());
        }
        self.xport.open(hal).await?;
        self.core.cmd.reset();
        self.core.hw_error = None;
        self.core.state = State::Open;
        Ok(())
    }

    /// `hci_dev_init_sync` after setup: warn about broken-command quirks
    /// (`hci_broken_table`), run `hci_unconf_init_sync` for a raw or
    /// unconfigured controller and `hci_init_sync` (stages 1–4) otherwise,
    /// then fill the data-path credits from the buffer sizes read.
    pub async fn init<H: Hal>(&mut self, hal: &H) -> Result<&ControllerInfo> {
        if !matches!(self.core.state, State::Open) {
            return Err(Invalid::State.into());
        }
        let q = self.core.cfg.quirks;
        for (quirk, msg) in BROKEN_TABLE {
            if q.contains(*quirk) {
                log!(hal, Warn, "bt-hci: {msg}");
            }
        }
        self.core.info = ControllerInfo::NEW;
        self.core.bredr_enabled = self.core.cfg.host.bredr;
        self.core.le_enabled = self.core.cfg.host.le;
        self.core.auth = false;
        self.core.data = DataFlow::new();
        let unconfigured = q.intersects(
            Quirks::EXTERNAL_CONFIG | Quirks::INVALID_BDADDR | Quirks::USE_BDADDR_PROPERTY,
        );
        if q.contains(Quirks::RAW_DEVICE) {
            self.core.state = State::Unconfigured;
            return Ok(&self.core.info);
        }
        if unconfigured {
            // hci_unconf_init_sync -> hci_init0_sync.
            if !q.contains(Quirks::RESET_ON_CLOSE) {
                self.run(hal, Opcode::RESET, &[]).await?;
            }
            self.run(hal, Opcode::READ_LOCAL_VERSION, &[]).await?;
            self.run(hal, Opcode::READ_BD_ADDR, &[]).await?;
            self.core.state = State::Unconfigured;
            return Ok(&self.core.info);
        }
        self.init1(hal).await?;
        self.init2(hal).await?;
        self.init3(hal).await?;
        self.init4(hal).await?;
        let i = &self.core.info;
        let (acl, le, sco, iso) = (i.acl_pkts, i.le_pkts, i.sco_pkts, i.iso_pkts);
        self.core.data.configure(acl, le, sco, iso);
        self.core.state = State::Up;
        let i = &self.core.info;
        log!(
            hal,
            Info,
            "bt-hci: up: {} HCI ver {} rev {:#06x} LMP subver {:#06x} manufacturer {}",
            i.bdaddr,
            i.version.hci_ver,
            i.version.hci_rev,
            i.version.lmp_subver,
            i.version.manufacturer
        );
        Ok(&self.core.info)
    }

    /// [`open`](Self::open) then [`init`](Self::init) (no vendor setup).
    pub async fn up<H: Hal>(&mut self, hal: &H) -> Result<&ControllerInfo> {
        self.open(hal).await?;
        self.init(hal).await
    }

    /// `hci_init1_sync`: Reset (unless `RESET_ON_CLOSE`), Read Local
    /// Supported Features, Read Local Version Information, Read BD_ADDR.
    async fn init1<H: Hal>(&mut self, hal: &H) -> Result<()> {
        if !self.core.cfg.quirks.contains(Quirks::RESET_ON_CLOSE) {
            self.run(hal, Opcode::RESET, &[]).await?;
        }
        self.run(hal, Opcode::READ_LOCAL_FEATURES, &[]).await?;
        self.run(hal, Opcode::READ_LOCAL_VERSION, &[]).await?;
        self.run(hal, Opcode::READ_BD_ADDR, &[]).await
    }

    /// `hci_init2_sync`: `hci_init2`, then `br_init2` or `le_init2` by
    /// what the controller supports.
    async fn init2<H: Hal>(&mut self, hal: &H) -> Result<()> {
        let q = self.core.cfg.quirks;
        let h = self.core.cfg.host;
        if init::read_local_commands(&self.core.info, q) {
            self.run(hal, Opcode::READ_LOCAL_COMMANDS, &[]).await?;
        }
        if init::write_ssp_mode(&self.core.info, &h) {
            // "force the minimum max_page to 1 at least".
            self.core.info.features.max_page = 1;
            self.run(hal, Opcode::WRITE_SSP_MODE, &[1]).await?;
        }
        if init::write_eir(&self.core.info, &h) {
            self.run(hal, Opcode::WRITE_EIR, &[0u8; 241]).await?;
        }
        if let Some(m) = init::inquiry_mode(&self.core.info, q) {
            self.run(hal, Opcode::WRITE_INQUIRY_MODE, &[m]).await?;
        }
        if self.core.info.features.inq_tx_pwr() {
            self.run(hal, Opcode::READ_INQ_RSP_TX_POWER, &[]).await?;
        }
        if self.core.info.features.ext_features() {
            self.run(hal, Opcode::READ_LOCAL_EXT_FEATURES, &[1]).await?;
        }
        if let Some(v) = init::auth_enable(&h, self.core.auth) {
            self.run(hal, Opcode::WRITE_AUTH_ENABLE, &[v]).await?;
        }
        if self.core.info.features.bredr() {
            // br_init2.
            self.run(hal, Opcode::READ_BUFFER_SIZE, &[]).await?;
            self.run(hal, Opcode::READ_CLASS_OF_DEV, &[]).await?;
            self.run(hal, Opcode::READ_LOCAL_NAME, &[]).await?;
            if self.core.info.read_voice_setting_capable(q) {
                self.run(hal, Opcode::READ_VOICE_SETTING, &[]).await?;
            }
            self.run(hal, Opcode::READ_NUM_SUPPORTED_IAC, &[]).await?;
            self.run(hal, Opcode::READ_CURRENT_IAC_LAP, &[]).await?;
            // hci_clear_event_filter_sync: only with HCI_EVENT_FILTER_CONFIGURED,
            // which is never set at bring-up.
            self.run(hal, Opcode::WRITE_CA_TIMEOUT, &cmd::le16(0x7d00))
                .await?;
            if init::write_sync_flowctl(&self.core.info, q) {
                self.run(hal, Opcode::WRITE_SYNC_FLOWCTL, &[1]).await?;
            }
        } else {
            self.core.bredr_enabled = false;
        }
        if self.core.info.features.le() {
            // le_init2.
            self.run(hal, Opcode::LE_READ_LOCAL_FEATURES, &[]).await?;
            if init::le_buffer_size_v2(&self.core.info) {
                self.run(hal, Opcode::LE_READ_BUFFER_SIZE_V2, &[]).await?;
            } else {
                self.run(hal, Opcode::LE_READ_BUFFER_SIZE, &[]).await?;
            }
            self.run(hal, Opcode::LE_READ_SUPPORTED_STATES, &[]).await?;
            if !self.core.info.features.bredr() {
                // "LE-only controllers have LE implicitly enabled".
                self.core.le_enabled = true;
            }
        }
        Ok(())
    }

    /// `hci_init3_sync`: `hci_init3`, then `le_init3`.
    async fn init3<H: Hal>(&mut self, hal: &H) -> Result<()> {
        let q = self.core.cfg.quirks;
        let h = self.core.cfg.host;
        if let Some(m) = init::event_mask(&self.core.info, q, &h) {
            self.run(hal, Opcode::SET_EVENT_MASK, &m).await?;
        }
        if init::read_stored_link_key(&self.core.info, q) {
            self.run(
                hal,
                Opcode::READ_STORED_LINK_KEY,
                &cmd::addr_and_flag(BdAddr::ANY, 1),
            )
            .await?;
        }
        if let Some(p) = init::link_policy(&self.core.info) {
            self.run(hal, Opcode::WRITE_DEF_LINK_POLICY, &cmd::le16(p))
                .await?;
        }
        if self.core.info.commands.has(8, 0x01) {
            self.run(hal, Opcode::READ_PAGE_SCAN_ACTIVITY, &[]).await?;
        }
        if init::read_err_data_reporting(&self.core.info, q) {
            self.run(hal, Opcode::READ_DEF_ERR_DATA_REPORTING, &[])
                .await?;
        }
        if init::read_page_scan_type(&self.core.info, q) {
            self.run(hal, Opcode::READ_PAGE_SCAN_TYPE, &[]).await?;
        }
        for page in init::ext_feature_pages(&self.core.info) {
            self.run(hal, Opcode::READ_LOCAL_EXT_FEATURES, &[page])
                .await?;
        }
        if !self.core.info.features.le() {
            return Ok(());
        }
        // le_init3.
        let m = init::le_event_mask(&self.core.info, q);
        self.run(hal, Opcode::LE_SET_EVENT_MASK, &m).await?;
        let i = &self.core.info;
        let (adv_tx, tx, accept, clear_accept, resolv, clear_resolv, rpa, dle, ext_adv) = (
            init::le_read_adv_tx_power(i),
            init::le_read_tx_power(i, q),
            i.commands.has(26, 0x40),
            i.commands.has(26, 0x80),
            i.commands.has(34, 0x40),
            i.commands.has(34, 0x20),
            init::le_set_rpa_timeout(i, q),
            i.le_features.has(crate::wire::features::le::DATA_LEN_EXT),
            i.le_features.ext_adv(),
        );
        if adv_tx {
            self.run(hal, Opcode::LE_READ_ADV_TX_POWER, &[]).await?;
        }
        if tx {
            self.run(hal, Opcode::LE_READ_TRANSMIT_POWER, &[]).await?;
        }
        if accept {
            self.run(hal, Opcode::LE_READ_ACCEPT_LIST_SIZE, &[]).await?;
        }
        if clear_accept {
            self.run(hal, Opcode::LE_CLEAR_ACCEPT_LIST, &[]).await?;
        }
        if resolv {
            self.run(hal, Opcode::LE_READ_RESOLV_LIST_SIZE, &[]).await?;
        }
        if clear_resolv {
            self.run(hal, Opcode::LE_CLEAR_RESOLV_LIST, &[]).await?;
        }
        if rpa {
            self.run(hal, Opcode::LE_SET_RPA_TIMEOUT, &cmd::le16(h.rpa_timeout))
                .await?;
        }
        if dle {
            self.run(hal, Opcode::LE_READ_MAX_DATA_LEN, &[]).await?;
            self.run(hal, Opcode::LE_READ_DEF_DATA_LEN, &[]).await?;
        }
        if ext_adv {
            self.run(hal, Opcode::LE_READ_NUM_SUPPORTED_ADV_SETS, &[])
                .await?;
        }
        let host = Host {
            le: self.core.le_enabled,
            ..h
        };
        if let Some((le, simul)) = init::le_host_supported(&self.core.info, &host) {
            self.run(hal, Opcode::WRITE_LE_HOST_SUPPORTED, &[le, simul])
                .await?;
        }
        // hci_le_set_host_features_sync: CIS (bit 32) and Channel Sounding
        // (bit 47) host support.
        let lf = self.core.info.le_features;
        if lf.cis() {
            let iso = u8::from(self.core.le_enabled && lf.iso());
            self.set_host_feature(hal, 32, iso).await?;
        }
        if lf.cs() {
            self.set_host_feature(hal, 47, 1).await?;
        }
        Ok(())
    }

    /// `hci_le_set_host_feature_sync` (v2 when the controller has the LL
    /// extended feature set and lists the command).
    async fn set_host_feature<H: Hal>(&mut self, hal: &H, bit: u16, value: u8) -> Result<()> {
        let i = &self.core.info;
        if i.le_features.ll_ext_feature() && i.commands.has(47, 1 << 4) {
            let b = bit.to_le_bytes();
            return self
                .run(hal, Opcode::LE_SET_HOST_FEATURE_V2, &[b[0], b[1], value])
                .await;
        }
        if bit > 255 {
            return Ok(());
        }
        self.run(hal, Opcode::LE_SET_HOST_FEATURE, &[bit as u8, value])
            .await
    }

    /// `hci_init4_sync`: `hci_init4`, then `le_init4`.
    #[allow(clippy::many_single_char_names)]
    async fn init4<H: Hal>(&mut self, hal: &H) -> Result<()> {
        let q = self.core.cfg.quirks;
        let h = self.core.cfg.host;
        if init::delete_stored_link_key(&self.core.info, q) {
            self.run(
                hal,
                Opcode::DELETE_STORED_LINK_KEY,
                &cmd::addr_and_flag(BdAddr::ANY, 1),
            )
            .await?;
        }
        if let Some(m) = init::event_mask_page2(&self.core.info) {
            self.run(hal, Opcode::SET_EVENT_MASK_PAGE_2, &m).await?;
        }
        if self.core.info.commands.has(41, 0x08) {
            self.run(hal, Opcode::READ_LOCAL_PAIRING_OPTS, &[]).await?;
        }
        if init::mws_transport_config(&self.core.info, q) {
            self.run(hal, Opcode::GET_MWS_TRANSPORT_CONFIG, &[]).await?;
        }
        if self.core.info.features.sync_train() {
            self.run(hal, Opcode::READ_SYNC_TRAIN_PARAMS, &[]).await?;
        }
        if init::write_sc_support(&self.core.info, &h) {
            self.run(hal, Opcode::WRITE_SC_SUPPORT, &[1]).await?;
        }
        if let Some(v) = init::write_err_data_reporting(&self.core.info, q, &h) {
            self.run(hal, Opcode::WRITE_DEF_ERR_DATA_REPORTING, &[v])
                .await?;
            self.core.info.err_data_reporting = v;
        }
        if !self.core.info.features.le() {
            return Ok(());
        }
        // le_init4.
        if self
            .core
            .info
            .le_features
            .has(crate::wire::features::le::DATA_LEN_EXT)
        {
            let m = self.core.info.le_max;
            let (l, t) = (m.tx_len.to_le_bytes(), m.tx_time.to_le_bytes());
            self.run(
                hal,
                Opcode::LE_WRITE_DEF_DATA_LEN,
                &[l[0], l[1], t[0], t[1]],
            )
            .await?;
        }
        if let Some((all, tx, rx)) = init::default_phy(&self.core.info, q) {
            self.run(hal, Opcode::LE_SET_DEFAULT_PHY, &[all, tx, rx])
                .await?;
        }
        Ok(())
    }

    /// `hci_dev_close_sync`: HCI Reset first when the controller wants it
    /// on close (`HCI_QUIRK_RESET_ON_CLOSE`), then close the transport;
    /// every connection is gone.
    pub async fn close<H: Hal>(&mut self, hal: &H) -> Result<()> {
        if matches!(self.core.state, State::Closed) {
            return Ok(());
        }
        let mut r = Ok(());
        if self.core.cfg.quirks.contains(Quirks::RESET_ON_CLOSE)
            && matches!(self.core.state, State::Up)
        {
            let t = self.core.cfg.timeouts.init_cmd;
            r = self
                .command_timeout(hal, Opcode::RESET, &[], t)
                .await
                .map(|_| ());
        }
        let x = self.xport.close(hal).await;
        self.core.state = State::Closed;
        self.core.data = DataFlow::new();
        self.core.cmd.reset();
        self.core.inquiry = false;
        self.core.le_scan = false;
        self.core.backlog = Backlog::new();
        match (r, x) {
            (Err(Error::ControllerGone), _) | (_, Err(XportError::Gone)) => {
                Err(Error::ControllerGone)
            }
            (_, Err(e)) => Err(e.into()),
            (r, Ok(())) => r,
        }
    }

    /// `hci_error_reset`: after a Hardware Error or a controller that
    /// stopped accepting commands, close and bring it up again.
    pub async fn recover<H: Hal>(&mut self, hal: &H) -> Result<&ControllerInfo> {
        log!(hal, Warn, "bt-hci: resetting controller");
        let _ = self.close(hal).await;
        self.up(hal).await
    }

    // ---------------------------------------------------------------
    // Discovery and connections
    // ---------------------------------------------------------------

    fn require_up(&self) -> Result<()> {
        match self.core.state {
            State::Up => Ok(()),
            State::Unconfigured => Err(Unsupported::Unconfigured.into()),
            _ => Err(Invalid::State.into()),
        }
    }

    /// `hci_inquiry`: start a General Inquiry of `length` × 1.28 s
    /// (`hci_inquiry_sync`, Command Status), collect the responses into
    /// `out` (one entry per address, the latest response wins, as the
    /// inquiry cache does) until Inquiry Complete, and return how many
    /// were stored. Responses beyond `out.len()` are dropped.
    pub async fn inquiry<H: Hal>(
        &mut self,
        hal: &H,
        length: u8,
        num_rsp: u8,
        out: &mut [InquiryResponse],
    ) -> Result<usize> {
        self.require_up()?;
        if !self.core.bredr_enabled {
            return Err(Unsupported::Bredr.into());
        }
        if length > 60 {
            return Err(Invalid::InquiryLength(length).into());
        }
        let cp = Inquiry {
            lap: cmd::GIAC,
            length,
            num_rsp,
        };
        self.run(hal, Opcode::INQUIRY, &cp.to_bytes()).await?;
        self.core.inquiry = true;
        let mut n = 0usize;
        let t = self.core.cfg.timeouts.inquiry(length);
        let r = self
            .wait(
                hal,
                t,
                Wait::Event {
                    opcode: Opcode::INQUIRY,
                    event: event::EV_INQUIRY_COMPLETE,
                },
                |_, a, p| {
                    if a != Accounted::Surface || p.kind != PacketType::Event {
                        return if a == Accounted::Surface {
                            Seen::Keep
                        } else {
                            Seen::Drop
                        };
                    }
                    match Event::parse(p.bytes) {
                        Ok(Event::InquiryResult(r)) => {
                            for rsp in r.iter() {
                                store(out, &mut n, rsp, |a, b| a.bdaddr == b.bdaddr);
                            }
                            Seen::Drop
                        }
                        Ok(Event::InquiryComplete { status }) => Seen::Done(status),
                        _ if is_credit_event(p) => Seen::Drop,
                        _ => Seen::Keep,
                    }
                },
            )
            .await;
        self.core.inquiry = false;
        match r? {
            0 => Ok(n),
            status => Err(Error::Status {
                opcode: Opcode::INQUIRY,
                status,
            }),
        }
    }

    /// Inquiry Cancel.
    pub async fn inquiry_cancel<H: Hal>(&mut self, hal: &H) -> Result<()> {
        self.require_up()?;
        self.run(hal, Opcode::INQUIRY_CANCEL, &[]).await?;
        self.core.inquiry = false;
        Ok(())
    }

    /// Turn the host's LE support on or off on a dual-mode controller
    /// (Write LE Host Supported, what `hci_powered_update_sync` does when
    /// mgmt enables LE) and record `HCI_LE_ENABLED`.
    pub async fn set_le_enabled<H: Hal>(&mut self, hal: &H, enable: bool) -> Result<()> {
        self.require_up()?;
        if !self.core.info.features.le() {
            return Err(Unsupported::Le.into());
        }
        if self.core.info.features.bredr() {
            self.run(hal, Opcode::WRITE_LE_HOST_SUPPORTED, &[u8::from(enable), 0])
                .await?;
            self.core.info.features.pages[1][0] = if enable {
                self.core.info.features.pages[1][0] | 0x02
            } else {
                self.core.info.features.pages[1][0] & !0x02
            };
        }
        self.core.le_enabled = enable;
        Ok(())
    }

    /// LE Set Scan Parameters + LE Set Scan Enable (legacy scanning), with
    /// the configured interval/window, own public address, accept-all
    /// filter and duplicate filtering on (`hci_active_scan_sync`'s
    /// defaults).
    pub async fn le_scan_start<H: Hal>(&mut self, hal: &H, active: bool) -> Result<()> {
        self.require_up()?;
        if !self.core.le_enabled {
            return Err(Unsupported::Le.into());
        }
        let le = self.core.cfg.le;
        let p = LeScanParam {
            scan_type: u8::from(active),
            interval: le.scan_interval,
            window: le.scan_window,
            own_address_type: 0,
            filter_policy: 0,
        };
        self.run(hal, Opcode::LE_SET_SCAN_PARAM, &p.to_bytes())
            .await?;
        let e = LeScanEnable {
            enable: 1,
            filter_dup: 1,
        };
        self.run(hal, Opcode::LE_SET_SCAN_ENABLE, &e.to_bytes())
            .await?;
        self.core.le_scan = true;
        Ok(())
    }

    /// LE Set Scan Enable (off).
    pub async fn le_scan_stop<H: Hal>(&mut self, hal: &H) -> Result<()> {
        self.require_up()?;
        let e = LeScanEnable {
            enable: 0,
            filter_dup: 0,
        };
        self.run(hal, Opcode::LE_SET_SCAN_ENABLE, &e.to_bytes())
            .await?;
        self.core.le_scan = false;
        Ok(())
    }

    /// Scan for `duration`: start, collect advertising reports into `out`
    /// (one entry per address and type, the latest report wins), stop.
    /// Returns how many were stored.
    pub async fn le_scan<H: Hal>(
        &mut self,
        hal: &H,
        active: bool,
        duration: Duration,
        out: &mut [AdvSummary],
    ) -> Result<usize> {
        self.le_scan_start(hal, active).await?;
        let mut n = 0usize;
        let r = self
            .wait(hal, duration, Wait::Transport, |_, a, p| {
                if a != Accounted::Surface || p.kind != PacketType::Event {
                    return if a == Accounted::Surface {
                        Seen::Keep
                    } else {
                        Seen::Drop
                    };
                }
                match Event::parse(p.bytes) {
                    Ok(Event::Le(LeEvent::AdvertisingReport(r))) => {
                        for rep in r.iter() {
                            store(out, &mut n, AdvSummary::from_report(&rep), |a, b| {
                                a.addr == b.addr && a.addr_type == b.addr_type
                            });
                        }
                        Seen::<()>::Drop
                    }
                    _ if is_credit_event(p) => Seen::Drop,
                    _ => Seen::Keep,
                }
            })
            .await;
        match r {
            Err(Error::Timeout { .. }) | Ok(()) => {}
            Err(e) => return Err(e),
        }
        self.le_scan_stop(hal).await?;
        Ok(n)
    }

    /// `hci_acl_create_conn_sync`: cancel a running inquiry, send Create
    /// Connection (packet types from the features, page scan repetition
    /// mode R2, role switch allowed when supported), wait for Connection
    /// Complete for `bdaddr` (`HCI_ACL_CONN_TIMEOUT`); on a timeout send
    /// Create Connection Cancel. A failed connection is
    /// [`Error::Status`] with the event's status.
    pub async fn create_connection<H: Hal>(
        &mut self,
        hal: &H,
        bdaddr: BdAddr,
    ) -> Result<ConnComplete> {
        self.require_up()?;
        if !self.core.bredr_enabled {
            return Err(Unsupported::Bredr.into());
        }
        if self.core.inquiry {
            if let Err(e) = self.run(hal, Opcode::INQUIRY_CANCEL, &[]).await {
                log!(hal, Warn, "bt-hci: Failed to cancel inquiry {e:?}");
            }
            self.core.inquiry = false;
        }
        let i = &self.core.info;
        let cp = CreateConn {
            bdaddr,
            pkt_type: i.pkt_type & !crate::info::pkt::SCO_MASK,
            pscan_rep_mode: 0x02,
            pscan_mode: 0,
            clock_offset: 0,
            role_switch: u8::from(i.features.has(crate::wire::features::lmp::RSWITCH)),
        };
        let t = self.core.cfg.timeouts.acl_conn;
        let r = self
            .command_event(
                hal,
                Opcode::CREATE_CONN,
                &cp.to_bytes(),
                event::EV_CONN_COMPLETE,
                t,
                |e| match e {
                    Event::ConnComplete(c) if c.bdaddr == bdaddr => Some(*c),
                    _ => None,
                },
            )
            .await;
        match r {
            Ok(c) if c.status == 0 => Ok(c),
            Ok(c) => Err(Error::Status {
                opcode: Opcode::CREATE_CONN,
                status: c.status,
            }),
            Err(e @ Error::Timeout { .. }) => {
                let _ = self.run(hal, Opcode::CREATE_CONN_CANCEL, &bdaddr.0).await;
                Err(e)
            }
            Err(e) => Err(e),
        }
    }

    /// `hci_le_create_conn_sync` with the legacy LE Create Connection
    /// command: stop scanning if it runs, connect to `peer` with the
    /// configured parameters and own public address, wait for LE
    /// (Enhanced) Connection Complete (`HCI_LE_CONN_TIMEOUT`); on a
    /// timeout send LE Create Connection Cancel.
    pub async fn le_create_connection<H: Hal>(
        &mut self,
        hal: &H,
        peer_addr_type: u8,
        peer: BdAddr,
    ) -> Result<LeConnComplete> {
        self.require_up()?;
        if !self.core.le_enabled {
            return Err(Unsupported::Le.into());
        }
        if self.core.le_scan {
            self.le_scan_stop(hal).await?;
        }
        let le = self.core.cfg.le;
        let cp = LeCreateConn {
            scan_interval: le.conn_scan_interval,
            scan_window: le.conn_scan_window,
            filter_policy: 0,
            peer_addr_type,
            peer_addr: peer,
            own_address_type: 0,
            conn_interval_min: le.conn_min_interval,
            conn_interval_max: le.conn_max_interval,
            conn_latency: le.conn_latency,
            supervision_timeout: le.supervision_timeout,
            min_ce_len: 0,
            max_ce_len: 0,
        };
        let sub = if init::use_enhanced_conn_complete(&self.core.info, self.core.cfg.quirks) {
            event::LE_EV_ENHANCED_CONN_COMPLETE
        } else {
            event::LE_EV_CONN_COMPLETE
        };
        let t = self.core.cfg.timeouts.le_conn;
        let r = self
            .command_event(
                hal,
                Opcode::LE_CREATE_CONN,
                &cp.to_bytes(),
                sub,
                t,
                |e| match e {
                    Event::Le(LeEvent::ConnComplete(c)) if c.peer_addr == peer || c.status != 0 => {
                        Some(*c)
                    }
                    _ => None,
                },
            )
            .await;
        match r {
            Ok(c) if c.status == 0 => Ok(c),
            Ok(c) => Err(Error::Status {
                opcode: Opcode::LE_CREATE_CONN,
                status: c.status,
            }),
            Err(e @ Error::Timeout { .. }) => {
                let _ = self.run(hal, Opcode::LE_CREATE_CONN_CANCEL, &[]).await;
                Err(e)
            }
            Err(e) => Err(e),
        }
    }

    /// `hci_disconnect_sync`: Disconnect with `reason`
    /// (`HCI_ERROR_REMOTE_USER_TERM` normally) and wait for Disconnection
    /// Complete (`HCI_DISCONN_TIMEOUT`). Returns the reason the event
    /// reports. The connection's in-flight packets return to the pool.
    pub async fn disconnect<H: Hal>(&mut self, hal: &H, handle: u16, reason: u8) -> Result<u8> {
        self.require_up()?;
        if self.core.data.conn(handle).is_none() {
            return Err(Invalid::Handle(handle).into());
        }
        let cp = Disconnect { handle, reason };
        let t = self.core.cfg.timeouts.disconn;
        let (status, reason) = self
            .command_event(
                hal,
                Opcode::DISCONNECT,
                &cp.to_bytes(),
                event::EV_DISCONN_COMPLETE,
                t,
                |e| match e {
                    Event::DisconnComplete {
                        status,
                        handle: h,
                        reason,
                    } if *h == handle => Some((*status, *reason)),
                    _ => None,
                },
            )
            .await?;
        if status != 0 {
            return Err(Error::Status {
                opcode: Opcode::DISCONNECT,
                status,
            });
        }
        Ok(reason)
    }

    /// [`disconnect`](Self::disconnect) with `HCI_ERROR_REMOTE_USER_TERM`.
    pub async fn disconnect_user<H: Hal>(&mut self, hal: &H, handle: u16) -> Result<u8> {
        self.disconnect(hal, handle, ERR_REMOTE_USER_TERM).await
    }
}

/// A credits-only completion or a Number Of Completed Packets: already
/// accounted, of no further interest inside a wait.
fn is_credit_event(p: &Packet<'_>) -> bool {
    p.kind == PacketType::Event && matches!(p.bytes.first(), Some(&event::EV_NUM_COMP_PKTS))
}

/// Insert or replace `v` in `out[..*n]` by `same`; drop it when full.
fn store<T: Copy>(out: &mut [T], n: &mut usize, v: T, same: impl Fn(&T, &T) -> bool) {
    if let Some(slot) = out[..*n].iter_mut().find(|x| same(x, &v)) {
        *slot = v;
    } else if *n < out.len() {
        out[*n] = v;
        *n += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn backlog_fifo_and_compaction() {
        let mut b: Backlog<16> = Backlog::new();
        assert!(b.push(PacketType::Event, &[1, 2, 3]));
        assert!(b.push(PacketType::Acl, &[4, 5, 6, 7]));
        assert!(!b.push(PacketType::Event, &[0; 10]));
        let p = b.pop().unwrap();
        assert_eq!((p.kind, p.bytes), (PacketType::Event, &[1u8, 2, 3][..]));
        // Compaction makes room at the end.
        assert!(b.push(PacketType::Event, &[9; 6]));
        assert_eq!(b.pop().unwrap().bytes, &[4, 5, 6, 7]);
        assert_eq!(b.pop().unwrap().bytes, &[9; 6]);
        assert!(b.pop().is_none() && b.is_empty());
        assert!(!b.push(PacketType::Event, &[0; 14]));
    }

    #[test]
    fn store_dedupes() {
        let mut out = [0u32; 2];
        let mut n = 0;
        for v in [1, 1, 2, 3] {
            store(&mut out, &mut n, v, |a, b| a == b);
        }
        assert_eq!((n, out), (2, [1, 2]));
    }

    #[test]
    fn inquiry_bound() {
        assert_eq!(
            Timeouts::LINUX.inquiry(8),
            Duration::from_millis(8 * 1280 + 2000)
        );
    }
}
