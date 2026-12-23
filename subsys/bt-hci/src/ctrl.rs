//! The control path: configuration, the command channel and the
//! controller bring-up of `net/bluetooth/hci_sync.c`, and the
//! discovery/connection procedures, on [`Control`].
//!
//! The command channel is a sync pair ([`Control::submit`] encodes a
//! command and takes the credit; [`Demux::push`](crate::Demux::push)
//! accounts for the answer; [`Control::take_reply`] returns it), and
//! every `async fn` here is a thin wrapper that submits, sends through the
//! transport and pumps a [`Link`] under one [`Timeouts`] bound.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Control::new`] | `hci_alloc_dev` + `hci_register_dev` (no I/O) |
//! | [`Control::open`] | `hci_dev_open_sync` up to `hdev->open` |
//! | [`Control::init`] | `hci_dev_init_sync` after `hdev->setup`: `hci_init_sync` (stages 1–4) or `hci_unconf_init_sync` |
//! | [`Control::submit`], [`take_reply`](Control::take_reply), [`expire`](Control::expire) | `hci_cmd_work`, `hci_cmd_complete_evt`/`hci_cmd_status_evt`, `hci_cmd_timeout` |
//! | [`Control::command`], [`run`](Control::run) | `__hci_cmd_sync`, `__hci_cmd_sync_status` |
//! | [`Control::command_event`] | `__hci_cmd_sync_ev` / `__hci_cmd_sync_status_sk` with an event |
//! | [`Control::close`] | `hci_dev_close_sync` (Reset with `RESET_ON_CLOSE`, `hdev->close`) |
//! | [`Control::recover`] | `hci_error_reset` (close + open after a hardware error) |
//! | [`Control::inquiry`] | `hci_inquiry` (ioctl): `hci_inquiry_sync` + wait for Inquiry Complete |
//! | [`Control::le_scan`] | `hci_active_scan_sync`'s legacy path: scan parameters, enable, collect, disable |
//! | [`Control::create_connection`] | `hci_acl_create_conn_sync` |
//! | [`Control::le_create_connection`] | `hci_le_create_conn_sync` (legacy command) |
//! | [`Control::disconnect`] | `hci_disconnect_sync` |

use core::time::Duration;
use hw::Hal;

use hw::lifecycle;
use hw::time::{ms, s, us};
use hw::{Bound, Instant, Label, log, wait};

use crate::data::Inbound;
use crate::demux::{Demux, Link};
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait, status};
use crate::flow::CmdFlow;
use crate::info::{ControllerInfo, ERR_REMOTE_USER_TERM};
use crate::init::{self, Host};
use crate::quirks::{BROKEN_TABLE, Quirks};
use crate::transport::{Packet, Transport, XportError};
use crate::wire::cmd::{
    self, CreateConn, Disconnect, Inquiry, LeCreateConn, LeScanEnable, LeScanParam,
};
use crate::wire::event::{
    self, AdvReport, ConnComplete, Event, InquiryResponse, LeConnComplete, LeEvent, MAX_AD_LENGTH,
};
use crate::wire::{BdAddr, COMMAND_HDR_SIZE, MAX_COMMAND_PLEN, Opcode, encode_command};

/// Every bounded wait and fixed delay, with Linux's values. Each
/// [`Bound`]'s `poll` is how often the transport is looked at while a
/// control-path wait is outstanding (an interrupt-driven caller wakes
/// the future itself, since a [`hw::Sleep`] may return early).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// A command's Command Complete/Status (`HCI_CMD_TIMEOUT`, 2 s).
    pub cmd: Bound,
    /// Commands a vendor setup sends during bring-up, and the Reset on
    /// close (`HCI_INIT_TIMEOUT`, 10 s; `__hci_reset_sync`).
    pub init_cmd: Bound,
    /// Command credits stuck at zero (`HCI_NCMD_TIMEOUT`, 4 s).
    pub ncmd: Bound,
    /// A BR/EDR connection attempt (`HCI_ACL_CONN_TIMEOUT`, 20 s).
    pub acl_conn: Bound,
    /// An LE connection attempt (`HCI_LE_CONN_TIMEOUT`, 20 s).
    pub le_conn: Bound,
    /// Disconnection Complete (`HCI_DISCONN_TIMEOUT`, 2 s).
    pub disconn: Bound,
    /// ACL pool empty with nothing sent (`HCI_ACL_TX_TIMEOUT`, 45 s), for
    /// the caller's [`DataFlow::stalled`](crate::DataFlow::stalled) check.
    pub acl_tx: Duration,
    /// One unit of Inquiry_Length (1.28 s, Vol 4 Part E §7.1.1).
    pub inquiry_unit: Duration,
    /// Slack on top of an inquiry's announced length before giving up on
    /// Inquiry Complete (Linux waits on the `HCI_INQUIRY` bit without a
    /// bound; one `HCI_CMD_TIMEOUT` here).
    pub inquiry_slack: Bound,
}

impl Timeouts {
    /// Linux's values, looked at every 100 µs.
    pub const LINUX: Self = Self {
        cmd: Bound::new(s(2), us(100)),
        init_cmd: Bound::new(s(10), us(100)),
        ncmd: Bound::new(s(4), us(100)),
        acl_conn: Bound::new(s(20), us(100)),
        le_conn: Bound::new(s(20), us(100)),
        disconn: Bound::new(s(2), us(100)),
        acl_tx: s(45),
        inquiry_unit: ms(1280),
        inquiry_slack: Bound::new(s(2), us(100)),
    };

    /// The bound on an inquiry of `length` units.
    #[must_use]
    pub fn inquiry(&self, length: u8) -> Bound {
        let s = self.inquiry_slack;
        s.with_limit(self.inquiry_unit * u32::from(length) + s.limit)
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
    /// The controller's quirks, from the transport's id table. Fixed at
    /// attach; what a vendor setup finds later is [`Detected`].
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

/// What a vendor setup hook found at run time (`hci_set_quirk` /
/// `hci_clear_quirk` in `hdev->setup`, such as `btusb_setup_csr`'s clone
/// test), kept apart from the [`Config::quirks`] the transport's table
/// gave at attach so a caller can tell configuration from observation.
/// The quirks in force are `Config::quirks` with `set` added and `clear`
/// removed ([`Control::quirks`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Detected {
    /// Quirks the setup found the controller needs.
    pub set: Quirks,
    /// Quirks of the table row the setup found do not apply.
    pub clear: Quirks,
}

impl Detected {
    /// Nothing found.
    pub const NONE: Self = Self {
        set: Quirks::NONE,
        clear: Quirks::NONE,
    };

    /// `configured` with these findings applied.
    #[must_use]
    pub const fn apply(self, configured: Quirks) -> Quirks {
        configured.with(self.set).without(self.clear)
    }
}

/// Where the controller is in its lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum State {
    /// Transport closed (after attach, or after [`Control::close`]).
    Closed,
    /// Transport open; a vendor setup may run (`HCI_RUNNING`, before init).
    Open,
    /// Initialised and usable (`HCI_UP`).
    Up,
    /// Up but unconfigured (`HCI_UNCONFIGURED`): only the basic reads ran.
    Unconfigured,
}

hw::staged! {
    State {
        Closed => Stopped,
        Open => Handoff,
        Up => Running,
        Unconfigured => Configured,
    }
}

/// Steps whose failure Linux ignores, as [`hw::ignore`] labels.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Step {
    /// `hci_dev_close_sync` inside `hci_error_reset`.
    Close,
    /// Create Connection Cancel after `HCI_ACL_CONN_TIMEOUT`.
    CreateConnCancel,
    /// LE Create Connection Cancel after `HCI_LE_CONN_TIMEOUT`.
    LeCreateConnCancel,
}

impl Label for Step {
    const DEVICE: &'static str = crate::DEVICE;
    fn name(&self) -> &'static str {
        match self {
            Self::Close => "Close",
            Self::CreateConnCancel => "CreateConnCancel",
            Self::LeCreateConnCancel => "LeCreateConnCancel",
        }
    }
}

/// Command-channel counters (the control half of `hdev->stat`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Stats {
    /// Commands sent.
    pub cmd_tx: u32,
    /// Events received.
    pub evt_rx: u32,
    /// Malformed events dropped.
    pub err_rx: u32,
    /// Command timeouts.
    pub cmd_timeouts: u32,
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

/// One encoded command packet, ready for [`Transport::send_command`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Command {
    buf: [u8; COMMAND_HDR_SIZE + MAX_COMMAND_PLEN],
    len: usize,
    opcode: Opcode,
}

impl Command {
    /// The packet, header first.
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }
    /// Its opcode.
    #[must_use]
    pub const fn opcode(&self) -> Opcode {
        self.opcode
    }
}

/// One device seen by [`Control::le_scan`] (the last report wins).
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
    /// Advertising data, the first bytes of a longer extended report.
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

/// What a control-path wait does with a packet it was shown.
enum Seen<T> {
    /// Not for this wait: hand it to the caller (`Link::deliver`).
    Pass,
    /// Consumed by this wait.
    Took,
    /// The wait is over (the packet is consumed).
    Done(T),
}

/// The control side of one HCI controller: configuration, the command
/// channel (credit, the outstanding command, its reply), what bring-up
/// learnt, and the host-side flags (`HCI_INQUIRY`, `HCI_LE_SCAN`, ..).
/// It owns no transport and no data-path state: its `async` methods
/// borrow both through a [`Link`] while they wait.
#[derive(Debug, Clone)]
pub struct Control {
    cfg: Config,
    detected: Detected,
    info: ControllerInfo,
    cmd: CmdFlow,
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
    /// The outstanding command was answered; `reply*` hold the answer.
    answered: bool,
    reply: [u8; 256],
    reply_len: usize,
    reply_status: u8,
    stats: Stats,
}

impl Control {
    /// Attach: keep the configuration; touches nothing.
    #[must_use]
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            detected: Detected::NONE,
            info: ControllerInfo::NEW,
            cmd: CmdFlow::new(),
            state: State::Closed,
            bredr_enabled: cfg.host.bredr,
            le_enabled: cfg.host.le,
            auth: false,
            inquiry: false,
            le_scan: false,
            answered: false,
            reply: [0; 256],
            reply_len: 0,
            reply_status: 0,
            stats: Stats {
                cmd_tx: 0,
                evt_rx: 0,
                err_rx: 0,
                cmd_timeouts: 0,
            },
        }
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The quirks in force: [`Config::quirks`] with [`Detected`] applied.
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.detected.apply(self.cfg.quirks)
    }
    /// What a vendor setup found.
    #[must_use]
    pub const fn detected(&self) -> Detected {
        self.detected
    }
    /// Record what a vendor setup found (`hci_set_quirk` in
    /// `hdev->setup`). Only between [`open`](Self::open) and
    /// [`init`](Self::init), where Linux's setup hooks run.
    pub fn set_detected(&mut self, d: Detected) -> Result<()> {
        if self.state != State::Open {
            return Err(Invalid::State.into());
        }
        self.detected = d;
        Ok(())
    }
    /// The bounds in force.
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// What bring-up read.
    #[must_use]
    pub const fn info(&self) -> &ControllerInfo {
        &self.info
    }
    /// Command credit state.
    #[must_use]
    pub const fn cmd_flow(&self) -> &CmdFlow {
        &self.cmd
    }
    /// Lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Counters.
    #[must_use]
    pub const fn stats(&self) -> &Stats {
        &self.stats
    }
    /// Effective `HCI_LE_ENABLED`.
    #[must_use]
    pub const fn le_enabled(&self) -> bool {
        self.le_enabled
    }
    /// Effective `HCI_BREDR_ENABLED`.
    #[must_use]
    pub const fn bredr_enabled(&self) -> bool {
        self.bredr_enabled
    }
    /// `HCI_INQUIRY`: an inquiry runs (cleared by Inquiry Complete).
    #[must_use]
    pub const fn inquiring(&self) -> bool {
        self.inquiry
    }
    /// `HCI_LE_SCAN`: LE scanning is enabled.
    #[must_use]
    pub const fn le_scanning(&self) -> bool {
        self.le_scan
    }

    // ---------------------------------------------------------------
    // The command channel: sync primitives
    // ---------------------------------------------------------------

    /// Encode `op` with `params` and take the command credit
    /// (`hci_cmd_work`). `Ok(None)` when the controller has no credit
    /// now: an event carrying `Num_HCI_Command_Packets` will bring one
    /// (watch [`cmd_flow`](Self::cmd_flow); after
    /// [`Timeouts::ncmd`] Linux gives up and resets). Send the packet
    /// with [`Transport::send_command`]; call
    /// [`unsubmit`](Self::unsubmit) if that fails. Never waits.
    pub fn submit(&mut self, op: Opcode, params: &[u8]) -> Result<Option<Command>> {
        if self.state == State::Closed {
            return Err(Invalid::State.into());
        }
        let mut buf = [0u8; COMMAND_HDR_SIZE + MAX_COMMAND_PLEN];
        let len = encode_command(&mut buf, op, params)?;
        if !self.cmd.sent(op) {
            return Ok(None);
        }
        self.answered = false;
        self.stats.cmd_tx += 1;
        Ok(Some(Command {
            buf,
            len,
            opcode: op,
        }))
    }

    /// The transport did not take the submitted command: nothing reached
    /// the controller, so its credit comes back.
    pub fn unsubmit(&mut self) {
        self.cmd.forget();
        self.stats.cmd_tx = self.stats.cmd_tx.saturating_sub(1);
    }

    /// The outstanding command got no answer within its bound
    /// (`hci_cmd_timeout`): forget it and restore the credit so the next
    /// command can go.
    pub fn expire(&mut self) {
        self.stats.cmd_timeouts += 1;
        self.cmd.forget();
    }

    /// The answer to the last submitted command, once, after
    /// [`Demux::push`] has seen its Command Complete or Command Status.
    /// Its return parameters have already been applied to
    /// [`info`](Self::info).
    pub fn take_reply(&mut self) -> Option<Reply<'_>> {
        if !core::mem::take(&mut self.answered) {
            return None;
        }
        Some(self.reply())
    }

    /// The state `open` leaves, without a transport (proof harnesses).
    #[cfg(kani)]
    pub(crate) fn force_open(&mut self) {
        self.state = State::Open;
    }

    fn reply(&self) -> Reply<'_> {
        Reply {
            status: self.reply_status,
            params: &self.reply[..self.reply_len],
        }
    }

    /// The command channel's share of an event (`hci_event_packet`'s
    /// bookkeeping): credits and the outstanding command's answer, the
    /// `hci_cc_*` record updates, Inquiry Complete.
    #[inline]
    pub(crate) fn on_event(&mut self, ev: &Event<'_>, now: Instant) {
        self.stats.evt_rx += 1;
        match *ev {
            Event::CmdComplete {
                ncmd,
                opcode,
                params,
            } => {
                if self.cmd.answered(opcode, ncmd, now) {
                    self.reply_status = self.info.apply(opcode, params, self.quirks());
                    let n = params.len().min(self.reply.len());
                    self.reply[..n].copy_from_slice(&params[..n]);
                    self.reply_len = n;
                    self.answered = true;
                    if opcode == Opcode::WRITE_AUTH_ENABLE && self.reply_status == 0 {
                        // hci_cc_write_auth_enable mirrors the parameter.
                        self.auth = !self.auth;
                    }
                }
            }
            Event::CmdStatus {
                status,
                ncmd,
                opcode,
            } => {
                if self.cmd.answered(opcode, ncmd, now) {
                    self.reply_status = status;
                    self.reply_len = 0;
                    self.answered = true;
                }
            }
            Event::InquiryComplete { .. } => self.inquiry = false,
            _ => {}
        }
    }

    /// An event that did not decode.
    #[inline]
    pub(crate) fn on_malformed(&mut self) {
        self.stats.evt_rx += 1;
        self.stats.err_rx += 1;
    }

    // ---------------------------------------------------------------
    // The command channel: async wrappers
    // ---------------------------------------------------------------

    /// Pump `link` until `seen` ends the wait, within `bound`: every
    /// packet goes through [`Demux`], the ones `seen` passes on go to
    /// `link.deliver`. A Hardware Error event ends any wait with
    /// [`Fault::Hardware`] (after being delivered).
    async fn pump<H, X, F, T, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        what: Wait,
        bound: Bound,
        mut seen: impl FnMut(&mut Self, &Inbound<'_>) -> Seen<T>,
    ) -> Result<T>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        let Link {
            xport,
            data,
            deliver,
        } = link;
        let r = wait::until(hal, what, bound, || {
            loop {
                let now = hal.now();
                let p = match xport.recv(hal) {
                    Ok(Some(p)) => p,
                    Ok(None) => return None,
                    Err(e) => return Some(Err(e.into())),
                };
                let inb = Demux::new(&mut *self, &mut **data).push(now, p);
                if let Inbound::Event(Event::HardwareError { code }) = inb {
                    deliver(p, inb);
                    return Some(Err(Fault::Hardware { code }.into()));
                }
                match seen(&mut *self, &inb) {
                    Seen::Done(v) => return Some(Ok(v)),
                    Seen::Took => {}
                    Seen::Pass => deliver(p, inb),
                }
            }
        })
        .await;
        r?
    }

    /// Send `op` with `params` and wait for its Command Complete or Command
    /// Status (`__hci_cmd_sync`), within `bound`. Waits first for a
    /// command credit (`HCI_NCMD_TIMEOUT`). On a timeout the command is
    /// forgotten and the credit restored (`hci_cmd_timeout`). The reply's
    /// return parameters have already been applied to
    /// [`info`](Self::info).
    pub async fn command_bound<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        op: Opcode,
        params: &[u8],
        bound: Bound,
    ) -> Result<Reply<'_>>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        // At most twice: the credit wait returns only once one is free.
        let cmd = loop {
            if let Some(c) = self.submit(op, params)? {
                break c;
            }
            let ncmd = self.cfg.timeouts.ncmd;
            self.pump(hal, link, Wait::CommandCredit, ncmd, |c, _| {
                if c.cmd.can_send() {
                    Seen::Done(())
                } else {
                    Seen::Pass
                }
            })
            .await?;
        };
        if let Err(e) = link.xport.send_command(hal, cmd.bytes()).await {
            self.unsubmit();
            return Err(e.into());
        }
        let r = self
            .pump(hal, link, Wait::Command(op), bound, |c, _| {
                if core::mem::take(&mut c.answered) {
                    Seen::Done(())
                } else {
                    Seen::Pass
                }
            })
            .await;
        if let Err(e) = r {
            if matches!(e, Error::Timeout { .. }) {
                self.expire();
            }
            return Err(e);
        }
        Ok(self.reply())
    }

    /// [`command_bound`](Self::command_bound) with `HCI_CMD_TIMEOUT`.
    pub async fn command<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        op: Opcode,
        params: &[u8],
    ) -> Result<Reply<'_>>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        let t = self.cfg.timeouts.cmd;
        self.command_bound(hal, link, op, params, t).await
    }

    /// `__hci_cmd_sync_status`: send and require status 0.
    pub async fn run<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        op: Opcode,
        params: &[u8],
    ) -> Result<()>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        match self.command(hal, link, op, params).await?.status {
            0 => Ok(()),
            s => Err(status(op, s)),
        }
    }

    /// `__hci_cmd_sync_status_sk` with an event: send `op`, require a
    /// successful Command Status, then wait within `bound` for the event
    /// `pick` accepts. `event` names it for a timeout.
    #[allow(clippy::too_many_arguments)]
    pub async fn command_event<H, X, F, T, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        op: Opcode,
        params: &[u8],
        event: u8,
        bound: Bound,
        pick: impl FnMut(&Event<'_>) -> Option<T>,
    ) -> Result<T>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        self.run(hal, link, op, params).await?;
        self.await_event(hal, link, op, event, bound, pick).await
    }

    /// Wait within `bound` for the event `pick` accepts after `op`.
    async fn await_event<H, X, F, T, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        opcode: Opcode,
        event: u8,
        bound: Bound,
        mut pick: impl FnMut(&Event<'_>) -> Option<T>,
    ) -> Result<T>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        let what = Wait::Event { opcode, event };
        self.pump(hal, link, what, bound, |_, inb| match inb {
            Inbound::Event(e) => pick(e).map_or(Seen::Pass, Seen::Done),
            _ => Seen::Pass,
        })
        .await
    }

    // ---------------------------------------------------------------
    // Lifecycle
    // ---------------------------------------------------------------

    /// `hci_dev_open_sync` up to `hdev->open`: open the transport, one
    /// command credit (`atomic_set(&hdev->cmd_cnt, 1)`). A vendor setup
    /// may now send commands; then call [`init`](Self::init).
    pub async fn open<H: Hal, X: Transport>(&mut self, hal: &H, xport: &mut X) -> Result<()> {
        if self.state != State::Closed {
            return Err(Invalid::State.into());
        }
        xport.open(hal).await?;
        self.cmd.reset();
        self.answered = false;
        lifecycle::enter(hal, &mut self.state, State::Open);
        Ok(())
    }

    /// `hci_dev_init_sync` after setup: warn about broken-command quirks
    /// (`hci_broken_table`), run `hci_unconf_init_sync` for a raw or
    /// unconfigured controller and `hci_init_sync` (stages 1–4) otherwise,
    /// then fill the data path's credits from the buffer sizes read.
    pub async fn init<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
    ) -> Result<&ControllerInfo>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        if self.state != State::Open {
            return Err(Invalid::State.into());
        }
        let q = self.quirks();
        for (quirk, msg) in BROKEN_TABLE {
            if q.contains(*quirk) {
                log!(hal, Warn, "{msg}");
            }
        }
        self.info = ControllerInfo::NEW;
        self.bredr_enabled = self.cfg.host.bredr;
        self.le_enabled = self.cfg.host.le;
        self.auth = false;
        link.data.reset();
        let unconfigured = q.intersects(
            Quirks::EXTERNAL_CONFIG | Quirks::INVALID_BDADDR | Quirks::USE_BDADDR_PROPERTY,
        );
        if q.contains(Quirks::RAW_DEVICE) {
            lifecycle::enter(hal, &mut self.state, State::Unconfigured);
            return Ok(&self.info);
        }
        if unconfigured {
            // hci_unconf_init_sync -> hci_init0_sync.
            if !q.contains(Quirks::RESET_ON_CLOSE) {
                self.run(hal, link, Opcode::RESET, &[]).await?;
            }
            self.run(hal, link, Opcode::READ_LOCAL_VERSION, &[]).await?;
            self.run(hal, link, Opcode::READ_BD_ADDR, &[]).await?;
            lifecycle::enter(hal, &mut self.state, State::Unconfigured);
            return Ok(&self.info);
        }
        self.init1(hal, link).await?;
        self.init2(hal, link).await?;
        self.init3(hal, link).await?;
        self.init4(hal, link).await?;
        link.data.configure(&self.info);
        lifecycle::enter(hal, &mut self.state, State::Up);
        let i = &self.info;
        log!(
            hal,
            Info,
            "up: {} HCI ver {} rev {:#06x} LMP subver {:#06x} manufacturer {}",
            i.bdaddr,
            i.version.hci_ver,
            i.version.hci_rev,
            i.version.lmp_subver,
            i.version.manufacturer
        );
        Ok(&self.info)
    }

    /// [`open`](Self::open) then [`init`](Self::init) (no vendor setup).
    pub async fn up<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
    ) -> Result<&ControllerInfo>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        self.open(hal, &mut *link.xport).await?;
        self.init(hal, link).await
    }

    /// `hci_init1_sync`: Reset (unless `RESET_ON_CLOSE`), Read Local
    /// Supported Features, Read Local Version Information, Read BD_ADDR.
    async fn init1<H: Hal, X: Transport, F: FnMut(Packet<'_>, Inbound<'_>), const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
    ) -> Result<()> {
        if !self.quirks().contains(Quirks::RESET_ON_CLOSE) {
            self.run(hal, link, Opcode::RESET, &[]).await?;
        }
        self.run(hal, link, Opcode::READ_LOCAL_FEATURES, &[])
            .await?;
        self.run(hal, link, Opcode::READ_LOCAL_VERSION, &[]).await?;
        self.run(hal, link, Opcode::READ_BD_ADDR, &[]).await
    }

    /// `hci_init2_sync`: `hci_init2`, then `br_init2` or `le_init2` by
    /// what the controller supports.
    async fn init2<H: Hal, X: Transport, F: FnMut(Packet<'_>, Inbound<'_>), const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
    ) -> Result<()> {
        let q = self.quirks();
        let h = self.cfg.host;
        if init::read_local_commands(&self.info, q) {
            self.run(hal, link, Opcode::READ_LOCAL_COMMANDS, &[])
                .await?;
        }
        if init::write_ssp_mode(&self.info, &h) {
            // "force the minimum max_page to 1 at least".
            self.info.features.max_page = 1;
            self.run(hal, link, Opcode::WRITE_SSP_MODE, &[1]).await?;
        }
        if init::write_eir(&self.info, &h) {
            self.run(hal, link, Opcode::WRITE_EIR, &[0u8; 241]).await?;
        }
        if let Some(m) = init::inquiry_mode(&self.info, q) {
            self.run(hal, link, Opcode::WRITE_INQUIRY_MODE, &[m])
                .await?;
        }
        if self.info.features.inq_tx_pwr() {
            self.run(hal, link, Opcode::READ_INQ_RSP_TX_POWER, &[])
                .await?;
        }
        if self.info.features.ext_features() {
            self.run(hal, link, Opcode::READ_LOCAL_EXT_FEATURES, &[1])
                .await?;
        }
        if let Some(v) = init::auth_enable(&h, self.auth) {
            self.run(hal, link, Opcode::WRITE_AUTH_ENABLE, &[v]).await?;
        }
        if self.info.features.bredr() {
            // br_init2.
            self.run(hal, link, Opcode::READ_BUFFER_SIZE, &[]).await?;
            self.run(hal, link, Opcode::READ_CLASS_OF_DEV, &[]).await?;
            self.run(hal, link, Opcode::READ_LOCAL_NAME, &[]).await?;
            if self.info.read_voice_setting_capable(q) {
                self.run(hal, link, Opcode::READ_VOICE_SETTING, &[]).await?;
            }
            self.run(hal, link, Opcode::READ_NUM_SUPPORTED_IAC, &[])
                .await?;
            self.run(hal, link, Opcode::READ_CURRENT_IAC_LAP, &[])
                .await?;
            // hci_clear_event_filter_sync: only with HCI_EVENT_FILTER_CONFIGURED,
            // which is never set at bring-up.
            self.run(hal, link, Opcode::WRITE_CA_TIMEOUT, &cmd::le16(0x7d00))
                .await?;
            if init::write_sync_flowctl(&self.info, q) {
                self.run(hal, link, Opcode::WRITE_SYNC_FLOWCTL, &[1])
                    .await?;
            }
        } else {
            self.bredr_enabled = false;
        }
        if self.info.features.le() {
            // le_init2.
            self.run(hal, link, Opcode::LE_READ_LOCAL_FEATURES, &[])
                .await?;
            if init::le_buffer_size_v2(&self.info) {
                self.run(hal, link, Opcode::LE_READ_BUFFER_SIZE_V2, &[])
                    .await?;
            } else {
                self.run(hal, link, Opcode::LE_READ_BUFFER_SIZE, &[])
                    .await?;
            }
            self.run(hal, link, Opcode::LE_READ_SUPPORTED_STATES, &[])
                .await?;
            if !self.info.features.bredr() {
                // "LE-only controllers have LE implicitly enabled".
                self.le_enabled = true;
            }
        }
        Ok(())
    }

    /// `hci_init3_sync`: `hci_init3`, then `le_init3`.
    async fn init3<H: Hal, X: Transport, F: FnMut(Packet<'_>, Inbound<'_>), const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
    ) -> Result<()> {
        let q = self.quirks();
        let h = self.cfg.host;
        if let Some(m) = init::event_mask(&self.info, q, &h) {
            self.run(hal, link, Opcode::SET_EVENT_MASK, &m).await?;
        }
        if init::read_stored_link_key(&self.info, q) {
            self.run(
                hal,
                link,
                Opcode::READ_STORED_LINK_KEY,
                &cmd::addr_and_flag(BdAddr::ANY, 1),
            )
            .await?;
        }
        if let Some(p) = init::link_policy(&self.info) {
            self.run(hal, link, Opcode::WRITE_DEF_LINK_POLICY, &cmd::le16(p))
                .await?;
        }
        if self.info.commands.has(8, 0x01) {
            self.run(hal, link, Opcode::READ_PAGE_SCAN_ACTIVITY, &[])
                .await?;
        }
        if init::read_err_data_reporting(&self.info, q) {
            self.run(hal, link, Opcode::READ_DEF_ERR_DATA_REPORTING, &[])
                .await?;
        }
        if init::read_page_scan_type(&self.info, q) {
            self.run(hal, link, Opcode::READ_PAGE_SCAN_TYPE, &[])
                .await?;
        }
        for page in init::ext_feature_pages(&self.info) {
            self.run(hal, link, Opcode::READ_LOCAL_EXT_FEATURES, &[page])
                .await?;
        }
        if !self.info.features.le() {
            return Ok(());
        }
        // le_init3.
        let m = init::le_event_mask(&self.info, q);
        self.run(hal, link, Opcode::LE_SET_EVENT_MASK, &m).await?;
        let i = &self.info;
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
            self.run(hal, link, Opcode::LE_READ_ADV_TX_POWER, &[])
                .await?;
        }
        if tx {
            self.run(hal, link, Opcode::LE_READ_TRANSMIT_POWER, &[])
                .await?;
        }
        if accept {
            self.run(hal, link, Opcode::LE_READ_ACCEPT_LIST_SIZE, &[])
                .await?;
        }
        if clear_accept {
            self.run(hal, link, Opcode::LE_CLEAR_ACCEPT_LIST, &[])
                .await?;
        }
        if resolv {
            self.run(hal, link, Opcode::LE_READ_RESOLV_LIST_SIZE, &[])
                .await?;
        }
        if clear_resolv {
            self.run(hal, link, Opcode::LE_CLEAR_RESOLV_LIST, &[])
                .await?;
        }
        if rpa {
            self.run(
                hal,
                link,
                Opcode::LE_SET_RPA_TIMEOUT,
                &cmd::le16(h.rpa_timeout),
            )
            .await?;
        }
        if dle {
            self.run(hal, link, Opcode::LE_READ_MAX_DATA_LEN, &[])
                .await?;
            self.run(hal, link, Opcode::LE_READ_DEF_DATA_LEN, &[])
                .await?;
        }
        if ext_adv {
            self.run(hal, link, Opcode::LE_READ_NUM_SUPPORTED_ADV_SETS, &[])
                .await?;
        }
        let host = Host {
            le: self.le_enabled,
            ..h
        };
        if let Some((le, simul)) = init::le_host_supported(&self.info, &host) {
            self.run(hal, link, Opcode::WRITE_LE_HOST_SUPPORTED, &[le, simul])
                .await?;
        }
        // hci_le_set_host_features_sync: CIS (bit 32) and Channel Sounding
        // (bit 47) host support.
        let lf = self.info.le_features;
        if lf.cis() {
            let iso = u8::from(self.le_enabled && lf.iso());
            self.set_host_feature(hal, link, 32, iso).await?;
        }
        if lf.cs() {
            self.set_host_feature(hal, link, 47, 1).await?;
        }
        Ok(())
    }

    /// `hci_le_set_host_feature_sync` (v2 when the controller has the LL
    /// extended feature set and lists the command).
    async fn set_host_feature<
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
        const N: usize,
    >(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        bit: u16,
        value: u8,
    ) -> Result<()> {
        let i = &self.info;
        if i.le_features.ll_ext_feature() && i.commands.has(47, 1 << 4) {
            let b = bit.to_le_bytes();
            return self
                .run(
                    hal,
                    link,
                    Opcode::LE_SET_HOST_FEATURE_V2,
                    &[b[0], b[1], value],
                )
                .await;
        }
        if bit > 255 {
            return Ok(());
        }
        self.run(hal, link, Opcode::LE_SET_HOST_FEATURE, &[bit as u8, value])
            .await
    }

    /// `hci_init4_sync`: `hci_init4`, then `le_init4`.
    #[allow(clippy::many_single_char_names)]
    async fn init4<H: Hal, X: Transport, F: FnMut(Packet<'_>, Inbound<'_>), const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
    ) -> Result<()> {
        let q = self.quirks();
        let h = self.cfg.host;
        if init::delete_stored_link_key(&self.info, q) {
            self.run(
                hal,
                link,
                Opcode::DELETE_STORED_LINK_KEY,
                &cmd::addr_and_flag(BdAddr::ANY, 1),
            )
            .await?;
        }
        if let Some(m) = init::event_mask_page2(&self.info) {
            self.run(hal, link, Opcode::SET_EVENT_MASK_PAGE_2, &m)
                .await?;
        }
        if self.info.commands.has(41, 0x08) {
            self.run(hal, link, Opcode::READ_LOCAL_PAIRING_OPTS, &[])
                .await?;
        }
        if init::mws_transport_config(&self.info, q) {
            self.run(hal, link, Opcode::GET_MWS_TRANSPORT_CONFIG, &[])
                .await?;
        }
        if self.info.features.sync_train() {
            self.run(hal, link, Opcode::READ_SYNC_TRAIN_PARAMS, &[])
                .await?;
        }
        if init::write_sc_support(&self.info, &h) {
            self.run(hal, link, Opcode::WRITE_SC_SUPPORT, &[1]).await?;
        }
        if let Some(v) = init::write_err_data_reporting(&self.info, q, &h) {
            self.run(hal, link, Opcode::WRITE_DEF_ERR_DATA_REPORTING, &[v])
                .await?;
            self.info.err_data_reporting = v;
        }
        if !self.info.features.le() {
            return Ok(());
        }
        // le_init4.
        if self
            .info
            .le_features
            .has(crate::wire::features::le::DATA_LEN_EXT)
        {
            let m = self.info.le_max;
            let (l, t) = (m.tx_len.to_le_bytes(), m.tx_time.to_le_bytes());
            self.run(
                hal,
                link,
                Opcode::LE_WRITE_DEF_DATA_LEN,
                &[l[0], l[1], t[0], t[1]],
            )
            .await?;
        }
        if let Some((all, tx, rx)) = init::default_phy(&self.info, q) {
            self.run(hal, link, Opcode::LE_SET_DEFAULT_PHY, &[all, tx, rx])
                .await?;
        }
        Ok(())
    }

    /// `hci_dev_close_sync`: HCI Reset first when the controller wants it
    /// on close (`HCI_QUIRK_RESET_ON_CLOSE`), then close the transport;
    /// every connection is gone.
    pub async fn close<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
    ) -> Result<()>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        if self.state == State::Closed {
            return Ok(());
        }
        let mut r = Ok(());
        if self.quirks().contains(Quirks::RESET_ON_CLOSE) && self.state == State::Up {
            let t = self.cfg.timeouts.init_cmd;
            r = self
                .command_bound(hal, link, Opcode::RESET, &[], t)
                .await
                .map(drop);
        }
        let x = link.xport.close(hal).await;
        lifecycle::enter(hal, &mut self.state, State::Closed);
        link.data.reset();
        self.cmd.reset();
        self.answered = false;
        self.inquiry = false;
        self.le_scan = false;
        match (r, x) {
            (Err(Error::Gone), _) | (_, Err(XportError::Gone)) => Err(Error::Gone),
            (_, Err(e)) => Err(e.into()),
            (r, Ok(())) => r,
        }
    }

    /// `hci_error_reset`: after a Hardware Error or a controller that
    /// stopped accepting commands, close (its result ignored, as Linux
    /// does) and bring it up again.
    pub async fn recover<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
    ) -> Result<&ControllerInfo>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        // linux: hci_error_reset() ignores hci_dev_do_close()'s result.
        let closed = self.close(hal, link).await;
        hw::ignore(hal, Step::Close, closed);
        self.up(hal, link).await
    }

    // ---------------------------------------------------------------
    // Discovery and connections
    // ---------------------------------------------------------------

    fn require_up(&self) -> Result<()> {
        match self.state {
            State::Up => Ok(()),
            State::Unconfigured => Err(Unsupported::Unconfigured.into()),
            _ => Err(Invalid::State.into()),
        }
    }

    /// `hci_inquiry_sync`: start a General Inquiry of `length` × 1.28 s
    /// (Command Status) and set `HCI_INQUIRY`. Inquiry Result events then
    /// arrive through [`Demux::push`]; Inquiry Complete clears
    /// [`inquiring`](Self::inquiring). The sync half of
    /// [`inquiry`](Self::inquiry), for a caller that keeps its own loop.
    pub async fn inquiry_start<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        length: u8,
        num_rsp: u8,
    ) -> Result<()>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        self.require_up()?;
        if !self.bredr_enabled {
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
        self.run(hal, link, Opcode::INQUIRY, &cp.to_bytes()).await?;
        self.inquiry = true;
        Ok(())
    }

    /// `hci_inquiry`: [`inquiry_start`](Self::inquiry_start), then collect
    /// the responses into `out` (one entry per address, the latest
    /// response wins, as the inquiry cache does) until Inquiry Complete,
    /// and return how many were stored. Responses beyond `out.len()` are
    /// dropped.
    pub async fn inquiry<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        length: u8,
        num_rsp: u8,
        out: &mut [InquiryResponse],
    ) -> Result<usize>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        self.inquiry_start(hal, link, length, num_rsp).await?;
        let mut n = 0usize;
        let what = Wait::Event {
            opcode: Opcode::INQUIRY,
            event: event::EV_INQUIRY_COMPLETE,
        };
        let t = self.cfg.timeouts.inquiry(length);
        let r = self
            .pump(hal, link, what, t, |_, inb| match inb {
                Inbound::Event(Event::InquiryResult(r)) => {
                    for rsp in r.iter() {
                        store(out, &mut n, rsp, |a, b| a.bdaddr == b.bdaddr);
                    }
                    Seen::Took
                }
                Inbound::Event(Event::InquiryComplete { status }) => Seen::Done(*status),
                _ => Seen::Pass,
            })
            .await;
        self.inquiry = false;
        match r? {
            0 => Ok(n),
            s => Err(status(Opcode::INQUIRY, s)),
        }
    }

    /// Inquiry Cancel.
    pub async fn inquiry_cancel<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
    ) -> Result<()>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        self.require_up()?;
        self.run(hal, link, Opcode::INQUIRY_CANCEL, &[]).await?;
        self.inquiry = false;
        Ok(())
    }

    /// Turn the host's LE support on or off on a dual-mode controller
    /// (Write LE Host Supported, what `hci_powered_update_sync` does when
    /// mgmt enables LE) and record `HCI_LE_ENABLED`.
    pub async fn set_le_enabled<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        enable: bool,
    ) -> Result<()>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        self.require_up()?;
        if !self.info.features.le() {
            return Err(Unsupported::Le.into());
        }
        if self.info.features.bredr() {
            self.run(
                hal,
                link,
                Opcode::WRITE_LE_HOST_SUPPORTED,
                &[u8::from(enable), 0],
            )
            .await?;
            let p = &mut self.info.features.pages[1][0];
            *p = if enable { *p | 0x02 } else { *p & !0x02 };
        }
        self.le_enabled = enable;
        Ok(())
    }

    /// LE Set Scan Parameters + LE Set Scan Enable (legacy scanning), with
    /// the configured interval/window, own public address, accept-all
    /// filter and duplicate filtering on (`hci_active_scan_sync`'s
    /// defaults). Advertising reports then arrive through
    /// [`Demux::push`].
    pub async fn le_scan_start<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        active: bool,
    ) -> Result<()>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        self.require_up()?;
        if !self.le_enabled {
            return Err(Unsupported::Le.into());
        }
        let le = self.cfg.le;
        let p = LeScanParam {
            scan_type: u8::from(active),
            interval: le.scan_interval,
            window: le.scan_window,
            own_address_type: 0,
            filter_policy: 0,
        };
        if init::use_ext_scan(&self.info, self.quirks()) {
            let op = Opcode::LE_SET_EXT_SCAN_PARAMS;
            self.run(hal, link, op, &p.to_ext_bytes()).await?;
        } else {
            let op = Opcode::LE_SET_SCAN_PARAM;
            self.run(hal, link, op, &p.to_bytes()).await?;
        }
        self.le_scan_enable(hal, link, true).await?;
        self.le_scan = true;
        Ok(())
    }

    /// `hci_le_set_scan_enable_sync`. A controller that has seen an
    /// extended command refuses the legacy ones until it is reset.
    async fn le_scan_enable<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        on: bool,
    ) -> Result<()>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        let e = LeScanEnable {
            enable: u8::from(on),
            filter_dup: u8::from(on),
        };
        if init::use_ext_scan(&self.info, self.quirks()) {
            let op = Opcode::LE_SET_EXT_SCAN_ENABLE;
            self.run(hal, link, op, &e.to_ext_bytes()).await?;
        } else {
            let op = Opcode::LE_SET_SCAN_ENABLE;
            self.run(hal, link, op, &e.to_bytes()).await?;
        }
        Ok(())
    }

    /// LE Set (Extended) Scan Enable (off).
    pub async fn le_scan_stop<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
    ) -> Result<()>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        self.require_up()?;
        self.le_scan_enable(hal, link, false).await?;
        self.le_scan = false;
        Ok(())
    }

    /// Scan for `duration`: start, collect advertising reports into `out`
    /// (one entry per address and type, the latest report wins), stop.
    /// Returns how many were stored. The window's end is reported as the
    /// [`Wait::ScanWindow`] wait timing out, which is how a scan ends.
    pub async fn le_scan<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        active: bool,
        duration: Duration,
        out: &mut [AdvSummary],
    ) -> Result<usize>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        self.le_scan_start(hal, link, active).await?;
        let mut n = 0usize;
        let window = self.cfg.timeouts.cmd.with_limit(duration);
        let r = self
            .pump(hal, link, Wait::ScanWindow, window, |_, inb| match inb {
                Inbound::Event(Event::Le(LeEvent::AdvertisingReport(r))) => {
                    for rep in r.iter() {
                        store(out, &mut n, AdvSummary::from_report(&rep), |a, b| {
                            a.addr == b.addr && a.addr_type == b.addr_type
                        });
                    }
                    Seen::<()>::Took
                }
                _ => Seen::Pass,
            })
            .await;
        match r {
            Err(Error::Timeout { .. }) | Ok(()) => {}
            Err(e) => return Err(e),
        }
        self.le_scan_stop(hal, link).await?;
        Ok(n)
    }

    /// The command half of `hci_acl_create_conn_sync`: cancel a running
    /// inquiry, send Create Connection (packet types from the features,
    /// page scan repetition mode R2, role switch allowed when supported)
    /// and require a successful Command Status. Connection Complete then
    /// arrives through [`Demux::push`], which adds the connection to the
    /// data path's table.
    pub async fn create_connection_start<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        bdaddr: BdAddr,
    ) -> Result<Connecting>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        self.require_up()?;
        if !self.bredr_enabled {
            return Err(Unsupported::Bredr.into());
        }
        if self.inquiry {
            if let Err(e) = self.run(hal, link, Opcode::INQUIRY_CANCEL, &[]).await {
                log!(hal, Warn, "Failed to cancel inquiry {e}");
            }
            self.inquiry = false;
        }
        let i = &self.info;
        let cp = CreateConn {
            bdaddr,
            pkt_type: i.pkt_type & !crate::info::pkt::SCO_MASK,
            pscan_rep_mode: 0x02,
            pscan_mode: 0,
            clock_offset: 0,
            role_switch: u8::from(i.features.has(crate::wire::features::lmp::RSWITCH)),
        };
        self.run(hal, link, Opcode::CREATE_CONN, &cp.to_bytes())
            .await?;
        Ok(Connecting {
            target: Target::Acl(bdaddr),
            deadline: hal.now().saturating_add(self.cfg.timeouts.acl_conn.limit),
        })
    }

    /// `hci_acl_create_conn_sync`: [`create_connection_start`](Self::create_connection_start),
    /// then wait for Connection Complete for `bdaddr`
    /// (`HCI_ACL_CONN_TIMEOUT`); on a timeout send Create Connection
    /// Cancel. A failed connection is [`Fault::Status`] with the event's
    /// status.
    pub async fn create_connection<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        bdaddr: BdAddr,
    ) -> Result<ConnComplete>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        let pending = self.create_connection_start(hal, link, bdaddr).await?;
        let t = self.cfg.timeouts.acl_conn;
        let r = self
            .await_event(hal, link, pending.opcode(), pending.event(), t, |e| {
                pending.on_event(e)
            })
            .await;
        match r {
            Ok(Ok(Connected::Acl(c))) => Ok(c),
            Ok(Ok(Connected::Le(_))) => unreachable!("an ACL wait matches ACL events"),
            Err(e @ Error::Timeout { .. }) => {
                let c = self
                    .run(hal, link, pending.cancel_opcode(), &bdaddr.0)
                    .await;
                hw::ignore(hal, Step::CreateConnCancel, c);
                Err(e)
            }
            Ok(Err(e)) | Err(e) => Err(e),
        }
    }

    /// The command half of `hci_le_create_conn_sync` with the legacy LE
    /// Create Connection command: stop scanning if it runs, connect to
    /// `peer` with the configured parameters and own public address, and
    /// require a successful Command Status. LE (Enhanced) Connection
    /// Complete then arrives through [`Demux::push`].
    pub async fn le_create_connection_start<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        peer_addr_type: u8,
        peer: BdAddr,
    ) -> Result<Connecting>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        self.require_up()?;
        if !self.le_enabled {
            return Err(Unsupported::Le.into());
        }
        if self.le_scan {
            self.le_scan_stop(hal, link).await?;
        }
        let le = self.cfg.le;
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
        self.run(hal, link, Opcode::LE_CREATE_CONN, &cp.to_bytes())
            .await?;
        let sub = if init::use_enhanced_conn_complete(&self.info, self.quirks()) {
            event::LE_EV_ENHANCED_CONN_COMPLETE
        } else {
            event::LE_EV_CONN_COMPLETE
        };
        Ok(Connecting {
            target: Target::Le { peer, sub },
            deadline: hal.now().saturating_add(self.cfg.timeouts.le_conn.limit),
        })
    }

    /// `hci_le_create_conn_sync`: [`le_create_connection_start`](Self::le_create_connection_start),
    /// then wait for LE (Enhanced) Connection Complete
    /// (`HCI_LE_CONN_TIMEOUT`); on a timeout send LE Create Connection
    /// Cancel.
    pub async fn le_create_connection<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        peer_addr_type: u8,
        peer: BdAddr,
    ) -> Result<LeConnComplete>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        let pending = self
            .le_create_connection_start(hal, link, peer_addr_type, peer)
            .await?;
        let t = self.cfg.timeouts.le_conn;
        let r = self
            .await_event(hal, link, pending.opcode(), pending.event(), t, |e| {
                pending.on_event(e)
            })
            .await;
        match r {
            Ok(Ok(Connected::Le(c))) => Ok(c),
            Ok(Ok(Connected::Acl(_))) => unreachable!("an LE wait matches LE events"),
            Err(e @ Error::Timeout { .. }) => {
                let c = self.run(hal, link, pending.cancel_opcode(), &[]).await;
                hw::ignore(hal, Step::LeCreateConnCancel, c);
                Err(e)
            }
            Ok(Err(e)) | Err(e) => Err(e),
        }
    }

    /// `hci_disconnect_sync`: Disconnect with `reason`
    /// (`HCI_ERROR_REMOTE_USER_TERM` normally) and wait for Disconnection
    /// Complete (`HCI_DISCONN_TIMEOUT`). Returns the reason the event
    /// reports. The connection's in-flight packets return to the pool.
    pub async fn disconnect<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        handle: u16,
        reason: u8,
    ) -> Result<u8>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        self.require_up()?;
        if link.data.flow().conn(handle).is_none() {
            return Err(Invalid::Handle(handle).into());
        }
        let cp = Disconnect { handle, reason };
        let t = self.cfg.timeouts.disconn;
        let (st, reason) = self
            .command_event(
                hal,
                link,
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
        if st != 0 {
            return Err(status(Opcode::DISCONNECT, st));
        }
        Ok(reason)
    }

    /// [`disconnect`](Self::disconnect) with `HCI_ERROR_REMOTE_USER_TERM`.
    pub async fn disconnect_user<H, X, F, const N: usize>(
        &mut self,
        hal: &H,
        link: &mut Link<'_, X, F, N>,
        handle: u16,
    ) -> Result<u8>
    where
        H: Hal,
        X: Transport,
        F: FnMut(Packet<'_>, Inbound<'_>),
    {
        self.disconnect(hal, link, handle, ERR_REMOTE_USER_TERM)
            .await
    }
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
        let b = Timeouts::LINUX.inquiry(8);
        assert_eq!(b.limit, ms(8 * 1280 + 2000));
        assert_eq!(b.poll, Timeouts::LINUX.inquiry_slack.poll);
    }

    #[test]
    fn detected_applies_over_configured() {
        let d = Detected {
            set: Quirks::BROKEN_STORED_LINK_KEY,
            clear: Quirks::RESET_ON_CLOSE,
        };
        let q = d.apply(Quirks::RESET_ON_CLOSE | Quirks::RAW_DEVICE);
        assert_eq!(q, Quirks::BROKEN_STORED_LINK_KEY | Quirks::RAW_DEVICE);
        let mut c = Control::new(Config::with_quirks(Quirks::RESET_ON_CLOSE));
        // Only while open, before init.
        assert_eq!(c.set_detected(d), Err(Invalid::State.into()));
        c.state = State::Open;
        c.set_detected(d).unwrap();
        assert_eq!(c.config().quirks, Quirks::RESET_ON_CLOSE);
        assert!(!c.quirks().contains(Quirks::RESET_ON_CLOSE));
    }

    #[test]
    fn submit_takes_the_credit_and_unsubmit_returns_it() {
        let mut c = Control::new(Config::LINUX);
        assert_eq!(
            c.submit(Opcode::RESET, &[]),
            Err(Invalid::State.into()),
            "closed"
        );
        c.state = State::Open;
        let cmd = c.submit(Opcode::READ_BD_ADDR, &[]).unwrap().unwrap();
        assert_eq!(cmd.bytes(), &[0x09, 0x10, 0x00]);
        assert_eq!(c.submit(Opcode::READ_BD_ADDR, &[]), Ok(None));
        c.unsubmit();
        assert!(c.cmd_flow().can_send());
        assert!(c.take_reply().is_none());
    }
}

/// A connection being set up, as a value: what
/// [`create_connection_start`](Control::create_connection_start) and
/// [`le_create_connection_start`](Control::le_create_connection_start)
/// return once the controller accepted the command. The caller keeps
/// running the data path (its own [`Demux::poll`], `Data::send` on other
/// connections) and hands each event to [`on_event`](Self::on_event)
/// until the connection completes, or [`expired`](Self::expired) says
/// the bound (`HCI_ACL_CONN_TIMEOUT` / `HCI_LE_CONN_TIMEOUT`) passed, when
/// it sends [`cancel_opcode`](Self::cancel_opcode) through
/// [`Control::run`]. The async [`create_connection`](Control::create_connection)
/// and [`le_create_connection`](Control::le_create_connection) are this
/// loop over a borrowed [`Link`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Connecting {
    target: Target,
    deadline: Instant,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Target {
    Acl(BdAddr),
    Le { peer: BdAddr, sub: u8 },
}

/// A completed connection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Connected {
    /// BR/EDR: the Connection Complete event.
    Acl(ConnComplete),
    /// LE: the LE (Enhanced) Connection Complete event.
    Le(LeConnComplete),
}

impl Connecting {
    /// The command that started it (what an error names).
    #[must_use]
    pub const fn opcode(&self) -> Opcode {
        match self.target {
            Target::Acl(_) => Opcode::CREATE_CONN,
            Target::Le { .. } => Opcode::LE_CREATE_CONN,
        }
    }
    /// The command that abandons it (`hci_acl_create_conn_sync` /
    /// `hci_le_create_conn_sync` on a timeout).
    #[must_use]
    pub const fn cancel_opcode(&self) -> Opcode {
        match self.target {
            Target::Acl(_) => Opcode::CREATE_CONN_CANCEL,
            Target::Le { .. } => Opcode::LE_CREATE_CONN_CANCEL,
        }
    }
    /// The event (or LE subevent) it waits for.
    #[must_use]
    pub const fn event(&self) -> u8 {
        match self.target {
            Target::Acl(_) => event::EV_CONN_COMPLETE,
            Target::Le { sub, .. } => sub,
        }
    }
    /// When the bound runs out.
    #[must_use]
    pub const fn deadline(&self) -> Instant {
        self.deadline
    }
    /// Has the bound run out at `now`?
    #[must_use]
    pub fn expired(&self, now: Instant) -> bool {
        now >= self.deadline
    }
    /// Is `e` this connection's completion? `Some(Ok(..))` when it
    /// succeeded, `Some(Err(Fault::Status))` with the event's status when
    /// it failed, `None` for any other event. Pure: the connection table
    /// is [`Data`](crate::Data)'s, which sees the same event through
    /// [`Demux`].
    #[must_use]
    pub fn on_event(&self, e: &Event<'_>) -> Option<Result<Connected>> {
        let (status, c) = match (self.target, e) {
            (Target::Acl(a), Event::ConnComplete(c)) if c.bdaddr == a => {
                (c.status, Connected::Acl(*c))
            }
            (Target::Le { peer, .. }, Event::Le(LeEvent::ConnComplete(c)))
                if c.peer_addr == peer || c.status != 0 =>
            {
                (c.status, Connected::Le(*c))
            }
            _ => return None,
        };
        Some(if status == 0 {
            Ok(c)
        } else {
            Err(crate::error::status(self.opcode(), status))
        })
    }
}
