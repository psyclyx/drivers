//! The control path: connecting queues, bringing the controller up over
//! properties, identification, keep-alive, shutdown and the reconnect
//! decision.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::connect`] | `nvme_tcp_alloc_admin_queue()` + `nvme_tcp_start_queue(0)`: `nvme_tcp_init_connection()`, `nvmf_connect_admin_queue()` |
//! | [`Controller::enable`] | `nvme_enable_ctrl()` over `nvmf_reg_read64()`/`nvmf_reg_write32()` |
//! | [`Controller::identify_controller`] | `nvme_init_identify()` + `nvme_check_ctrl_fabric_info()` + the checks of `nvme_tcp_setup_ctrl()` |
//! | [`Controller::set_io_queue_count`] | `nvme_set_queue_count()` |
//! | [`Controller::connect_io_queue`] | `nvme_tcp_alloc_queue()` + `nvme_tcp_start_queue()`: `nvmf_connect_io_queue()` |
//! | [`Controller::keep_alive`] | `nvme_keep_alive_work()`, `nvme_keep_alive_end_io()` |
//! | [`Controller::shutdown`] | `nvme_disable_ctrl(ctrl, true)` |
//! | [`escalation`] | `nvme_tcp_error_recovery()` → `nvme_tcp_reconnect_or_remove()` → `nvmf_should_reconnect()` |
//!
//! ## The admin command channel
//!
//! [`submit_admin`](Controller::submit_admin) and
//! [`poll_admin`](Controller::poll_admin) never wait. `poll_admin` keeps
//! the Keep Alive and Asynchronous Event Request completions for itself
//! (an event becomes [`take_event`](Controller::take_event)) and returns
//! every other completion. [`admin_command`](Controller::admin_command) is
//! the `async` wrapper: submit, poll under [`Timeouts::admin`], match the
//! command id. Property Get/Set, Connect and Identify are built on it.

use core::time::Duration;

use hw::time::{ms, s, us};
use hw::{Bound, Diag, Instant, Sleep, lifecycle, log, wait};
use nvme_spec::admin::{AsyncEvent, Features, Identify, async_event_request, opcode as admin_op};
use nvme_spec::fabrics::{
    CNTLID_DYNAMIC, Connect, ConnectData, ConnectResult, Nqn, PropertyGet, PropertySet,
};
use nvme_spec::features::{AsyncEventConfig, NumberOfQueues, fid};
use nvme_spec::identify::{IDENTIFY_SIZE, ctratt};
use nvme_spec::property::{
    self, CAP_CSS_CSI, CC_AMS_RR, CC_CSS_CSI, CC_CSS_NVM, CC_SHN_NONE, CC_SHN_NORMAL,
    CSTS_SHST_COMPLETE, Cap, Cc, Crto, Csts, NVM_IOCQES, NVM_IOSQES, Vs,
};
use nvme_spec::{ControllerIdentity, IdCtrl, IdNs, NamespaceIdentity, Sqe};

use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::queue::{Completion, Data, NoData, Payload, Queue, QueueParams, ReadInto, WriteFrom};
use crate::stream::Stream;
use crate::wire::Digests;

/// The admin queue's depth and so its Connect `SQSIZE + 1`
/// (`NVME_AQ_DEPTH`).
pub const ADMIN_QUEUE_DEPTH: usize = 32;

/// Every bounded wait and fixed delay of the control path, with Linux's
/// values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// ICResp after ICReq (Linux: the socket's `sk_rcvtimeo = 10 * HZ` in
    /// `nvme_tcp_alloc_queue()`), looked for every 100 µs.
    pub icresp: Bound,
    /// An admin or fabrics command to complete, Connect and Property
    /// Get/Set included (Linux `admin_timeout`, 60 s). The poll interval
    /// only bounds the latency of a pure poll: a caller whose stream
    /// signals readability wakes the sleeping future early.
    pub admin: Bound,
    /// The I/O command deadline the caller should apply (Linux
    /// `nvme_io_timeout`, 30 s): past it, Linux starts error recovery
    /// (`nvme_tcp_timeout()` on a live controller).
    pub io: Duration,
    /// Interval between `CSTS` Property Gets while waiting for a ready or
    /// shutdown transition (`nvme_wait_ready()`: `usleep_range(1000, 2000)`).
    pub ready_poll: Duration,
    /// Shutdown when Identify `RTD3E` is zero (`shutdown_timeout`, 5 s).
    pub shutdown_default: Duration,
    /// Upper bound on the shutdown timeout from `RTD3E` (60 s).
    pub shutdown_max: Duration,
    /// How long to wait before reconnecting after an error
    /// (`NVMF_DEF_RECONNECT_DELAY`, 10 s).
    pub reconnect_delay: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        icresp: Bound::new(s(10), us(100)),
        admin: Bound::new(s(60), us(100)),
        io: s(30),
        ready_poll: ms(1),
        shutdown_default: s(5),
        shutdown_max: s(60),
        reconnect_delay: s(10),
    };

    /// Shutdown timeout from Identify `RTD3E` (microseconds), clamped to
    /// `shutdown_default..=shutdown_max` (`nvme_init_identify()`).
    #[must_use]
    pub const fn shutdown(&self, rtd3e: u32) -> Duration {
        if rtd3e == 0 {
            return self.shutdown_default;
        }
        let secs = (rtd3e / 1_000_000) as u64;
        let lo = self.shutdown_default.as_secs();
        let hi = self.shutdown_max.as_secs();
        Duration::from_secs(if secs < lo {
            lo
        } else if secs > hi {
            hi
        } else {
            secs
        })
    }
}

/// How long to wait for `CSTS.RDY` after `CC.EN`: `CAP.TO` (or a larger
/// `CRTO.CRWMT`) is in 500 ms units, rounded up to seconds
/// (`nvme_enable_ctrl()`: `(timeout + 1) / 2`).
#[must_use]
pub const fn ready_timeout(to: u32) -> Duration {
    Duration::from_secs((to as u64).div_ceil(2))
}

/// The Keep Alive schedule (`nvme_keep_alive_work_period()`): half the
/// Keep Alive Timeout, a quarter with Traffic Based Keep Alive ("one
/// command completion can postpone sending a keep alive command by up to
/// twice the delay between runs").
#[must_use]
pub fn keep_alive_period(kato: Duration, tbkas: bool) -> Duration {
    let half = kato / 2;
    if tbkas { half / 2 } else { half }
}

/// The I/O queue size to ask for, 0's based (`nvme_tcp_setup_ctrl()`):
/// the configured size clamped to `MAXCMD` ("sqsize %u > ctrl maxcmd %u,
/// clamping down") and `CAP.MQES + 1`, at least 1 entry.
#[must_use]
pub const fn io_sqsize(queue_size: u16, maxcmd: u16, mqes: u16) -> u16 {
    let mut n = queue_size as u32;
    if maxcmd != 0 && n > maxcmd as u32 {
        n = maxcmd as u32;
    }
    if n > mqes as u32 + 1 {
        n = mqes as u32 + 1;
    }
    if n < 1 {
        n = 1;
    }
    (n - 1) as u16
}

/// Retry counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Reconnect attempts before the controller is removed: `None` retries
    /// forever (Linux `ctrl_loss_tmo = -1`). Linux:
    /// `DIV_ROUND_UP(ctrl_loss_tmo, reconnect_delay)` = 600 s / 10 s = 60.
    pub max_reconnects: Option<u32>,
}

impl Retries {
    /// The Linux values (`NVMF_DEF_CTRL_LOSS_TMO`, `NVMF_DEF_RECONNECT_DELAY`).
    pub const LINUX: Self = Self {
        max_reconnects: Some(60),
    };
}

/// What to do after an error (Linux's error recovery as a value).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing: the error concerns the call alone (a bad argument, a
    /// command that failed with a status). The connection is fine.
    None,
    /// Tear every queue down, wait `after`, open new connections and
    /// [`reconnect`](Controller::reconnect): `nvme_tcp_error_recovery_work()`
    /// then `nvme_tcp_reconnect_ctrl_work()`.
    Reconnect {
        /// The delay before the attempt (`reconnect_delay`).
        after: Duration,
    },
    /// Give up and remove the controller (`nvme_delete_ctrl()`): the
    /// controller said not to retry (DNR), or the attempts ran out.
    Remove,
}

/// Linux `nvme_tcp_reconnect_or_remove()` + `nvmf_should_reconnect()`:
/// what to do after `e`, having made `attempts` reconnects since the last
/// success.
#[must_use]
pub fn escalation(e: &Error, attempts: u32, cfg: &Config) -> Escalation {
    let reconnect = match cfg.retries.max_reconnects {
        Some(max) if attempts >= max => Escalation::Remove,
        _ => Escalation::Reconnect {
            after: cfg.timeouts.reconnect_delay,
        },
    };
    match e {
        Error::Invalid(_) | Error::Device(Fault::Command { .. }) => Escalation::None,
        // "the DNR bit is set and the specification states no further
        // connect attempts with the same set of parameters should be attempted"
        Error::Device(Fault::Connect { status, .. }) if status.dnr() => Escalation::Remove,
        _ => reconnect,
    }
}

/// Where the controller is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; nothing sent.
    New,
    /// The admin queue is connected: a fresh controller (`CC.EN` = 0)
    /// whose properties can be read and written.
    Connected,
    /// `CC.EN` = 1 and `CSTS.RDY` = 1: admin commands work (Linux `LIVE`).
    Live,
    /// A normal shutdown completed.
    ShutDown,
    /// The admin queue failed; reconnect (see [`escalation`]).
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Connected => Reset,
        Live => Running,
        ShutDown => Stopped,
        Failed => Failed,
    }
}

/// Caller-supplied configuration (Linux `struct nvmf_ctrl_options`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// This host's NQN (`hostnqn=`).
    pub host_nqn: Nqn,
    /// The subsystem to connect to (`nqn=`).
    pub subsys_nqn: Nqn,
    /// This host's identifier, a UUID (`hostid=`).
    pub host_id: [u8; 16],
    /// Header and data digests (`hdr_digest`, `data_digest`; off by default).
    pub digests: Digests,
    /// Keep Alive Timeout (`keep_alive_tmo=`, `NVME_DEFAULT_KATO` = 5 s;
    /// zero for a discovery controller, which has none).
    pub kato: Duration,
    /// I/O queue size wanted (`queue_size=`, `NVMF_DEF_QUEUE_SIZE` = 128).
    pub queue_size: u16,
    /// Host memory page shift for `CC.MPS` (`NVME_CTRL_PAGE_SHIFT`, 12).
    pub page_shift: u8,
    /// Disable SQ flow control (`disable_sqflow`).
    pub disable_sqflow: bool,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
    /// Reconnect attempts.
    pub retries: Retries,
}

impl Config {
    /// Linux's defaults (`nvmf_parse_options()`) for connecting `host_nqn`
    /// (with identifier `host_id`) to `subsys_nqn`. A connection to the
    /// discovery subsystem gets no Keep Alive Timeout.
    #[must_use]
    pub fn linux(host_nqn: Nqn, subsys_nqn: Nqn, host_id: [u8; 16]) -> Self {
        let discovery = subsys_nqn.as_bytes() == Nqn::DISCOVERY.as_bytes();
        Self {
            host_nqn,
            subsys_nqn,
            host_id,
            digests: Digests::NONE,
            kato: if discovery { Duration::ZERO } else { s(5) },
            queue_size: 128,
            page_shift: 12,
            disable_sqflow: false,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }

    /// Is this a connection to the discovery subsystem?
    #[must_use]
    pub fn is_discovery(&self) -> bool {
        self.subsys_nqn.as_bytes() == Nqn::DISCOVERY.as_bytes()
    }

    fn connect_data(&self, cntlid: u16) -> ConnectData {
        ConnectData {
            hostid: self.host_id,
            cntlid,
            subsysnqn: self.subsys_nqn,
            hostnqn: self.host_nqn,
        }
    }
}

/// The Keep Alive state (Linux `ka_work`, `ka_last_check_time`,
/// `comp_seen`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct KeepAlive {
    period: Duration,
    tbkas: bool,
    next: Option<Instant>,
    outstanding: Option<(u16, Instant)>,
    comp_seen: bool,
    failed: bool,
}

/// What [`Controller::poll_admin`] keeps for itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Internal {
    ka: KeepAlive,
    aer: Option<u16>,
    event: Option<AsyncEvent>,
}

impl Internal {
    /// Nothing kept: an I/O queue has no Keep Alive or AER.
    const NONE: Self = Self {
        ka: KeepAlive {
            period: Duration::ZERO,
            tbkas: false,
            next: None,
            outstanding: None,
            comp_seen: false,
            failed: false,
        },
        aer: None,
        event: None,
    };

    /// A completion the controller keeps (Keep Alive, AER) is absorbed;
    /// anything else is the caller's.
    fn absorb(&mut self, c: Completion) -> Option<Completion> {
        self.ka.comp_seen = true;
        if self.ka.outstanding.is_some_and(|(cid, _)| cid == c.cid) {
            self.ka.outstanding = None;
            if !c.status.is_success() {
                // linux: nvme_keep_alive_end_io(): "failed ... error"; no
                // more keep alives, and the controller will time us out.
                self.ka.failed = true;
            }
            return None;
        }
        if self.aer == Some(c.cid) {
            self.aer = None;
            if c.status.is_success() {
                self.event = Some(AsyncEvent::from_result(c.result as u32));
            }
            return None;
        }
        Some(c)
    }
}

/// An NVMe/TCP controller: its admin queue (`N` command slots, Linux 32)
/// and everything learned over it. Generic over the admin connection's
/// [`Stream`]. See the [crate docs](crate) for ownership and concurrency.
pub struct Controller<S, const N: usize = ADMIN_QUEUE_DEPTH> {
    admin: Queue<S, N>,
    cfg: Config,
    state: State,
    cntlid: u16,
    cap: Cap,
    vs: Vs,
    cc: Cc,
    identity: Option<ControllerIdentity>,
    shutdown_timeout: Duration,
    internal: Internal,
}

impl<S: Stream, const N: usize> Controller<S, N> {
    /// A controller reached over `admin` (a connected stream). Sends
    /// nothing.
    #[must_use]
    pub fn new(admin: S, cfg: Config) -> Self {
        Self {
            admin: Queue::new(admin, QueueParams::admin(cfg.digests)),
            cfg,
            state: State::New,
            cntlid: 0,
            cap: Cap(0),
            vs: Vs(0),
            cc: Cc(0),
            identity: None,
            shutdown_timeout: cfg.timeouts.shutdown_default,
            internal: Internal::NONE,
        }
    }

    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The controller id the admin Connect returned.
    #[must_use]
    pub const fn cntlid(&self) -> u16 {
        self.cntlid
    }
    /// `CAP` as last read.
    #[must_use]
    pub const fn cap(&self) -> Cap {
        self.cap
    }
    /// `VS` as read by [`enable`](Self::enable).
    #[must_use]
    pub const fn vs(&self) -> Vs {
        self.vs
    }
    /// Identify Controller data, once identified.
    #[must_use]
    pub const fn identity(&self) -> Option<&ControllerIdentity> {
        self.identity.as_ref()
    }
    /// The admin queue (for its stream's readiness).
    pub const fn admin_queue(&self) -> &Queue<S, N> {
        &self.admin
    }

    /// What an I/O queue `qid` is created with: the configured digests and
    /// the in-capsule limit from Identify `IOCCSZ`.
    pub fn io_queue_params(&self, qid: u16) -> Result<QueueParams> {
        if qid == 0 {
            return Err(Invalid::QueueId(0).into());
        }
        let id = self.identity.ok_or(Invalid::NotIdentified)?;
        Ok(QueueParams {
            qid,
            digests: self.cfg.digests,
            inline_max: id.in_capsule_data_bytes(),
        })
    }

    /// The I/O queue `SQSIZE` (0's based) [`connect_io_queue`](Self::connect_io_queue)
    /// asks for.
    #[must_use]
    pub fn io_sqsize(&self) -> u16 {
        let maxcmd = self.identity.map_or(0, |id| id.maxcmd);
        io_sqsize(self.cfg.queue_size, maxcmd, self.cap.get(Cap::MQES) as u16)
    }

    fn require(&self, ok: bool) -> Result<()> {
        if ok {
            Ok(())
        } else {
            Err(Invalid::NotReady { state: self.state }.into())
        }
    }

    fn fail<H: Diag + ?Sized>(&mut self, hal: &H, e: Error) -> Error {
        // A failed command leaves the connection usable; anything else
        // (the queue's own failure, a timeout) does not.
        if !matches!(e, Error::Invalid(_) | Error::Device(Fault::Command { .. })) {
            lifecycle::enter(hal, &mut self.state, State::Failed);
        }
        e
    }

    /// Open a new admin connection after a failure: the old stream comes
    /// back, every admin command in flight is dropped, and the controller
    /// is [`State::New`] again. Then [`connect`](Self::connect) and
    /// [`enable`](Self::enable) as at first (Linux
    /// `nvme_tcp_reconnect_ctrl_work()` → `nvme_tcp_setup_ctrl(ctrl, false)`).
    pub fn reconnect<H: Diag + ?Sized>(&mut self, hal: &H, admin: S) -> S {
        let (old, _aborted) = self.admin.reconnect(admin);
        self.internal = Internal {
            ka: KeepAlive {
                next: None,
                outstanding: None,
                failed: false,
                comp_seen: false,
                ..self.internal.ka
            },
            aer: None,
            event: None,
        };
        self.cntlid = 0;
        self.identity = None;
        lifecycle::enter(hal, &mut self.state, State::New);
        old
    }

    /// Give the admin stream back.
    pub fn into_stream(self) -> S {
        self.admin.into_stream()
    }

    // ------------------------------------------------------------------
    // Connecting queues
    // ------------------------------------------------------------------

    /// ICReq/ICResp on the admin connection, then the admin queue's
    /// fabrics Connect (`SQSIZE = NVME_AQ_DEPTH - 1`, the Keep Alive
    /// Timeout, `CNTLID = 0xffff`). Records the controller id the target
    /// allocated. Linux `nvme_tcp_init_connection()` +
    /// `nvmf_connect_admin_queue()`.
    pub async fn connect<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.require(self.state == State::New)?;
        let kato_ms = self.cfg.kato.as_millis().min(u128::from(u32::MAX)) as u32;
        let sqsize = (N as u16).saturating_sub(1);
        let mut connect = Connect::admin(sqsize, kato_ms);
        if self.cfg.disable_sqflow {
            connect.cattr |= nvme_spec::fabrics::cattr::DISABLE_SQFLOW;
        }
        let data = self.cfg.connect_data(CNTLID_DYNAMIC);
        let r = connect_queue(
            hal,
            &mut self.admin,
            &self.cfg,
            connect,
            &data,
            &mut self.internal,
        )
        .await;
        match r {
            Ok(res) => {
                self.cntlid = res.cntlid;
                lifecycle::enter(hal, &mut self.state, State::Connected);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    /// ICReq/ICResp on `q`'s connection, then its fabrics Connect with
    /// this controller's id and [`io_sqsize`](Self::io_sqsize); limits the
    /// queue to that many slots. Linux `nvme_tcp_alloc_queue()` +
    /// `nvmf_connect_io_queue()`. Needs only `&self`: the admin queue is
    /// not used, so I/O queues can connect concurrently with admin work.
    pub async fn connect_io_queue<H, S2, const M: usize>(
        &self,
        hal: &H,
        q: &mut Queue<S2, M>,
    ) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        S2: Stream,
    {
        self.require(self.state == State::Live)?;
        if q.qid() == 0 {
            return Err(Invalid::QueueId(0).into());
        }
        let connect = Connect {
            cattr: if self.cfg.disable_sqflow {
                nvme_spec::fabrics::cattr::DISABLE_SQFLOW
            } else {
                0
            },
            ..Connect::io(q.qid(), self.io_sqsize())
        };
        let data = self.cfg.connect_data(self.cntlid);
        let mut none = Internal::NONE;
        connect_queue(hal, q, &self.cfg, connect, &data, &mut none).await?;
        Ok(())
    }

    // ------------------------------------------------------------------
    // Admin command channel
    // ------------------------------------------------------------------

    /// Put one admin command on the admin queue; returns its command id.
    /// Never waits; the completion comes back from
    /// [`poll_admin`](Self::poll_admin).
    pub fn submit_admin(&mut self, sqe: Sqe, data: Data) -> Result<u16> {
        self.require(matches!(self.state, State::Connected | State::Live))?;
        self.admin.submit(sqe, data)
    }

    /// Move the admin queue's bytes and return the next completion that is
    /// not a Keep Alive or AER (those it keeps). Never waits, never logs.
    pub fn poll_admin<P: Payload + ?Sized>(&mut self, p: &mut P) -> Result<Option<Completion>> {
        loop {
            match self.admin.poll(p)? {
                Some(c) => {
                    if let Some(c) = self.internal.absorb(c) {
                        return Ok(Some(c));
                    }
                }
                None => return Ok(None),
            }
        }
    }

    /// Issue one admin command and wait for its completion under
    /// [`Timeouts::admin`]: the [`submit_admin`](Self::submit_admin) +
    /// [`poll_admin`](Self::poll_admin) pair. Returns the completion
    /// whatever its status; a completion for another command the caller
    /// submitted is dropped (log line "invalid id"). On a timeout or a
    /// failed queue the controller is [`State::Failed`] (Linux: an admin
    /// timeout on a live controller starts error recovery).
    pub async fn admin_command<H, P>(
        &mut self,
        hal: &H,
        sqe: Sqe,
        data: Data,
        p: &mut P,
    ) -> Result<Completion>
    where
        H: Sleep + Diag + ?Sized,
        P: Payload + ?Sized,
    {
        let opcode = sqe.opcode();
        let cid = self.submit_admin(sqe, data)?;
        let r = run(
            hal,
            &mut self.admin,
            Wait::AdminCompletion { opcode },
            self.cfg.timeouts.admin,
            cid,
            p,
            &mut self.internal,
        )
        .await;
        r.map_err(|e| self.fail(hal, e))
    }

    /// Read a property (Linux `nvmf_reg_read32()`/`nvmf_reg_read64()`,
    /// 8 bytes for `CAP`).
    pub async fn property_get<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        offset: u32,
    ) -> Result<u64> {
        self.require(matches!(self.state, State::Connected | State::Live))?;
        let sqe = PropertyGet::of(offset).encode();
        let cid = self.admin.submit(sqe, Data::None)?;
        let r = run(
            hal,
            &mut self.admin,
            Wait::Property { offset },
            self.cfg.timeouts.admin,
            cid,
            &mut NoData,
            &mut self.internal,
        )
        .await
        .and_then(|c| checked(nvme_spec::fabrics::OPCODE, c));
        match r {
            Ok(c) => Ok(if property::is_64bit(offset) {
                c.result
            } else {
                c.result & 0xffff_ffff
            }),
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    /// Write a 4-byte property (Linux `nvmf_reg_write32()`).
    pub async fn property_set<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        offset: u32,
        value: u32,
    ) -> Result<()> {
        self.require(matches!(self.state, State::Connected | State::Live))?;
        let sqe = PropertySet::u32(offset, value).encode();
        let cid = self.admin.submit(sqe, Data::None)?;
        let r = run(
            hal,
            &mut self.admin,
            Wait::Property { offset },
            self.cfg.timeouts.admin,
            cid,
            &mut NoData,
            &mut self.internal,
        )
        .await
        .and_then(|c| checked(nvme_spec::fabrics::OPCODE, c));
        r.map(|_| ()).map_err(|e| self.fail(hal, e))
    }

    // ------------------------------------------------------------------
    // Enable / shutdown
    // ------------------------------------------------------------------

    /// Bring the freshly connected controller up (Linux `nvme_enable_ctrl()`
    /// over properties): read `CAP` and `VS`, check the page size, write
    /// `CC` (command set, page size, round robin, 64/16-byte entries,
    /// `CRIME` clear), read `CAP` again ("CAP value may change after
    /// initial CC write") and `CRTO` if `CAP.CRWMS`, set `CC.EN`, and wait
    /// for `CSTS.RDY`, one Property Get per [`Timeouts::ready_poll`].
    pub async fn enable<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.require(self.state == State::Connected)?;
        if !(12..=27).contains(&self.cfg.page_shift) {
            return Err(Invalid::PageShift(self.cfg.page_shift).into());
        }
        self.cap = Cap(self.property_get(hal, property::offset::CAP).await?);
        self.vs = Vs(self.property_get(hal, property::offset::VS).await? as u32);
        let (min, max) = (self.cap.mps_min_shift(), self.cap.mps_max_shift());
        if self.cfg.page_shift < min || self.cfg.page_shift > max {
            return Err(Unsupported::PageSize {
                host_shift: self.cfg.page_shift,
                min_shift: min,
                max_shift: max,
            }
            .into());
        }
        let css = if self.cap.get(Cap::CSS) & CAP_CSS_CSI != 0 {
            CC_CSS_CSI
        } else {
            CC_CSS_NVM
        };
        self.cc = Cc(0)
            .with(Cc::CSS, css)
            .with(Cc::MPS, u32::from(self.cfg.page_shift - 12))
            .with(Cc::AMS, CC_AMS_RR)
            .with(Cc::SHN, CC_SHN_NONE)
            .with(Cc::IOSQES, NVM_IOSQES)
            .with(Cc::IOCQES, NVM_IOCQES);
        self.property_set(hal, property::offset::CC, self.cc.raw())
            .await?;
        self.cap = Cap(self.property_get(hal, property::offset::CAP).await?);
        let mut timeout = self.cap.get(Cap::TO) as u32;
        if self.cap.is_set(Cap::CRWMS) {
            let crto = Crto(self.property_get(hal, property::offset::CRTO).await? as u32);
            let crwmt = crto.get(Crto::CRWMT);
            if crwmt < timeout {
                log!(
                    hal,
                    Warn,
                    "bad crto:{:#x} cap:{:#x}",
                    crto.raw(),
                    self.cap.raw()
                );
            } else {
                timeout = crwmt;
            }
        }
        self.cc = self.cc.with(Cc::EN, 1);
        self.property_set(hal, property::offset::CC, self.cc.raw())
            .await?;
        self.wait_csts(hal, Wait::Ready, Csts::RDY, 1, ready_timeout(timeout))
            .await?;
        lifecycle::enter(hal, &mut self.state, State::Live);
        log!(
            hal,
            Info,
            "controller {} live (VS {}.{}.{}, MQES {}, MAXH2CDATA {})",
            self.cntlid,
            self.vs.get(Vs::MJR),
            self.vs.get(Vs::MNR),
            self.vs.get(Vs::TER),
            self.cap.get(Cap::MQES),
            self.admin.maxh2cdata()
        );
        Ok(())
    }

    /// Normal shutdown: `CC.SHN = 01b`, wait for `CSTS.SHST = 10b`
    /// (Linux `nvme_disable_ctrl(ctrl, true)` from
    /// `nvme_tcp_teardown_ctrl(ctrl, true)`). The I/O queues should be
    /// idle; afterwards the caller closes every connection.
    pub async fn shutdown<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.require(self.state == State::Live)?;
        self.internal.ka.next = None;
        self.cc = self.cc.with(Cc::SHN, CC_SHN_NORMAL);
        self.property_set(hal, property::offset::CC, self.cc.raw())
            .await?;
        let limit = self.shutdown_timeout;
        self.wait_csts(
            hal,
            Wait::ShutdownComplete,
            Csts::SHST,
            CSTS_SHST_COMPLETE,
            limit,
        )
        .await?;
        lifecycle::enter(hal, &mut self.state, State::ShutDown);
        Ok(())
    }

    /// Linux `nvme_wait_ready()` over Property Get: `CSTS` until `field`
    /// reads `want` (all ones is a vanished controller, `Gone`), within
    /// `limit`. A timeout with `CSTS.CFS` set is [`Fault::Fatal`].
    async fn wait_csts<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        what: Wait,
        field: hw::Field<u32>,
        want: u32,
        limit: Duration,
    ) -> Result<()> {
        let mut w = wait::Paced::start(hal, what, Bound::new(limit, self.cfg.timeouts.ready_poll));
        loop {
            let csts = Csts(self.property_get(hal, property::offset::CSTS).await? as u32);
            if csts.is_gone() {
                return Err(self.fail(hal, Error::Gone));
            }
            if csts.get(field) == want {
                w.ready(());
                return Ok(());
            }
            if let Err(t) = w.not_yet(csts.raw()).await {
                let e = if csts.is_set(Csts::CFS) {
                    Fault::Fatal { csts: csts.raw() }.into()
                } else {
                    t.into()
                };
                return Err(self.fail(hal, e));
            }
        }
    }

    // ------------------------------------------------------------------
    // Identify and configuration
    // ------------------------------------------------------------------

    /// Identify Controller into `buf` (at least 4 KiB) and apply the
    /// fabrics checks: `CNTLID` must match the Connect's, `KAS` must be set
    /// (except for discovery), `IOCCSZ` ≥ 4 and `IORCSZ` ≥ 1 on an I/O
    /// controller (`nvme_check_ctrl_fabric_info()`), `ICDOFF` = 0 and SGLs
    /// supported (`nvme_tcp_setup_ctrl()`). Starts Keep Alive at
    /// `KATO / 2` (`/ 4` with `CTRATT.TBKAS`).
    pub async fn identify_controller<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
    ) -> Result<ControllerIdentity> {
        self.require(self.state == State::Live)?;
        if buf.len() < IDENTIFY_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: IDENTIFY_SIZE,
                have: buf.len(),
            }
            .into());
        }
        let sqe = Identify::controller().encode();
        let cid = self.submit_admin(sqe, Data::FromController(IDENTIFY_SIZE as u32))?;
        let mut p = ReadInto {
            cid,
            bytes: &mut buf[..IDENTIFY_SIZE],
        };
        let r = run(
            hal,
            &mut self.admin,
            Wait::AdminCompletion {
                opcode: admin_op::IDENTIFY,
            },
            self.cfg.timeouts.admin,
            cid,
            &mut p,
            &mut self.internal,
        )
        .await
        .and_then(|c| checked(admin_op::IDENTIFY, c));
        if let Err(e) = r {
            return Err(self.fail(hal, e));
        }
        let id = IdCtrl::new(&buf[..IDENTIFY_SIZE])
            .map_err(Invalid::from)?
            .summarize();
        if id.cntlid != self.cntlid {
            return Err(Fault::Cntlid {
                connect: self.cntlid,
                identify: id.cntlid,
            }
            .into());
        }
        let discovery = self.cfg.is_discovery();
        if !discovery && id.kas == 0 {
            return Err(Unsupported::KeepAlive.into());
        }
        // nvme_is_io_ctrl(): neither discovery nor administrative (CNTRLTYPE 3).
        if !discovery && id.cntrltype != 3 {
            if id.ioccsz < 4 {
                return Err(Unsupported::Ioccsz(id.ioccsz).into());
            }
            if id.iorcsz < 1 {
                return Err(Unsupported::Iorcsz(id.iorcsz).into());
            }
        }
        if id.icdoff != 0 {
            return Err(Unsupported::Icdoff(id.icdoff).into());
        }
        if !id.sgl_supported() {
            return Err(Unsupported::Sgl.into());
        }
        if id.maxcmd == 0 {
            log!(hal, Warn, "firmware bug: maximum outstanding commands is 0");
        }
        self.shutdown_timeout = self.cfg.timeouts.shutdown(id.rtd3e);
        self.identity = Some(id);
        // linux: nvme_start_keep_alive() from nvme_start_ctrl()
        if !self.cfg.kato.is_zero() {
            let tbkas = id.ctratt & ctratt::TBKAS != 0;
            self.internal.ka.tbkas = tbkas;
            self.internal.ka.period = keep_alive_period(self.cfg.kato, tbkas);
            self.internal.ka.next = Some(hal.now() + self.internal.ka.period);
        }
        Ok(id)
    }

    /// Identify Namespace `nsid` into `buf` (at least 4 KiB) and summarise
    /// it (Linux `nvme_identify_ns()`).
    pub async fn identify_namespace<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        nsid: u32,
        buf: &mut [u8],
    ) -> Result<NamespaceIdentity> {
        self.require(self.state == State::Live)?;
        if buf.len() < IDENTIFY_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: IDENTIFY_SIZE,
                have: buf.len(),
            }
            .into());
        }
        let sqe = Identify::namespace(nsid).encode();
        let cid = self.submit_admin(sqe, Data::FromController(IDENTIFY_SIZE as u32))?;
        let mut p = ReadInto {
            cid,
            bytes: &mut buf[..IDENTIFY_SIZE],
        };
        let r = run(
            hal,
            &mut self.admin,
            Wait::AdminCompletion {
                opcode: admin_op::IDENTIFY,
            },
            self.cfg.timeouts.admin,
            cid,
            &mut p,
            &mut self.internal,
        )
        .await
        .and_then(|c| checked(admin_op::IDENTIFY, c));
        if let Err(e) = r {
            return Err(self.fail(hal, e));
        }
        Ok(IdNs::new(&buf[..IDENTIFY_SIZE])
            .map_err(Invalid::from)?
            .summarize())
    }

    /// Negotiate the number of I/O queues (Linux `nvme_set_queue_count()`
    /// from `nvme_tcp_set_io_queue_count()`); returns how many the
    /// controller granted, at most `wanted`. A status error yields `Ok(0)`
    /// ("Degraded controllers might return an error when setting the queue
    /// count").
    pub async fn set_io_queue_count<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        wanted: u16,
    ) -> Result<u16> {
        if wanted == 0 {
            return Ok(0);
        }
        let dword = NumberOfQueues::symmetric(wanted).to_dword();
        let c = self
            .admin_command(
                hal,
                Features::set(fid::NUM_QUEUES, dword),
                Data::None,
                &mut NoData,
            )
            .await?;
        if !c.status.is_success() {
            log!(hal, Error, "could not set queue count ({:?})", c.status);
            return Ok(0);
        }
        let granted = NumberOfQueues::from_dword(c.result as u32).usable_pairs();
        Ok(wanted.min(granted))
    }

    /// Enable the asynchronous events Linux enables (`nvme_enable_aen()`)
    /// and post the Asynchronous Event Request (`nvme_tcp_submit_async_event()`).
    /// A Set Features failure is logged, not fatal.
    pub async fn configure_async_events<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<AsyncEventConfig> {
        let id = self.identity.ok_or(Invalid::NotIdentified)?;
        let cfg = AsyncEventConfig::linux_default(id.oaes);
        if cfg.raw() != 0 {
            let c = self
                .admin_command(
                    hal,
                    Features::set(fid::ASYNC_EVENT, cfg.raw()),
                    Data::None,
                    &mut NoData,
                )
                .await?;
            if !c.status.is_success() {
                log!(
                    hal,
                    Warn,
                    "failed to configure AEN (cfg {:#x}): {:?}",
                    cfg.raw(),
                    c.status
                );
            }
        }
        self.submit_aer()?;
        Ok(cfg)
    }

    /// Post the Asynchronous Event Request if none is outstanding. Returns
    /// whether one was posted. After an event, Linux reposts unless
    /// [`AsyncEvent::should_resubmit`] says not to.
    pub fn submit_aer(&mut self) -> Result<bool> {
        self.require(self.state == State::Live)?;
        if self.internal.aer.is_some() {
            return Ok(false);
        }
        self.internal.aer = Some(self.admin.submit(async_event_request(), Data::None)?);
        Ok(true)
    }

    /// An Asynchronous Event that [`poll_admin`](Self::poll_admin) reaped.
    pub fn take_event(&mut self) -> Option<AsyncEvent> {
        self.internal.event.take()
    }

    // ------------------------------------------------------------------
    // Keep Alive
    // ------------------------------------------------------------------

    /// The Keep Alive timer, driven by the caller's clock (Linux
    /// `nvme_keep_alive_work()`): at `now`, send a Keep Alive if one is due
    /// (with Traffic Based Keep Alive, a completion since the last check
    /// postpones it), and return when to call again; `Ok(None)` with no
    /// Keep Alive Timeout. A Keep Alive unanswered for the whole timeout
    /// (Linux: its request times out) or answered with an error is
    /// [`Fault::KeepAlive`]: reconnect.
    ///
    /// The completion arrives through [`poll_admin`](Self::poll_admin),
    /// which the caller keeps calling (from its admin-stream readiness).
    pub fn keep_alive(&mut self, now: Instant) -> Result<Option<Instant>> {
        let ka = &mut self.internal.ka;
        if ka.failed {
            return Err(Fault::KeepAlive.into());
        }
        let Some(next) = ka.next else {
            return Ok(None);
        };
        if let Some((_, sent)) = ka.outstanding {
            let deadline = sent + self.cfg.kato;
            if now >= deadline {
                return Err(Fault::KeepAlive.into());
            }
            return Ok(Some(deadline));
        }
        if now < next {
            return Ok(Some(next));
        }
        let period = ka.period;
        if ka.tbkas && ka.comp_seen {
            // linux: "reschedule traffic based keep-alive timer"
            ka.comp_seen = false;
            ka.next = Some(now + period);
            return Ok(ka.next);
        }
        let cid = self
            .admin
            .submit(Sqe::new(admin_op::KEEP_ALIVE), Data::None)?;
        let ka = &mut self.internal.ka;
        ka.outstanding = Some((cid, now));
        ka.comp_seen = false;
        ka.next = Some(now + period);
        Ok(Some((now + period).min(now + self.cfg.kato)))
    }
}

/// A completion with an error status as [`Fault::Command`].
pub fn checked(opcode: u8, c: Completion) -> Result<Completion> {
    if c.status.is_success() {
        Ok(c)
    } else {
        Err(Fault::Command {
            opcode,
            status: c.status,
        }
        .into())
    }
}

/// Poll `q` until `cid` completes, under `bound`; completions the
/// controller keeps go to `internal`, others are dropped.
async fn run<H, S, P, const N: usize>(
    hal: &H,
    q: &mut Queue<S, N>,
    what: Wait,
    bound: Bound,
    cid: u16,
    p: &mut P,
    internal: &mut Internal,
) -> Result<Completion>
where
    H: Sleep + Diag + ?Sized,
    S: Stream,
    P: Payload + ?Sized,
{
    let r = wait::until(hal, what, bound, || {
        loop {
            match q.poll(p) {
                Ok(Some(c)) if c.cid == cid => return Some(Ok(c)),
                Ok(Some(c)) => {
                    if let Some(c) = internal.absorb(c) {
                        log!(
                            hal,
                            Warn,
                            "invalid id {:#x} completed on queue {}",
                            c.cid,
                            q.qid()
                        );
                    }
                }
                Ok(None) => return None,
                Err(e) => return Some(Err(e)),
            }
        }
    })
    .await;
    match r {
        Ok(r) => r,
        Err(w) => Err(w.into()),
    }
}

/// The ICReq/ICResp exchange and the fabrics Connect on `q`.
async fn connect_queue<H, S, const N: usize>(
    hal: &H,
    q: &mut Queue<S, N>,
    cfg: &Config,
    connect: Connect,
    data: &ConnectData,
    internal: &mut Internal,
) -> Result<ConnectResult>
where
    H: Sleep + Diag + ?Sized,
    S: Stream,
{
    let qid = q.qid();
    q.start()?;
    let r = wait::until(hal, Wait::IcResp { qid }, cfg.timeouts.icresp, || {
        match q.poll(&mut NoData) {
            Ok(_) if q.is_established() => Some(Ok(())),
            Ok(_) => None,
            Err(e) => Some(Err(e)),
        }
    })
    .await;
    match r {
        Ok(r) => r?,
        Err(w) => return Err(w.into()),
    }
    let bytes = data.to_bytes();
    let cid = q.submit(
        connect.encode(),
        Data::ToController(ConnectData::SIZE as u32),
    )?;
    let c = run(
        hal,
        q,
        Wait::Connect { qid },
        cfg.timeouts.admin,
        cid,
        &mut WriteFrom { cid, bytes: &bytes },
        internal,
    )
    .await?;
    if !c.status.is_success() {
        let status = c.status;
        log!(
            hal,
            Error,
            "queue {}: Connect failed: {}",
            qid,
            status.fabrics_name().unwrap_or(status.name())
        );
        return Err(Fault::Connect {
            qid,
            status,
            info: c.result as u32,
        }
        .into());
    }
    let res = ConnectResult::from_result(c.result as u32);
    if res.auth_required || res.secure_concat_required {
        return Err(Unsupported::Authentication { qid }.into());
    }
    q.limit_depth(u32::from(connect.sqsize) + 1);
    Ok(res)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timeouts_match_linux_arithmetic() {
        assert_eq!(ready_timeout(30), s(15));
        assert_eq!(ready_timeout(1), s(1));
        let t = Timeouts::LINUX;
        assert_eq!(t.shutdown(0), s(5));
        assert_eq!(t.shutdown(10_000_000), s(10));
        assert_eq!(t.shutdown(u32::MAX), s(60));
        assert_eq!(keep_alive_period(s(5), false), ms(2500));
        assert_eq!(keep_alive_period(s(5), true), ms(1250));
    }

    #[test]
    fn sqsize_clamps_like_linux() {
        assert_eq!(io_sqsize(128, 0, 1023), 127);
        assert_eq!(io_sqsize(128, 64, 1023), 63);
        assert_eq!(io_sqsize(128, 0, 15), 15);
        assert_eq!(io_sqsize(0, 0, 0), 0);
    }

    #[test]
    fn escalation_follows_nvmf_should_reconnect() {
        let host = Nqn::new(b"nqn.host").unwrap();
        let sub = Nqn::new(b"nqn.sub").unwrap();
        let cfg = Config::linux(host, sub, [0; 16]);
        let after = cfg.timeouts.reconnect_delay;
        assert_eq!(
            escalation(&Error::Gone, 0, &cfg),
            Escalation::Reconnect { after }
        );
        assert_eq!(escalation(&Error::Gone, 60, &cfg), Escalation::Remove);
        let dnr = Error::Device(Fault::Connect {
            qid: 0,
            status: nvme_spec::Status::CONNECT_INVALID_HOST.with_dnr(),
            info: 0,
        });
        assert_eq!(escalation(&dnr, 0, &cfg), Escalation::Remove);
        let cmd = Error::Device(Fault::Command {
            opcode: 6,
            status: nvme_spec::Status::INVALID_FIELD,
        });
        assert_eq!(escalation(&cmd, 0, &cfg), Escalation::None);
        let forever = Config {
            retries: Retries {
                max_reconnects: None,
            },
            ..cfg
        };
        assert_eq!(
            escalation(&Error::Gone, 1000, &forever),
            Escalation::Reconnect { after }
        );
        assert!(
            Config::linux(host, Nqn::new(Nqn::DISCOVERY.as_bytes()).unwrap(), [0; 16])
                .kato
                .is_zero()
        );
    }
}
