//! The control path: controller reset, initialisation, identification,
//! queue creation, shutdown and recovery.
//!
//! Every `async fn` here yields only through [`Sleep::sleep`] inside a
//! labelled [`hw::wait`]. The sequences and timeouts are Linux's:
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::enable`] | `nvme_pci_enable()` → `nvme_pci_configure_admin_queue()` → `nvme_enable_ctrl()` |
//! | [`Controller::disable`] | `nvme_disable_ctrl(ctrl, false)` |
//! | [`Controller::shutdown`] | `nvme_disable_ctrl(ctrl, true)` |
//! | [`Controller::identify_controller`] | `nvme_init_identify()` |
//! | [`Controller::set_io_queue_count`] | `nvme_set_queue_count()` |
//! | [`Controller::create_io_queue_pair`] | `nvme_create_queue()` (`adapter_alloc_cq`, `adapter_alloc_sq`) |
//! | [`Controller::delete_io_queue_pair`] | `nvme_delete_io_queues()` |
//! | [`Controller::configure_async_events`] | `nvme_enable_aen()` + `nvme_pci_submit_async_event()` |
//! | [`Controller::needs_reset`] | `nvme_should_reset()` |
//! | [`Controller::subsystem_reset`] | `nvme_pci_subsystem_reset()` |
//!
//! ## The admin command channel
//!
//! Two synchronous primitives that never wait:
//! [`submit_admin`](Controller::submit_admin) puts a command on the admin
//! SQ and rings its doorbell, returning the command id;
//! [`poll_admin`](Controller::poll_admin) reaps the admin CQ. The one
//! Asynchronous Event Request that stays outstanding has a reserved command
//! id (Linux `NVME_AQ_BLK_MQ_DEPTH`) and its completion is stashed as an
//! event ([`take_event`](Controller::take_event)) when either sees it.
//! [`admin_command`](Controller::admin_command) is the `async`
//! convenience over the two: submit, poll under [`Timeouts::admin`],
//! match the cid. An embedder that drives the controller from messages
//! (a driver process in a microkernel) uses the primitives and never holds
//! a future across messages.

use core::time::Duration;

use hw::time::{ms, s, us};
use hw::{Barrier, Bound, DmaBuffer, Fence, Field, Mmio, Sleep, lifecycle, log, wait};
use hw::{Diag, PciKey};

use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::io::{IoQueuePair, QueueGeometry};
use crate::prp::{PageSize, build_contiguous_prps, page_size_from_shift, prps_for_small_transfer};
use crate::queue::{ADMIN_QUEUE_DEPTH, CompletionQueue, SQE_SHIFT, SubmissionQueue};
use crate::quirks::{self, PciId, Quirks};
use crate::regs::{
    ACQ, AQA, ASQ, Aqa, CAP, CAP_CSS_CSI, CC, CC_AMS_RR, CC_CSS_CSI, CC_CSS_NVM, CC_SHN_NONE,
    CC_SHN_NORMAL, CRTO, CSTS, CSTS_SHST_COMPLETE, Cap, Cc, Crto, Csts, NSSR, NSSR_MAGIC,
    NVM_IOCQES, NVM_IOSQES, VS, Vs, cq_head_doorbell, sq_tail_doorbell, version,
};
use crate::wire::admin::{
    Abort, AsyncEvent, CreateCq, CreateSq, DeleteQueue, Features, GetLogPage, Identify,
    QueuePriority, async_event_request,
};
use crate::wire::features::{AsyncEventConfig, NumberOfQueues, fid};
use crate::wire::identify::{IDENTIFY_SIZE, IDENTIFY_SIZE as NS_LIST_SIZE};
use crate::wire::{ControllerIdentity, Cqe, DmaBytes, IdCtrl, IdNs, NamespaceIdentity, Sqe};

/// Every bounded wait and fixed delay of the control path that does not
/// come from a device register, with Linux's values. The two that do
/// (`CSTS.RDY` after `CC.EN`, from `CAP.TO`/`CRTO`; shutdown, from Identify
/// `RTD3E`) are computed by [`ready_timeout`] and [`Timeouts::shutdown`]
/// and polled every [`ready_poll`](Self::ready_poll).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// An admin command to complete (Linux `admin_timeout` module
    /// parameter, 60 s), polled every 100 µs. The poll is not Linux's
    /// (which is interrupt driven): a caller with interrupts wakes the
    /// sleeping future early, so it only bounds the latency of a pure poll.
    pub admin: Bound,
    /// The I/O command deadline the caller should apply (Linux
    /// `nvme_io_timeout`, 30 s). The data path never waits; this is how
    /// long to give a command before calling
    /// [`Controller::needs_reset`] and recovering.
    pub io: Duration,
    /// Shutdown when Identify `RTD3E` is zero (Linux `shutdown_timeout`
    /// module parameter, 5 s).
    pub shutdown_default: Duration,
    /// Upper bound on the shutdown timeout derived from `RTD3E`
    /// (`nvme_init_identify()`: `clamp_t(.., shutdown_timeout, 60)`).
    pub shutdown_max: Duration,
    /// Interval between `CSTS` reads while waiting for a ready or shutdown
    /// transition (Linux `nvme_wait_ready()`: `usleep_range(1000, 2000)`).
    pub ready_poll: Duration,
    /// How often, while waiting for an admin completion, `CSTS` is read to
    /// notice `CFS` or a vanished device before the full timeout. Not from
    /// Linux, which only reads `CSTS` when the request timer fires.
    pub fatal_check: Duration,
    /// The pause after clearing `CC.EN` on a controller with
    /// `DELAY_BEFORE_CHK_RDY` (`NVME_QUIRK_DELAY_AMOUNT`, 2300 ms); see
    /// [`Params::delay_before_chk_rdy`].
    pub quirk_delay: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        admin: Bound::new(s(60), us(100)),
        io: s(30),
        shutdown_default: s(5),
        shutdown_max: s(60),
        ready_poll: ms(1),
        fatal_check: ms(10),
        quirk_delay: quirks::DELAY_BEFORE_CHK_RDY,
    };

    /// Shutdown timeout from Identify `RTD3E` (microseconds):
    /// `clamp(rtd3e / 1_000_000, shutdown_default, shutdown_max)`, or the
    /// default when zero (`nvme_init_identify()`).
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

/// How long to wait for `CSTS.RDY` to follow `CC.EN`: `CAP.TO` is in
/// 500 ms units and Linux rounds up to whole seconds,
/// `(NVME_CAP_TIMEOUT(cap) + 1) / 2` (`nvme_enable_ctrl()`,
/// `nvme_disable_ctrl()`).
#[must_use]
pub const fn ready_timeout(cap_to: u32) -> Duration {
    Duration::from_secs((cap_to as u64).div_ceil(2))
}

/// Where the controller is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; the hardware has only been read.
    New,
    /// `CC.EN` is clear and `CSTS.RDY` was observed clear.
    Disabled,
    /// `CC.EN` is set, `CSTS.RDY` was observed set, the admin queue works.
    Ready,
    /// A normal shutdown completed (`CSTS.SHST` = complete). The controller
    /// must be reset before use.
    ShutDown,
    /// A wait timed out, the controller reported a fatal status, or it
    /// vanished. Linux would schedule `nvme_reset_work()`; the caller
    /// should call [`Controller::enable`] again (or give up).
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Disabled => Reset,
        Ready => Running,
        ShutDown => Stopped,
        Failed => Failed,
    }
}

/// What `CSTS` says about the controller right now.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Health {
    /// Nothing wrong.
    Ok,
    /// `CSTS.CFS`: fatal, reset required.
    Fatal,
    /// `CSTS.NSSRO`: an NVM subsystem reset happened under us; reset required.
    SubsystemResetOccurred,
    /// `CSTS` reads all ones: the device is gone.
    Gone,
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Host memory page shift to program into `CC.MPS` (12 for 4 KiB, the
    /// only value Linux uses: `NVME_CTRL_PAGE_SHIFT`). Must be within
    /// `CAP.MPSMIN..=CAP.MPSMAX`.
    pub page_shift: u8,
    /// The PCI identity, for id-keyed quirks and the PM1725 depth check.
    pub pci_id: PciId,
    /// Quirks to apply. [`Config::for_pci`] fills this from the Linux
    /// table; the caller adds platform quirks from
    /// [`quirks::vendor_combination_quirks`] if it has DMI strings.
    pub quirks: Quirks,
    /// Wanted I/O queue depth (Linux `io_queue_depth`, default 1024); the
    /// controller's `MQES` and quirks may lower it.
    pub io_queue_depth: u32,
    /// Admin queue depth; both admin buffers must hold this many entries.
    pub admin_queue_depth: u32,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults for a PCI function: its `nvme_id_table` row and
    /// [`Timeouts::LINUX`]. Always `Some`: Linux binds every function of
    /// class `PCI_CLASS_STORAGE_EXPRESS`, quirked or not; the `Option` is
    /// the shape every driver's `for_pci` shares. Read the key from
    /// configuration space with [`PciKey::read_from`].
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        Some(Self {
            page_shift: 12,
            pci_id: key.id,
            quirks: quirks::pci_quirks(key.id),
            io_queue_depth: quirks::DEFAULT_IO_QUEUE_DEPTH,
            admin_queue_depth: ADMIN_QUEUE_DEPTH,
            timeouts: Timeouts::LINUX,
        })
    }
}

/// What a quirk set means for one controller, resolved once (at attach,
/// and again when Identify adds `core_quirks`). The flags stay in
/// [`Quirks`] for display and cross-reference with Linux; the driver reads
/// these values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Params {
    /// `DELAY_BEFORE_CHK_RDY`: pause this long after clearing `CC.EN`
    /// before polling `CSTS.RDY` (Linux `nvme_disable_ctrl()`:
    /// `msleep(NVME_QUIRK_DELAY_AMOUNT)`).
    pub delay_before_chk_rdy: Option<Duration>,
    /// `log2` of the I/O SQE size: 7 with `128_BYTES_SQES` (`dev->io_sqes`).
    pub io_sqe_shift: u8,
    /// The priority I/O SQs are created with: `Medium` with
    /// `MEDIUM_PRIO_SQ` ("Some drives have a bug that auto-enables WRRU if
    /// MEDIUM isn't set"), else `Urgent` (zero), as `adapter_alloc_sq()`.
    pub sq_priority: QueuePriority,
    /// The most I/O queues to ask for: 1 with `SHARED_TAGS`
    /// (`nvme_max_io_queues()`).
    pub max_io_queues: u16,
    /// Whether Identify CNS 02h (active namespace list) may be issued:
    /// false with `IDENTIFY_CNS`.
    pub ns_list: bool,
    /// Whether Identify `SQES`/`CQES` must admit 64/16-byte entries: false
    /// with `128_BYTES_SQES` (Apple controllers report other sizes).
    pub check_entry_sizes: bool,
    /// The I/O queue depth (`nvme_pci_enable()`, [`quirks::io_queue_depth`]).
    pub io_queue_depth: u32,
}

impl Params {
    /// Resolve `quirks` for a controller with capabilities `cap` under `cfg`.
    #[must_use]
    pub fn resolve(quirks: Quirks, cap: Cap, cfg: &Config) -> Self {
        Self {
            delay_before_chk_rdy: quirks
                .contains(Quirks::DELAY_BEFORE_CHK_RDY)
                .then_some(cfg.timeouts.quirk_delay),
            io_sqe_shift: quirks::io_sqe_shift(quirks),
            sq_priority: if quirks.contains(Quirks::MEDIUM_PRIO_SQ) {
                QueuePriority::Medium
            } else {
                QueuePriority::Urgent
            },
            max_io_queues: quirks::max_io_queues(quirks, u16::MAX),
            ns_list: !quirks.contains(Quirks::IDENTIFY_CNS),
            check_entry_sizes: !quirks.contains(Quirks::SQES_128_BYTES),
            io_queue_depth: quirks::io_queue_depth(cap, cfg.pci_id, quirks, cfg.io_queue_depth),
        }
    }
}

/// The admin queue pair, owned by the controller.
struct AdminQueue<D> {
    sq: SubmissionQueue<D>,
    cq: CompletionQueue<D>,
    next_cid: u16,
    aer_outstanding: bool,
}

impl<D: DmaBuffer> AdminQueue<D> {
    /// Command id reserved for the Asynchronous Event Request (Linux
    /// `NVME_AQ_BLK_MQ_DEPTH = NVME_AQ_DEPTH - NVME_NR_AEN_COMMANDS`, i.e.
    /// the last tag).
    fn aer_cid(&self) -> u16 {
        aer_cid(self.sq.depth())
    }

    fn alloc_cid(&mut self) -> u16 {
        let cid = self.next_cid;
        self.next_cid = next_admin_cid(cid, self.sq.depth());
        cid
    }

    fn reset(&mut self) {
        self.sq.reset();
        self.cq.reset();
        self.next_cid = 0;
        self.aer_outstanding = false;
    }
}

/// The AER's command id in an admin queue of `depth` entries: the last.
#[inline]
pub(crate) const fn aer_cid(depth: u32) -> u16 {
    (depth - 1) as u16
}

/// The admin command id after `cid`: ids cycle through `0..depth - 1`,
/// never reaching [`aer_cid`].
#[inline]
pub(crate) const fn next_admin_cid(cid: u16, depth: u32) -> u16 {
    if cid as u32 + 2 >= depth { 0 } else { cid + 1 }
}

/// The NVMe controller: registers, admin queue, state.
///
/// Generic over the caller's register handle `M` (BAR0) and the memory of
/// the admin queue `D`. See the [crate docs](crate) for the ownership and
/// concurrency contract.
pub struct Controller<M, D> {
    regs: M,
    cfg: Config,
    quirks: Quirks,
    params: Params,
    cap: Cap,
    vs: Vs,
    page: PageSize,
    subsystem_reset_supported: bool,
    cc: Cc,
    state: State,
    admin: AdminQueue<D>,
    identity: Option<ControllerIdentity>,
    shutdown_timeout: Duration,
    pending_event: Option<AsyncEvent>,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach to a controller. Reads `CAP`, `VS` and `CSTS` and validates
    /// the caller's configuration against them; does not change anything.
    ///
    /// `admin_sq` and `admin_cq` must be page aligned and hold
    /// `cfg.admin_queue_depth` entries of 64 and 16 bytes.
    pub fn new(regs: M, admin_sq: D, admin_cq: D, cfg: Config) -> Result<Self> {
        let csts: Csts = regs.read(CSTS);
        if csts.is_gone() {
            return Err(Error::Gone);
        }
        let cap: Cap = regs.read(CAP);
        let vs: Vs = regs.read(VS);
        // A removal between the CSTS check and these reads.
        if cap.is_gone() || vs.is_gone() {
            return Err(Error::Gone);
        }
        let page = page_size_from_shift(cfg.page_shift)?;
        Self::check_page_size(cap, page)?;
        // AQA is 12 bits per queue, so the admin queue is at most 4096 deep
        // (and never more than MQES allows).
        let aq_max = cap.max_queue_entries().min(4096);
        if cfg.admin_queue_depth > aq_max {
            return Err(Unsupported::QueueDepth { max: aq_max }.into());
        }
        // §3.1.3.9/10: ASQ and ACQ are memory page aligned (CC.MPS), not just 4 KiB.
        Self::check_page_aligned(page, &admin_sq)?;
        Self::check_page_aligned(page, &admin_cq)?;
        let sq = SubmissionQueue::new(admin_sq, cfg.admin_queue_depth, SQE_SHIFT)?;
        let cq = CompletionQueue::new(admin_cq, cfg.admin_queue_depth)?;
        // linux: nvme_pci_configure_admin_queue(): dev->subsystem =
        // readl(VS) >= NVME_VS(1, 1, 0) ? NVME_CAP_NSSRC(cap) : 0
        let subsystem_reset_supported = vs.raw() >= version(1, 1, 0) && cap.is_set(Cap::NSSRS);
        Ok(Self {
            regs,
            cfg,
            quirks: cfg.quirks,
            params: Params::resolve(cfg.quirks, cap, &cfg),
            cap,
            vs,
            page,
            subsystem_reset_supported,
            cc: Cc(0),
            state: State::New,
            admin: AdminQueue {
                sq,
                cq,
                next_cid: 0,
                aer_outstanding: false,
            },
            identity: None,
            shutdown_timeout: cfg.timeouts.shutdown_default,
            pending_event: None,
        })
    }

    /// Give back the admin SQ and CQ memory (in that order). The controller
    /// should be disabled or shut down first: an enabled controller still
    /// owns them.
    pub fn into_buffers(self) -> (D, D) {
        (self.admin.sq.into_buffer(), self.admin.cq.into_buffer())
    }

    fn check_page_aligned<B: DmaBuffer>(page: PageSize, buf: &B) -> Result<()> {
        if buf.bus_addr().is_aligned(page.bytes()) {
            Ok(())
        } else {
            Err(Invalid::BufferMisaligned {
                align: page.bytes(),
            }
            .into())
        }
    }

    fn check_page_size(cap: Cap, page: PageSize) -> Result<()> {
        // linux: nvme_enable_ctrl(): "Minimum device page size %u too large for host"
        let (min, max) = (cap.mps_min_shift(), cap.mps_max_shift());
        if page.shift() < min || page.shift() > max {
            return Err(Unsupported::PageSize {
                host_shift: page.shift(),
                min_shift: min,
                max_shift: max,
            }
            .into());
        }
        Ok(())
    }

    /// Controller Capabilities as last read.
    #[must_use]
    pub const fn cap(&self) -> Cap {
        self.cap
    }
    /// Version register.
    #[must_use]
    pub const fn vs(&self) -> Vs {
        self.vs
    }
    /// Quirks in effect: the configured ones plus, once identified, the
    /// Identify-keyed ones (`core_quirks`).
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.quirks
    }
    /// What the quirks in effect resolve to.
    #[must_use]
    pub const fn params(&self) -> &Params {
        &self.params
    }
    /// The configuration, as given to [`new`](Self::new).
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The memory page size programmed into `CC.MPS`.
    #[must_use]
    pub const fn page_size(&self) -> PageSize {
        self.page
    }
    /// Identify Controller data, once [`identify_controller`](Self::identify_controller)
    /// has run.
    #[must_use]
    pub const fn identity(&self) -> Option<&ControllerIdentity> {
        self.identity.as_ref()
    }
    /// Is NVM Subsystem Reset available (`VS >= 1.1` and `CAP.NSSRS`)?
    #[must_use]
    pub const fn subsystem_reset_supported(&self) -> bool {
        self.subsystem_reset_supported
    }
    /// What I/O queue pairs must be built with.
    #[must_use]
    pub fn geometry(&self) -> QueueGeometry {
        QueueGeometry {
            dstrd: self.dstrd(),
            sqe_shift: self.params.io_sqe_shift,
            depth: self.params.io_queue_depth,
        }
    }
    /// The register region (BAR0).
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// The wait bounds in use.
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// A second handle to the register region for an [`IoQueuePair`], so a
    /// caller with one BAR mapping need not construct another. Register
    /// handles are pointers in practice (`Copy` in `hal-baremetal`, `Rc` in
    /// `sim`); the pair only touches its own two doorbells.
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }
    /// The shutdown timeout in effect (default until identified).
    #[must_use]
    pub const fn shutdown_timeout_value(&self) -> Duration {
        self.shutdown_timeout
    }
    /// Largest data transfer the controller accepts, from Identify `MDTS`,
    /// or `None` if unlimited or not yet identified.
    #[must_use]
    pub fn max_transfer_bytes(&self) -> Option<u64> {
        self.identity
            .as_ref()
            .and_then(|id| id.max_transfer_bytes(self.cap.mps_min_shift()))
    }

    fn dstrd(&self) -> u32 {
        self.cap.get(Cap::DSTRD) as u32
    }

    /// Read `CSTS`.
    #[must_use]
    pub fn csts(&self) -> Csts {
        self.regs.read(CSTS)
    }

    /// Classify `CSTS` (Linux `nvme_should_reset()`, `nvme_pci_ctrl_is_dead()`).
    #[must_use]
    pub fn health(&self) -> Health {
        let csts = self.csts();
        if csts.is_gone() {
            Health::Gone
        } else if csts.is_set(Csts::CFS) {
            Health::Fatal
        } else if self.subsystem_reset_supported && csts.is_set(Csts::NSSRO) {
            Health::SubsystemResetOccurred
        } else {
            Health::Ok
        }
    }

    /// Linux `nvme_should_reset()`: reset when the controller reports a
    /// fatal status or (if it supports NSSR) a subsystem reset occurred.
    /// Also true after a failure recorded in [`State::Failed`].
    #[must_use]
    pub fn needs_reset(&self) -> bool {
        self.state == State::Failed || !matches!(self.health(), Health::Ok)
    }

    /// Record a failure that needs a reset (Linux would schedule
    /// `nvme_reset_work()`), and pass the error on.
    fn fail<H: Diag + ?Sized>(&mut self, hal: &H, e: Error) -> Error {
        lifecycle::enter(hal, &mut self.state, State::Failed);
        e
    }

    /// Read `CAP`; all ones means the device left the bus (Failed, `Gone`).
    fn read_cap<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<Cap> {
        let cap: Cap = self.regs.read(CAP);
        if cap.is_gone() {
            return Err(self.fail(hal, Error::Gone));
        }
        Ok(cap)
    }

    /// A wait that failed on a controller reporting `CFS` failed because of
    /// the `CFS`; one reading all ones failed because the device is gone.
    fn fatal_or(&self, e: Error) -> Error {
        let csts = self.csts();
        if csts.is_gone() {
            Error::Gone
        } else if csts.is_set(Csts::CFS) {
            Fault::Fatal { csts: csts.raw() }.into()
        } else {
            e
        }
    }

    // ----------------------------------------------------------------------
    // Reset / enable / disable / shutdown
    // ----------------------------------------------------------------------

    /// Bring the controller from any state to [`State::Ready`] with the
    /// admin queue programmed. Safe to call on a controller that is already
    /// enabled: it is disabled first ("If the device has been passed off to
    /// us in an enabled state, just clear the enabled bit",
    /// `nvme_pci_configure_admin_queue()`).
    pub async fn enable<H: Sleep + Barrier + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        // linux: nvme_pci_enable(): if (readl(CSTS) == -1) -> -ENODEV
        let csts = self.csts();
        if csts.is_gone() {
            return Err(self.fail(hal, Error::Gone));
        }
        // The admin CQ zeroed by `new` or `disable` is device memory: order
        // it before the first register write, as Linux's writel() does.
        hal.fence(Fence::DmaWrite);
        self.cap = self.read_cap(hal)?;
        self.identity = None;
        self.pending_event = None;

        // linux: nvme_pci_configure_admin_queue(): clear a stale NSSRO
        if self.subsystem_reset_supported && csts.is_set(Csts::NSSRO) {
            self.regs.write(CSTS, Csts(0).with(Csts::NSSRO, 1));
        }

        self.disable_inner(hal).await?;
        self.program_admin_queue(hal);
        self.enable_inner(hal).await?;
        lifecycle::enter(hal, &mut self.state, State::Ready);
        log!(
            hal,
            Info,
            "enabled (VS {}.{}.{}, MQES {}, DSTRD {}, quirks {:?})",
            self.vs.get(Vs::MJR),
            self.vs.get(Vs::MNR),
            self.vs.get(Vs::TER),
            self.cap.get(Cap::MQES),
            self.cap.get(Cap::DSTRD),
            self.quirks
        );
        Ok(())
    }

    /// Linux `nvme_pci_configure_admin_queue()`: an empty admin queue
    /// (`nvme_init_queue()`'s memset of the CQ), published with a
    /// [`Fence::DmaWrite`], then `AQA`, `ASQ`, `ACQ`.
    fn program_admin_queue<B: Barrier + ?Sized>(&mut self, b: &B) {
        self.admin.reset();
        b.fence(Fence::DmaWrite);
        self.regs.write(AQA, Aqa::for_depth(self.admin.sq.depth()));
        self.regs.write(ASQ, self.admin.sq.bus_addr().0);
        self.regs.write(ACQ, self.admin.cq.bus_addr().0);
    }

    /// Linux `nvme_enable_ctrl()`.
    async fn enable_inner<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.cap = self.read_cap(hal)?;
        Self::check_page_size(self.cap, self.page)?;

        // CSS: use the CSI selector if the controller offers it, else NVM.
        let css = if self.cap.get(Cap::CSS) & CAP_CSS_CSI != 0 {
            CC_CSS_CSI
        } else {
            CC_CSS_NVM
        };
        // "Setting CRIME results in CSTS.RDY before the media is ready ...
        // disable CC.CRIME."
        self.cc = Cc(0)
            .with(Cc::CSS, css)
            .with(Cc::MPS, self.page.mps())
            .with(Cc::AMS, CC_AMS_RR)
            .with(Cc::SHN, CC_SHN_NONE)
            .with(Cc::IOSQES, NVM_IOSQES)
            .with(Cc::IOCQES, NVM_IOCQES);
        self.regs.write(CC, self.cc);

        // "CAP value may change after initial CC write"
        self.cap = self.read_cap(hal)?;
        let mut timeout = self.cap.get(Cap::TO) as u32;
        if self.cap.is_set(Cap::CRWMS) {
            let crto: Crto = self.regs.read(CRTO);
            let crwmt = crto.get(Crto::CRWMT);
            // "CRTO should always be greater or equal to CAP.TO, but some
            // devices are known to get this wrong. Use the larger of the two."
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
        self.regs.write(CC, self.cc);
        self.wait_csts(hal, Wait::Ready, Csts::RDY, 1, ready_timeout(timeout))
            .await
    }

    /// Linux `nvme_disable_ctrl(ctrl, shutdown = false)`.
    async fn disable_inner<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.cc = self.cc.with(Cc::SHN, CC_SHN_NONE).with(Cc::EN, 0);
        self.regs.write(CC, self.cc);
        if let Some(d) = self.params.delay_before_chk_rdy {
            // linux: msleep(NVME_QUIRK_DELAY_AMOUNT)
            hal.sleep(d).await;
        }
        let to = self.cap.get(Cap::TO) as u32;
        self.wait_csts(hal, Wait::NotReady, Csts::RDY, 0, ready_timeout(to))
            .await
    }

    /// Clear `CC.EN` and wait for `CSTS.RDY` to clear. The I/O queues are
    /// gone afterwards (the caller should [`IoQueuePair::reset`] them).
    pub async fn disable<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let r = self.disable_inner(hal).await;
        if r.is_ok() {
            lifecycle::enter(hal, &mut self.state, State::Disabled);
        }
        self.admin.reset();
        r
    }

    /// Normal shutdown: `CC.SHN = 01b`, wait for `CSTS.SHST = 10b`
    /// (Linux `nvme_disable_ctrl(ctrl, true)`). The I/O queues should have
    /// been deleted first (`nvme_dev_disable()` does that); `CC.EN` is left
    /// set, as Linux leaves it.
    pub async fn shutdown<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.cc = self.cc.with(Cc::SHN, CC_SHN_NORMAL);
        self.regs.write(CC, self.cc);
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

    /// NVM Subsystem Reset: write the magic to `NSSR`, then read `CSTS` to
    /// flush the write (Linux `nvme_pci_subsystem_reset()`). Everything,
    /// including the PCI function, resets; the caller re-enables afterwards.
    pub fn subsystem_reset<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if !self.subsystem_reset_supported {
            return Err(Unsupported::SubsystemReset.into());
        }
        self.regs.write(NSSR, NSSR_MAGIC);
        let _flush: Csts = self.regs.read(CSTS);
        lifecycle::enter(hal, &mut self.state, State::Failed);
        self.admin.reset();
        Ok(())
    }

    /// Linux `nvme_wait_ready()`: poll `CSTS` every
    /// [`ready_poll`](Timeouts::ready_poll) until `field` reads `want`, the
    /// device vanishes (`csts == ~0`), or `limit` passes. Any failure
    /// leaves the controller [`State::Failed`].
    async fn wait_csts<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        what: Wait,
        field: Field<u32>,
        want: u32,
        limit: Duration,
    ) -> Result<()> {
        let bound = Bound::new(limit, self.cfg.timeouts.ready_poll);
        match wait::field(hal, what, &self.regs, CSTS, field, want, bound).await {
            Ok(_) => Ok(()),
            Err(w) => {
                let e = self.fatal_or(w.into());
                Err(self.fail(hal, e))
            }
        }
    }

    // ----------------------------------------------------------------------
    // Admin command channel
    // ----------------------------------------------------------------------

    fn require_ready(&self) -> Result<()> {
        if self.state == State::Ready {
            Ok(())
        } else {
            Err(Invalid::NotReady { state: self.state }.into())
        }
    }

    /// Put one admin command on the admin SQ and ring the doorbell
    /// (fenced); returns the command id assigned. Never waits: the
    /// completion comes back through [`poll_admin`](Self::poll_admin).
    ///
    /// Ids cycle through `0..depth - 1` (the last is the AER's), so at most
    /// `depth - 2` commands may be outstanding at once. Fails with
    /// [`Fault::AdminQueueFull`] when the controller has not fetched
    /// enough of the queue to take another.
    pub fn submit_admin<B: Barrier + ?Sized>(&mut self, b: &B, mut sqe: Sqe) -> Result<u16> {
        self.require_ready()?;
        let cid = self.admin.alloc_cid();
        sqe.set_cid(cid);
        if self.admin.sq.push(&sqe).is_err() {
            return Err(Fault::AdminQueueFull.into());
        }
        let db = sq_tail_doorbell(0, self.dstrd());
        self.admin.sq.ring_doorbell(b, &self.regs, db);
        Ok(cid)
    }

    /// Reap the admin CQ. Asynchronous Event Request completions become the
    /// pending event ([`take_event`](Self::take_event)); every other
    /// completion is yielded. Dropping the iterator rings the CQ head
    /// doorbell if anything was consumed.
    ///
    /// Never waits and never logs: the admin vector's interrupt handler may
    /// call it (with the controller owner's exclusion), or it may only wake
    /// the future in [`admin_command`](Self::admin_command), which calls it.
    pub fn poll_admin<'a, B: Barrier + ?Sized>(
        &'a mut self,
        b: &'a B,
    ) -> AdminCompletions<'a, M, D, B> {
        AdminCompletions {
            ctrl: self,
            b,
            consumed: false,
        }
    }

    /// Issue one admin command and wait for its completion: the
    /// [`submit_admin`](Self::submit_admin) + [`poll_admin`](Self::poll_admin)
    /// pair under [`Timeouts::admin`]. Returns the raw completion; use
    /// [`checked`](Self::checked) to turn a non-success status into an
    /// error. A completion for any other id is stale and dropped (Linux:
    /// "invalid id %d completed on queue %d").
    ///
    /// On a timeout, `CFS` or a vanished device the controller is
    /// [`State::Failed`] (linux: `nvme_timeout()` on the admin queue resets
    /// the controller).
    pub async fn admin_command<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
        sqe: Sqe,
    ) -> Result<Cqe> {
        let opcode = sqe.opcode();
        let cid = match self.submit_admin(hal, sqe) {
            Ok(cid) => cid,
            Err(e @ Error::Device(_)) => return Err(self.fail(hal, e)),
            Err(e) => return Err(e),
        };
        // Linux learns of a dead controller when the 60 s timer fires and
        // `nvme_timeout()` reads CSTS. Reading CSTS on every poll would be an
        // MMIO read per poll; once per `fatal_check` fails fast on CFS or a
        // vanished device without that cost.
        let t = self.cfg.timeouts;
        let mut last_check = hal.now();
        let r = wait::until(hal, Wait::AdminCompletion { opcode }, t.admin, || {
            for cqe in self.poll_admin(hal) {
                if cqe.cid() == cid {
                    return Some(Ok(cqe));
                }
                log!(hal, Warn, "invalid id {} completed on queue 0", cqe.cid());
            }
            let now = hal.now();
            if now - last_check >= t.fatal_check {
                last_check = now;
                let csts = self.csts();
                if csts.is_gone() {
                    return Some(Err(Error::Gone));
                }
                if csts.is_set(Csts::CFS) {
                    return Some(Err(Fault::Fatal { csts: csts.raw() }.into()));
                }
            }
            None
        })
        .await;
        match r {
            Ok(Ok(cqe)) => Ok(cqe),
            Ok(Err(e)) => Err(self.fail(hal, e)),
            Err(w) => {
                let e = self.fatal_or(w.into());
                Err(self.fail(hal, e))
            }
        }
    }

    /// Turn a completion with a non-success status into [`Fault::Command`].
    pub fn checked(opcode: u8, cqe: Cqe) -> Result<Cqe> {
        let status = cqe.status();
        if status.is_success() {
            Ok(cqe)
        } else {
            Err(Fault::Command { opcode, status }.into())
        }
    }

    async fn admin_checked<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
        sqe: Sqe,
    ) -> Result<Cqe> {
        let opcode = sqe.opcode();
        let cqe = self.admin_command(hal, sqe).await?;
        Self::checked(opcode, cqe)
    }

    /// An Asynchronous Event that [`poll_admin`](Self::poll_admin) (or a
    /// command waiting in [`admin_command`](Self::admin_command)) reaped.
    pub fn take_event(&mut self) -> Option<AsyncEvent> {
        self.pending_event.take()
    }

    /// Is an Asynchronous Event Request outstanding?
    #[must_use]
    pub const fn aer_outstanding(&self) -> bool {
        self.admin.aer_outstanding
    }

    /// Post the one Asynchronous Event Request if none is outstanding
    /// (Linux `nvme_pci_submit_async_event()`). Returns whether one was
    /// posted. After an event is consumed, Linux reposts unless
    /// [`AsyncEvent::should_resubmit`] says not to.
    pub fn submit_aer<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<bool> {
        self.require_ready()?;
        if self.admin.aer_outstanding {
            return Ok(false);
        }
        let sqe = async_event_request().with_cid(self.admin.aer_cid());
        if self.admin.sq.push(&sqe).is_err() {
            return Ok(false);
        }
        let db = sq_tail_doorbell(0, self.dstrd());
        self.admin.sq.ring_doorbell(b, &self.regs, db);
        self.admin.aer_outstanding = true;
        Ok(true)
    }

    // ----------------------------------------------------------------------
    // Identify
    // ----------------------------------------------------------------------

    fn identify_prps<B: DmaBuffer>(&self, buf: &B) -> Result<crate::prp::Prps> {
        if buf.len() < IDENTIFY_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: IDENTIFY_SIZE,
                have: buf.len(),
            }
            .into());
        }
        // 4 KiB at any offset spans at most two pages: never needs a list.
        Ok(prps_for_small_transfer(
            self.page,
            buf.bus_addr(),
            IDENTIFY_SIZE,
        )?)
    }

    /// Identify Controller into `buf` (4 KiB), keep the fields the driver
    /// needs, and apply identify-keyed quirks (Linux `nvme_init_identify()`).
    pub async fn identify_controller<H, B>(
        &mut self,
        hal: &H,
        buf: &mut B,
    ) -> Result<ControllerIdentity>
    where
        H: Sleep + Barrier + Diag + ?Sized,
        B: DmaBuffer,
    {
        let prps = self.identify_prps(buf)?;
        let sqe = prps.apply(Identify::controller().encode());
        self.admin_checked(hal, sqe).await?;
        buf.sync_for_cpu(0, IDENTIFY_SIZE);
        let id = IdCtrl::new(DmaBytes(&*buf))?.summarize();

        // linux: for each core_quirks entry, if quirk_matches(id, q)
        // ctrl->quirks |= q->quirks. Resolved from the configured set each
        // time, so a re-identify never accumulates.
        let extra = quirks::identify_quirks(id.vid, &id.mn, &id.fr);
        if !extra.is_empty() {
            log!(hal, Info, "identify-keyed quirks {:?}", extra);
        }
        self.quirks = self.cfg.quirks | extra;
        self.params = Params::resolve(self.quirks, self.cap, &self.cfg);
        if self.params.check_entry_sizes && !id.supports_standard_entry_sizes() {
            return Err(Unsupported::QueueEntrySize {
                sqes: id.sqes,
                cqes: id.cqes,
            }
            .into());
        }
        // linux: ctrl->shutdown_timeout from id->rtd3e
        self.shutdown_timeout = self.cfg.timeouts.shutdown(id.rtd3e);
        self.identity = Some(id);
        Ok(id)
    }

    /// Identify Namespace `nsid` into `buf` (4 KiB) and summarise it
    /// (Linux `nvme_identify_ns()`).
    pub async fn identify_namespace<H, B>(
        &mut self,
        hal: &H,
        nsid: u32,
        buf: &mut B,
    ) -> Result<NamespaceIdentity>
    where
        H: Sleep + Barrier + Diag + ?Sized,
        B: DmaBuffer,
    {
        let prps = self.identify_prps(buf)?;
        let sqe = prps.apply(Identify::namespace(nsid).encode());
        self.admin_checked(hal, sqe).await?;
        buf.sync_for_cpu(0, IDENTIFY_SIZE);
        Ok(IdNs::new(DmaBytes(&*buf))?.summarize())
    }

    /// Active Namespace ID list (CNS 02h) with NSIDs greater than `after`
    /// into `buf`; read it with [`crate::wire::NsList`]. Controllers with
    /// `IDENTIFY_CNS` mishandle this; Linux then scans `1..=NN` with
    /// Identify Namespace instead (`nvme_scan_ns_sequential()`), and so
    /// should the caller.
    pub async fn identify_active_namespaces<H, B>(
        &mut self,
        hal: &H,
        after: u32,
        buf: &mut B,
    ) -> Result<()>
    where
        H: Sleep + Barrier + Diag + ?Sized,
        B: DmaBuffer,
    {
        if !self.params.ns_list {
            return Err(
                Unsupported::IdentifyCns(crate::wire::identify::cns::NS_ACTIVE_LIST).into(),
            );
        }
        if buf.len() < NS_LIST_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: NS_LIST_SIZE,
                have: buf.len(),
            }
            .into());
        }
        let prps = self.identify_prps(buf)?;
        let sqe = prps.apply(Identify::active_namespaces(after).encode());
        self.admin_checked(hal, sqe).await?;
        buf.sync_for_cpu(0, NS_LIST_SIZE);
        Ok(())
    }

    // ----------------------------------------------------------------------
    // Features, log pages, abort
    // ----------------------------------------------------------------------

    /// Set Features `fid` to `dword11`; returns the completion's DW0.
    pub async fn set_features<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
        fid: u8,
        dword11: u32,
    ) -> Result<u32> {
        let cqe = self.admin_checked(hal, Features::set(fid, dword11)).await?;
        Ok(cqe.result())
    }

    /// Get Features `fid` (current value); returns the completion's DW0.
    pub async fn get_features<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
        fid: u8,
        sel: u8,
    ) -> Result<u32> {
        let cqe = self.admin_checked(hal, Features::get(fid, sel)).await?;
        Ok(cqe.result())
    }

    /// Negotiate the number of I/O queue pairs (Linux `nvme_set_queue_count()`).
    /// Returns how many the controller granted, at most `wanted`. A status
    /// error from the controller yields `Ok(0)`: "Degraded controllers might
    /// return an error when setting the queue count. We still want to be
    /// able to bring them online and offer access to the admin queue."
    pub async fn set_io_queue_count<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
        wanted: u16,
    ) -> Result<u16> {
        let want = wanted.min(self.params.max_io_queues);
        if want == 0 {
            return Ok(0);
        }
        let dword = NumberOfQueues::symmetric(want).to_dword();
        let cqe = self
            .admin_command(hal, Features::set(fid::NUM_QUEUES, dword))
            .await?;
        if !cqe.status().is_success() {
            log!(hal, Error, "could not set queue count ({:?})", cqe.status());
            return Ok(0);
        }
        let granted = NumberOfQueues::from_dword(cqe.result()).usable_pairs();
        Ok(want.min(granted))
    }

    /// Enable the asynchronous events Linux enables (`nvme_enable_aen()`)
    /// and post the first AER. Requires identification. A Set Features
    /// failure is logged, not fatal, as in Linux.
    pub async fn configure_async_events<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<AsyncEventConfig> {
        let id = self.identity.ok_or(Invalid::NotIdentified)?;
        let cfg = AsyncEventConfig::linux_default(id.oaes);
        if cfg.raw() != 0 {
            let cqe = self
                .admin_command(hal, Features::set(fid::ASYNC_EVENT, cfg.raw()))
                .await?;
            if !cqe.status().is_success() {
                log!(
                    hal,
                    Warn,
                    "failed to configure AEN (cfg {:#x}): {:?}",
                    cfg.raw(),
                    cqe.status()
                );
            }
        }
        self.submit_aer(hal)?;
        Ok(cfg)
    }

    /// Get Log Page into `buf`; `list` is PRP list memory for transfers
    /// over two pages (`None` if `req.len` fits without one).
    pub async fn get_log_page<H, B, L>(
        &mut self,
        hal: &H,
        req: GetLogPage,
        buf: &mut B,
        list: Option<&mut L>,
    ) -> Result<()>
    where
        H: Sleep + Barrier + Diag + ?Sized,
        B: DmaBuffer,
        L: DmaBuffer,
    {
        let len = req.len as usize;
        if buf.len() < len {
            return Err(Invalid::BufferTooSmall {
                need: len,
                have: buf.len(),
            }
            .into());
        }
        let prps = build_contiguous_prps(self.page, buf.bus_addr(), len, list)?;
        let sqe = prps.apply(req.encode()?);
        self.admin_checked(hal, sqe).await?;
        buf.sync_for_cpu(0, len);
        Ok(())
    }

    /// Abort command `cid` on submission queue `sqid`. Returns whether the
    /// controller says it aborted it (Linux `nvme_timeout()` issues this
    /// once before falling back to a controller reset). The abort limit is
    /// Identify `ACL + 1` concurrent aborts.
    pub async fn abort<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
        sqid: u16,
        cid: u16,
    ) -> Result<bool> {
        let cqe = self
            .admin_checked(hal, Abort { sqid, cid }.encode())
            .await?;
        Ok(Abort::was_aborted(cqe.result()))
    }

    // ----------------------------------------------------------------------
    // I/O queues
    // ----------------------------------------------------------------------

    /// Create the completion queue then the submission queue of `pair`
    /// (Linux `nvme_create_queue()`). `vector` is the interrupt vector for
    /// the CQ, or `None` for a polled queue (interrupts disabled). If the SQ
    /// cannot be created the CQ is deleted again.
    pub async fn create_io_queue_pair<H, PM, PD>(
        &mut self,
        hal: &H,
        pair: &mut IoQueuePair<PM, PD>,
        vector: Option<u16>,
    ) -> Result<()>
    where
        H: Sleep + Barrier + Diag + ?Sized,
        PM: Mmio,
        PD: DmaBuffer,
    {
        self.require_ready()?;
        let qid = pair.qid();
        let depth = pair.depth();
        if depth > self.cap.max_queue_entries() {
            return Err(Invalid::QueueDepth {
                depth,
                min: crate::queue::MIN_QUEUE_DEPTH,
                max: self.cap.max_queue_entries(),
            }
            .into());
        }
        // §5.4/5.5: a physically contiguous queue's PRP1 is CC.MPS aligned.
        if !pair.sq_bus_addr().is_aligned(self.page.bytes())
            || !pair.cq_bus_addr().is_aligned(self.page.bytes())
        {
            return Err(Invalid::BufferMisaligned {
                align: self.page.bytes(),
            }
            .into());
        }
        // linux: adapter_alloc_cq()
        let cq = CreateCq {
            qid,
            size: depth as u16, // 65536 wraps to 0 == 0's based 65535, as the spec encodes it
            addr: pair.cq_bus_addr().0,
            irq_enabled: vector.is_some(),
            vector: vector.unwrap_or(0),
        };
        self.admin_checked(hal, cq.encode()).await?;

        // linux: adapter_alloc_sq()
        let sq = CreateSq {
            qid,
            size: depth as u16,
            addr: pair.sq_bus_addr().0,
            cqid: qid,
            priority: self.params.sq_priority,
        };
        if let Err(e) = self.admin_checked(hal, sq.encode()).await {
            // linux: release_cq: adapter_delete_cq(dev, qid), result ignored
            let r = self.admin_command(hal, DeleteQueue::cq(qid)).await;
            hw::ignore(hal, Wait::ReleaseCq { qid }, r);
            return Err(e);
        }
        pair.activate(vector);
        Ok(())
    }

    /// Delete the submission queue then the completion queue of `pair`
    /// (Linux `nvme_delete_io_queues()`: all SQs, then all CQs). The pair's
    /// ring state is reset; its memory can be reused or freed.
    pub async fn delete_io_queue_pair<H, PM, PD>(
        &mut self,
        hal: &H,
        pair: &mut IoQueuePair<PM, PD>,
    ) -> Result<()>
    where
        H: Sleep + Barrier + Diag + ?Sized,
        PM: Mmio,
        PD: DmaBuffer,
    {
        self.require_ready()?;
        let qid = pair.qid();
        let sq = self.admin_checked(hal, DeleteQueue::sq(qid)).await;
        let cq = self.admin_checked(hal, DeleteQueue::cq(qid)).await;
        pair.deactivate();
        pair.reset();
        // `reset` zeroed the CQ; order that before whatever register write
        // comes next (a shutdown's `CC`, a re-creation's doorbell), as
        // Linux's writel() would, so the device never sees the stores late.
        hal.fence(Fence::DmaWrite);
        sq.and(cq).map(|_| ())
    }

    /// Mask interrupt `vector` via `INTMS` (pin/MSI only).
    pub fn mask_vector(&self, vector: u32) {
        crate::io::mask_vector(&self.regs, vector);
    }
    /// Unmask interrupt `vector` via `INTMC` (pin/MSI only).
    pub fn unmask_vector(&self, vector: u32) {
        crate::io::unmask_vector(&self.regs, vector);
    }
}

/// The admin completions [`Controller::poll_admin`] reaps: every entry
/// that is not the AER's. Rings the admin CQ head doorbell on drop if
/// anything was consumed.
pub struct AdminCompletions<'a, M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> {
    ctrl: &'a mut Controller<M, D>,
    b: &'a B,
    consumed: bool,
}

impl<M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> Iterator for AdminCompletions<'_, M, D, B> {
    type Item = Cqe;

    fn next(&mut self) -> Option<Cqe> {
        let admin = &mut self.ctrl.admin;
        loop {
            let cqe = admin.cq.pop(self.b)?;
            self.consumed = true;
            // A bad sq_head is the controller's bookkeeping error; the slot
            // accounting stays where it was (the entry is still delivered).
            let _ = admin.sq.reclaim(cqe.sq_head());
            if cqe.cid() != admin.aer_cid() {
                return Some(cqe);
            }
            admin.aer_outstanding = false;
            if cqe.status().is_success() {
                self.ctrl.pending_event = Some(AsyncEvent::from_result(cqe.result()));
            }
        }
    }
}

impl<M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> Drop for AdminCompletions<'_, M, D, B> {
    fn drop(&mut self) {
        if self.consumed {
            let db = cq_head_doorbell(0, self.ctrl.dstrd());
            self.ctrl.admin.cq.ring_doorbell(&self.ctrl.regs, db);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::pci::PciKey;

    #[test]
    fn for_pci_reads_the_quirk_row() {
        let pci = sim::pci::ConfigBytes::new().with_id(PciId::new(0x8086, 0x0953));
        let cfg = Config::for_pci(PciKey::read_from(&pci)).unwrap();
        assert_eq!(
            Some(cfg),
            Config::for_pci(PciKey::new(PciId::new(0x8086, 0x0953)))
        );
        assert!(!cfg.quirks.is_empty(), "the Intel 750 row applies");
    }

    #[test]
    fn params_resolve_the_value_quirks() {
        let cfg = Config::for_pci(PciKey::new(PciId::new(0x1b36, 0x0010))).unwrap();
        let cap = Cap(0x0000_0020_2001_03ff);
        let p = Params::resolve(Quirks::NONE, cap, &cfg);
        assert_eq!(p.delay_before_chk_rdy, None);
        assert_eq!(p.sq_priority, QueuePriority::Urgent);
        assert_eq!((p.io_sqe_shift, p.max_io_queues), (6, u16::MAX));
        assert!(p.ns_list && p.check_entry_sizes);
        let q = Quirks::DELAY_BEFORE_CHK_RDY
            .with(Quirks::MEDIUM_PRIO_SQ)
            .with(Quirks::SHARED_TAGS)
            .with(Quirks::IDENTIFY_CNS)
            .with(Quirks::SQES_128_BYTES);
        let p = Params::resolve(q, cap, &cfg);
        assert_eq!(p.delay_before_chk_rdy, Some(ms(2300)));
        assert_eq!(p.sq_priority, QueuePriority::Medium);
        assert_eq!((p.io_sqe_shift, p.max_io_queues), (7, 1));
        assert!(!p.ns_list && !p.check_entry_sizes);
    }

    #[test]
    fn admin_cids_skip_the_aer() {
        let mut cid = 0;
        for _ in 0..100 {
            assert_ne!(cid, aer_cid(32));
            cid = next_admin_cid(cid, 32);
        }
    }

    #[test]
    fn timeouts_match_linux_arithmetic() {
        // CAP.TO = 30 (15 s): (30 + 1) / 2 = 15 s
        assert_eq!(ready_timeout(30), s(15));
        // CAP.TO = 1 (500 ms) rounds up to 1 s; TO = 0 gives 0 s (one check).
        assert_eq!(ready_timeout(1), s(1));
        assert_eq!(ready_timeout(0), Duration::ZERO);
        assert_eq!(ready_timeout(255), s(128));
        let t = Timeouts::LINUX;
        assert_eq!(t.shutdown(0), s(5));
        assert_eq!(t.shutdown(1_000_000), s(5));
        assert_eq!(t.shutdown(10_000_000), s(10));
        assert_eq!(t.shutdown(u32::MAX), s(60));
    }
}
