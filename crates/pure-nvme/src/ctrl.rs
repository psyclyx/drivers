//! The control path: controller reset, initialisation, identification,
//! queue creation, shutdown and recovery.
//!
//! Every function here is `async` and yields only through `Hal::sleep`
//! inside [`wait_for`]. The sequences and timeouts are Linux's:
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
//! Admin commands are issued one at a time and their completion is polled
//! for on the admin CQ; the one Asynchronous Event Request that stays
//! outstanding has a reserved command id (Linux `NVME_AQ_BLK_MQ_DEPTH`) and
//! its completion is stashed as an event when it arrives.

use core::time::Duration;

use pure_hw::wait::{WaitError, wait_field, wait_for};
use pure_hw::{DmaBuffer, Field, Hal, Mmio, PciConfig, log};

use crate::error::{Error, Invalid, Unsupported, Wait};
use crate::io::{IoQueuePair, QueueGeometry};
use crate::prp::{
    PageSize, PrpError, build_contiguous_prps, page_size_from_shift, prps_for_small_transfer,
};
use crate::queue::{ADMIN_QUEUE_DEPTH, CompletionQueue, SQE_SHIFT, SubmissionQueue};
use crate::quirks::{self, PciId, Quirks};
use crate::regs::{
    ACQ, AQA, ASQ, Aqa, CAP, CAP_CSS_CSI, CC, CC_AMS_RR, CC_CSS_CSI, CC_CSS_NVM, CC_SHN_NONE,
    CC_SHN_NORMAL, CRTO, CSTS, CSTS_SHST_COMPLETE, Cap, Cc, Crto, Csts, NSSR, NSSR_MAGIC,
    NVM_IOCQES, NVM_IOSQES, VS, Vs, cq_head_doorbell, sq_tail_doorbell, version,
};
use crate::wire::admin::{
    Abort, AsyncEvent, CreateCq, CreateSq, DeleteQueue, Features, GetLogPage, Identify,
    QueuePriority, async_event_request, opcode_name as admin_opcode_name,
};
use crate::wire::features::{AsyncEventConfig, NumberOfQueues, fid};
use crate::wire::identify::{IDENTIFY_SIZE, IDENTIFY_SIZE as NS_LIST_SIZE};
use crate::wire::{ControllerIdentity, Cqe, DmaBytes, IdCtrl, IdNs, NamespaceIdentity, Sqe};

/// Every bounded wait the control path performs that does not come from a
/// device register, with Linux's values. The two that do (`CSTS.RDY` after
/// `CC.EN`, from `CAP.TO`/`CRTO`; shutdown, from Identify `RTD3E`) are
/// computed by [`ready_timeout`] and [`Timeouts::shutdown`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// An admin command to complete (Linux `admin_timeout` module
    /// parameter, 60 s).
    pub admin: Duration,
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
    /// Interval between `CSTS` reads while waiting for a ready transition
    /// (Linux `nvme_wait_ready()`: `usleep_range(1000, 2000)`).
    pub ready_poll: Duration,
    /// Interval between admin CQ polls while waiting for a command. Not
    /// from Linux (which is interrupt driven); a caller with interrupts
    /// wakes the sleeping future early, so this only bounds the latency of
    /// a pure poll.
    pub admin_poll: Duration,
    /// How often, while waiting for an admin completion, `CSTS` is read to
    /// notice `CFS` or a vanished device before the full timeout. Not from
    /// Linux, which only reads `CSTS` when the request timer fires.
    pub fatal_check: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        admin: Duration::from_secs(60),
        io: Duration::from_secs(30),
        shutdown_default: Duration::from_secs(5),
        shutdown_max: Duration::from_secs(60),
        ready_poll: Duration::from_millis(1),
        admin_poll: Duration::from_micros(100),
        fatal_check: Duration::from_millis(10),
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

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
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
    /// Linux's defaults for a device with this PCI id.
    #[must_use]
    pub fn for_pci(pci_id: PciId) -> Self {
        Self {
            page_shift: 12,
            pci_id,
            quirks: quirks::pci_quirks(pci_id),
            io_queue_depth: quirks::DEFAULT_IO_QUEUE_DEPTH,
            admin_queue_depth: ADMIN_QUEUE_DEPTH,
            timeouts: Timeouts::LINUX,
        }
    }
    /// [`for_pci`](Self::for_pci) with the id read from configuration space.
    pub fn for_pci_config<C: PciConfig + ?Sized>(cfg: &C) -> Self {
        Self::for_pci(PciId::read_from(cfg))
    }
}

/// The admin queue pair, owned by the controller.
struct AdminQueue<H: Hal> {
    sq: SubmissionQueue<H::Dma>,
    cq: CompletionQueue<H::Dma>,
    next_cid: u16,
    aer_outstanding: bool,
}

impl<H: Hal> AdminQueue<H> {
    /// Command id reserved for the Asynchronous Event Request (Linux
    /// `NVME_AQ_BLK_MQ_DEPTH = NVME_AQ_DEPTH - NVME_NR_AEN_COMMANDS`, i.e.
    /// the last tag).
    fn aer_cid(&self) -> u16 {
        (self.sq.depth() - 1) as u16
    }

    fn alloc_cid(&mut self) -> u16 {
        let cid = self.next_cid;
        self.next_cid = if u32::from(cid) + 2 >= self.sq.depth() {
            0
        } else {
            cid + 1
        };
        cid
    }

    fn reset(&mut self) {
        self.sq.reset();
        self.cq.reset();
        self.next_cid = 0;
        self.aer_outstanding = false;
    }
}

/// The NVMe controller: registers, admin queue, state.
///
/// See the [crate docs](crate) for the ownership and concurrency contract.
pub struct Controller<H: Hal> {
    regs: H::Mmio,
    cfg: Config,
    cap: Cap,
    vs: Vs,
    page: PageSize,
    subsystem_reset_supported: bool,
    cc: Cc,
    state: State,
    admin: AdminQueue<H>,
    identity: Option<ControllerIdentity>,
    shutdown_timeout: Duration,
    io_queue_depth: u32,
    pending_event: Option<AsyncEvent>,
}

impl<H: Hal> Controller<H> {
    /// Attach to a controller. Reads `CAP`, `VS` and `CSTS` and validates
    /// the caller's configuration against them; does not change anything.
    ///
    /// `admin_sq` and `admin_cq` must be page aligned and hold
    /// `cfg.admin_queue_depth` entries of 64 and 16 bytes.
    pub fn new(
        regs: H::Mmio,
        admin_sq: H::Dma,
        admin_cq: H::Dma,
        cfg: Config,
    ) -> Result<Self, Error> {
        let csts: Csts = regs.read(CSTS);
        if csts.is_gone() {
            return Err(Error::ControllerGone);
        }
        let cap: Cap = regs.read(CAP);
        let vs: Vs = regs.read(VS);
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
        let io_queue_depth =
            quirks::io_queue_depth(cap, cfg.pci_id, cfg.quirks, cfg.io_queue_depth);
        Ok(Self {
            regs,
            cfg,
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
            io_queue_depth,
            pending_event: None,
        })
    }

    fn check_page_aligned(page: PageSize, buf: &H::Dma) -> Result<(), Error> {
        if buf.bus_addr().is_aligned(page.bytes()) {
            Ok(())
        } else {
            Err(Invalid::BufferMisaligned {
                align: page.bytes(),
            }
            .into())
        }
    }

    fn check_page_size(cap: Cap, page: PageSize) -> Result<(), Error> {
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
    /// Quirks in effect (PCI id ones plus identify-keyed ones once
    /// identified).
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.cfg.quirks
    }
    /// The configuration (with the quirks as refined so far).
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
            dstrd: self.cap.get(Cap::DSTRD) as u32,
            sqe_shift: quirks::io_sqe_shift(self.cfg.quirks),
            depth: self.io_queue_depth,
        }
    }
    /// The register region (BAR0).
    pub fn mmio(&self) -> &H::Mmio {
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
    /// `pure-sim`); the pair only touches its own two doorbells.
    pub fn mmio_handle(&self) -> H::Mmio
    where
        H::Mmio: Clone,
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

    // ----------------------------------------------------------------------
    // Reset / enable / disable / shutdown
    // ----------------------------------------------------------------------

    /// Bring the controller from any state to [`State::Ready`] with the
    /// admin queue programmed. Safe to call on a controller that is already
    /// enabled: it is disabled first ("If the device has been passed off to
    /// us in an enabled state, just clear the enabled bit",
    /// `nvme_pci_configure_admin_queue()`).
    pub async fn enable(&mut self, hal: &H) -> Result<(), Error> {
        // linux: nvme_pci_enable(): if (readl(CSTS) == -1) -> -ENODEV
        let csts = self.csts();
        if csts.is_gone() {
            self.state = State::Failed;
            return Err(Error::ControllerGone);
        }
        self.cap = self.regs.read(CAP);
        self.identity = None;
        self.pending_event = None;

        // linux: nvme_pci_configure_admin_queue(): clear a stale NSSRO
        if self.subsystem_reset_supported && csts.is_set(Csts::NSSRO) {
            self.regs.write(CSTS, Csts(0).with(Csts::NSSRO, 1));
        }

        self.disable_inner(hal).await?;

        // linux: nvme_pci_configure_admin_queue(): AQA, ASQ, ACQ
        self.admin.reset();
        self.regs.write(AQA, Aqa::for_depth(self.admin.sq.depth()));
        self.regs.write(ASQ, self.admin.sq.bus_addr().0);
        self.regs.write(ACQ, self.admin.cq.bus_addr().0);

        self.enable_inner(hal).await?;
        self.state = State::Ready;
        log!(
            hal,
            Info,
            "nvme: controller enabled (VS {}.{}.{}, MQES {}, DSTRD {}, quirks {:?})",
            self.vs.get(Vs::MJR),
            self.vs.get(Vs::MNR),
            self.vs.get(Vs::TER),
            self.cap.get(Cap::MQES),
            self.cap.get(Cap::DSTRD),
            self.cfg.quirks
        );
        Ok(())
    }

    /// Linux `nvme_enable_ctrl()`.
    async fn enable_inner(&mut self, hal: &H) -> Result<(), Error> {
        self.cap = self.regs.read(CAP);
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
        self.cap = self.regs.read(CAP);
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
                    "nvme: bad crto:{:#x} cap:{:#x}",
                    crto.raw(),
                    self.cap.raw()
                );
            } else {
                timeout = crwmt;
            }
        }

        self.cc = self.cc.with(Cc::EN, 1);
        self.regs.write(CC, self.cc);
        self.wait_csts(hal, Csts::RDY, 1, ready_timeout(timeout), Wait::Ready)
            .await
    }

    /// Linux `nvme_disable_ctrl(ctrl, shutdown = false)`.
    async fn disable_inner(&mut self, hal: &H) -> Result<(), Error> {
        self.cc = self.cc.with(Cc::SHN, CC_SHN_NONE).with(Cc::EN, 0);
        self.regs.write(CC, self.cc);
        if self.cfg.quirks.contains(Quirks::DELAY_BEFORE_CHK_RDY) {
            // linux: msleep(NVME_QUIRK_DELAY_AMOUNT)
            hal.sleep(quirks::DELAY_BEFORE_CHK_RDY).await;
        }
        let to = self.cap.get(Cap::TO) as u32;
        self.wait_csts(hal, Csts::RDY, 0, ready_timeout(to), Wait::NotReady)
            .await
    }

    /// Clear `CC.EN` and wait for `CSTS.RDY` to clear. The I/O queues are
    /// gone afterwards (the caller should [`IoQueuePair::reset`] them).
    pub async fn disable(&mut self, hal: &H) -> Result<(), Error> {
        let r = self.disable_inner(hal).await;
        self.state = if r.is_ok() {
            State::Disabled
        } else {
            State::Failed
        };
        self.admin.reset();
        r
    }

    /// Normal shutdown: `CC.SHN = 01b`, wait for `CSTS.SHST = 10b`
    /// (Linux `nvme_disable_ctrl(ctrl, true)`). The I/O queues should have
    /// been deleted first (`nvme_dev_disable()` does that); `CC.EN` is left
    /// set, as Linux leaves it.
    pub async fn shutdown(&mut self, hal: &H) -> Result<(), Error> {
        self.cc = self.cc.with(Cc::SHN, CC_SHN_NORMAL);
        self.regs.write(CC, self.cc);
        let timeout = self.shutdown_timeout;
        let r = self
            .wait_csts(
                hal,
                Csts::SHST,
                CSTS_SHST_COMPLETE,
                timeout,
                Wait::ShutdownComplete,
            )
            .await;
        self.state = if r.is_ok() {
            State::ShutDown
        } else {
            State::Failed
        };
        r
    }

    /// NVM Subsystem Reset: write the magic to `NSSR`, then read `CSTS` to
    /// flush the write (Linux `nvme_pci_subsystem_reset()`). Everything,
    /// including the PCI function, resets; the caller re-enables afterwards.
    pub fn subsystem_reset(&mut self) -> Result<(), Error> {
        if !self.subsystem_reset_supported {
            return Err(Unsupported::SubsystemReset.into());
        }
        self.regs.write(NSSR, NSSR_MAGIC);
        let _ = self.regs.read(CSTS);
        self.state = State::Failed;
        self.admin.reset();
        Ok(())
    }

    /// Linux `nvme_wait_ready()`: poll `CSTS` every millisecond until
    /// `field` reads `want`, the device vanishes (`csts == ~0`), or
    /// `timeout` passes.
    async fn wait_csts(
        &mut self,
        hal: &H,
        field: Field<u32>,
        want: u32,
        timeout: Duration,
        what: Wait,
    ) -> Result<(), Error> {
        let poll = self.cfg.timeouts.ready_poll;
        match wait_field(hal, &self.regs, CSTS, field, want, timeout, poll).await {
            Ok(_) => Ok(()),
            Err(WaitError::Gone) => {
                self.state = State::Failed;
                Err(Error::ControllerGone)
            }
            Err(WaitError::Timeout(t)) => {
                self.state = State::Failed;
                let csts = self.csts();
                log!(
                    hal,
                    Error,
                    "nvme: device not ready; aborting {:?}, CSTS={:#x}",
                    what,
                    csts.raw()
                );
                if csts.is_set(Csts::CFS) {
                    Err(Error::ControllerFatal { csts: csts.raw() })
                } else {
                    Err(Error::Timeout {
                        waiting_for: what,
                        timeout: t,
                    })
                }
            }
        }
    }

    // ----------------------------------------------------------------------
    // Admin commands
    // ----------------------------------------------------------------------

    fn require_ready(&self) -> Result<(), Error> {
        if self.state == State::Ready {
            Ok(())
        } else {
            Err(Error::State {
                required: "Ready",
                actual: self.state,
            })
        }
    }

    /// Issue one admin command and wait for its completion. The command id
    /// is assigned here. Returns the raw completion; use
    /// [`checked`](Self::checked) to turn a non-success status into an error.
    pub async fn admin_command(&mut self, hal: &H, mut sqe: Sqe) -> Result<Cqe, Error> {
        self.require_ready()?;
        let cid = self.admin.alloc_cid();
        sqe.set_cid(cid);
        let opcode = sqe.opcode();
        if self.admin.sq.push(&sqe).is_err() {
            // Only possible if the controller never reports SQ head progress.
            self.state = State::Failed;
            return Err(Error::Timeout {
                waiting_for: Wait::AdminCompletion { opcode },
                timeout: pure_hw::Timeout {
                    after: Duration::ZERO,
                },
            });
        }
        let dstrd = self.cap.get(Cap::DSTRD) as u32;
        self.admin
            .sq
            .ring_doorbell(hal, &self.regs, sq_tail_doorbell(0, dstrd));

        let admin = &mut self.admin;
        let regs = &self.regs;
        let pending_event = &mut self.pending_event;
        // Linux learns of a dead controller when the 60 s timer fires and
        // `nvme_timeout()` reads CSTS. Reading CSTS on every poll would be an
        // MMIO read per 100 us; once per `fatal_check` fails fast on CFS or
        // a vanished device without that cost.
        let t = self.cfg.timeouts;
        let mut last_check = hal.now();
        let r = wait_for(hal, t.admin, t.admin_poll, || {
            if let Some(cqe) = Self::reap_admin(hal, regs, admin, pending_event, dstrd, Some(cid)) {
                return Some(Ok(cqe));
            }
            let now = hal.now();
            if now - last_check >= t.fatal_check {
                last_check = now;
                let csts: Csts = regs.read(CSTS);
                if csts.is_gone() {
                    return Some(Err(Error::ControllerGone));
                }
                if csts.is_set(Csts::CFS) {
                    return Some(Err(Error::ControllerFatal { csts: csts.raw() }));
                }
            }
            None
        })
        .await;
        match r {
            Ok(Ok(cqe)) => Ok(cqe),
            Ok(Err(e)) => {
                self.state = State::Failed;
                log!(
                    hal,
                    Error,
                    "nvme: admin command {:#x} ({}) failed: {}",
                    opcode,
                    admin_opcode_name(opcode),
                    e
                );
                Err(e)
            }
            Err(t) => {
                // linux: nvme_timeout() on the admin queue -> reset the controller
                self.state = State::Failed;
                let csts = self.csts();
                log!(
                    hal,
                    Error,
                    "nvme: admin command {:#x} ({}) timed out, CSTS={:#x}",
                    opcode,
                    admin_opcode_name(opcode),
                    csts.raw()
                );
                if csts.is_gone() {
                    Err(Error::ControllerGone)
                } else if csts.is_set(Csts::CFS) {
                    Err(Error::ControllerFatal { csts: csts.raw() })
                } else {
                    Err(Error::Timeout {
                        waiting_for: Wait::AdminCompletion { opcode },
                        timeout: t,
                    })
                }
            }
        }
    }

    /// Drain the admin CQ. AER completions become the pending event; a
    /// completion with id `want` is returned; anything else is logged as
    /// stale (Linux: "invalid id %d completed on queue %d").
    fn reap_admin(
        hal: &H,
        regs: &H::Mmio,
        admin: &mut AdminQueue<H>,
        pending_event: &mut Option<AsyncEvent>,
        dstrd: u32,
        want: Option<u16>,
    ) -> Option<Cqe> {
        let mut found = None;
        let mut any = false;
        while let Some(cqe) = admin.cq.pop(hal) {
            any = true;
            if !admin.sq.reclaim(cqe.sq_head()) {
                log!(
                    hal,
                    Warn,
                    "nvme: admin completion with bad sq_head {}",
                    cqe.sq_head()
                );
            }
            if cqe.cid() == admin.aer_cid() {
                admin.aer_outstanding = false;
                if cqe.status().is_success() {
                    *pending_event = Some(AsyncEvent::from_result(cqe.result()));
                }
            } else if Some(cqe.cid()) == want {
                found = Some(cqe);
                break;
            } else {
                log!(
                    hal,
                    Warn,
                    "nvme: invalid id {} completed on queue 0",
                    cqe.cid()
                );
            }
        }
        if any {
            admin.cq.ring_doorbell(regs, cq_head_doorbell(0, dstrd));
        }
        found
    }

    /// Turn a completion with a non-success status into [`Error::Command`].
    pub fn checked(opcode: u8, cqe: Cqe) -> Result<Cqe, Error> {
        let status = cqe.status();
        if status.is_success() {
            Ok(cqe)
        } else {
            Err(Error::Command { opcode, status })
        }
    }

    async fn admin_checked(&mut self, hal: &H, sqe: Sqe) -> Result<Cqe, Error> {
        let opcode = sqe.opcode();
        let cqe = self.admin_command(hal, sqe).await?;
        Self::checked(opcode, cqe)
    }

    /// Service the admin CQ outside a synchronous command: the admin
    /// queue's interrupt handler calls this. Returns an Asynchronous Event
    /// if one completed (also retrievable later with [`take_event`](Self::take_event)).
    pub fn poll_admin(&mut self, hal: &H) -> Option<AsyncEvent> {
        let dstrd = self.cap.get(Cap::DSTRD) as u32;
        let stale = Self::reap_admin(
            hal,
            &self.regs,
            &mut self.admin,
            &mut self.pending_event,
            dstrd,
            None,
        );
        debug_assert!(stale.is_none());
        self.pending_event.take()
    }

    /// An Asynchronous Event that completed during a synchronous command.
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
    pub fn submit_aer(&mut self, hal: &H) -> Result<bool, Error> {
        self.require_ready()?;
        if self.admin.aer_outstanding {
            return Ok(false);
        }
        let sqe = async_event_request().with_cid(self.admin.aer_cid());
        if self.admin.sq.push(&sqe).is_err() {
            return Ok(false);
        }
        let dstrd = self.cap.get(Cap::DSTRD) as u32;
        self.admin
            .sq
            .ring_doorbell(hal, &self.regs, sq_tail_doorbell(0, dstrd));
        self.admin.aer_outstanding = true;
        Ok(true)
    }

    // ----------------------------------------------------------------------
    // Identify
    // ----------------------------------------------------------------------

    fn identify_prps(&self, buf: &H::Dma) -> Result<crate::prp::Prps, Error> {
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
    pub async fn identify_controller(
        &mut self,
        hal: &H,
        buf: &mut H::Dma,
    ) -> Result<ControllerIdentity, Error> {
        let prps = self.identify_prps(buf)?;
        let sqe = prps.apply(Identify::controller().encode());
        self.admin_checked(hal, sqe).await?;
        buf.sync_for_cpu(0, IDENTIFY_SIZE);
        let id = IdCtrl::new(DmaBytes(&*buf))?.summarize();

        // linux: for each core_quirks entry, if quirk_matches(id, q) ctrl->quirks |= q->quirks
        let extra = quirks::identify_quirks(id.vid, &id.mn, &id.fr);
        if !extra.is_empty() {
            log!(hal, Info, "nvme: identify-keyed quirks {:?}", extra);
            self.cfg.quirks |= extra;
        }
        if !self.cfg.quirks.contains(Quirks::SQES_128_BYTES) && !id.supports_standard_entry_sizes()
        {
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
    pub async fn identify_namespace(
        &mut self,
        hal: &H,
        nsid: u32,
        buf: &mut H::Dma,
    ) -> Result<NamespaceIdentity, Error> {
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
    pub async fn identify_active_namespaces(
        &mut self,
        hal: &H,
        after: u32,
        buf: &mut H::Dma,
    ) -> Result<(), Error> {
        if self.cfg.quirks.contains(Quirks::IDENTIFY_CNS) {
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
    pub async fn set_features(&mut self, hal: &H, fid: u8, dword11: u32) -> Result<u32, Error> {
        let cqe = self.admin_checked(hal, Features::set(fid, dword11)).await?;
        Ok(cqe.result())
    }

    /// Get Features `fid` (current value); returns the completion's DW0.
    pub async fn get_features(&mut self, hal: &H, fid: u8, sel: u8) -> Result<u32, Error> {
        let cqe = self.admin_checked(hal, Features::get(fid, sel)).await?;
        Ok(cqe.result())
    }

    /// Negotiate the number of I/O queue pairs (Linux `nvme_set_queue_count()`).
    /// Returns how many the controller granted, at most `wanted`. A status
    /// error from the controller yields `Ok(0)`: "Degraded controllers might
    /// return an error when setting the queue count. We still want to be
    /// able to bring them online and offer access to the admin queue."
    pub async fn set_io_queue_count(&mut self, hal: &H, wanted: u16) -> Result<u16, Error> {
        let want = quirks::max_io_queues(self.cfg.quirks, wanted);
        if want == 0 {
            return Ok(0);
        }
        let dword = NumberOfQueues::symmetric(want).to_dword();
        let cqe = self
            .admin_command(hal, Features::set(fid::NUM_QUEUES, dword))
            .await?;
        if !cqe.status().is_success() {
            log!(
                hal,
                Error,
                "nvme: could not set queue count ({:?})",
                cqe.status()
            );
            return Ok(0);
        }
        let granted = NumberOfQueues::from_dword(cqe.result()).usable_pairs();
        Ok(want.min(granted))
    }

    /// Enable the asynchronous events Linux enables (`nvme_enable_aen()`)
    /// and post the first AER. Requires identification. A Set Features
    /// failure is logged, not fatal, as in Linux.
    pub async fn configure_async_events(&mut self, hal: &H) -> Result<AsyncEventConfig, Error> {
        let id = self.identity.ok_or(Error::State {
            required: "identified",
            actual: self.state,
        })?;
        let cfg = AsyncEventConfig::linux_default(id.oaes);
        if cfg.raw() != 0 {
            match self
                .admin_command(hal, Features::set(fid::ASYNC_EVENT, cfg.raw()))
                .await
            {
                Ok(cqe) if cqe.status().is_success() => {}
                Ok(cqe) => log!(
                    hal,
                    Warn,
                    "nvme: failed to configure AEN (cfg {:#x}): {:?}",
                    cfg.raw(),
                    cqe.status()
                ),
                Err(e) => return Err(e),
            }
        }
        self.submit_aer(hal)?;
        Ok(cfg)
    }

    /// Get Log Page into `buf`; `list` is PRP list memory for transfers
    /// over two pages (`None` if `req.len` fits without one).
    pub async fn get_log_page(
        &mut self,
        hal: &H,
        req: GetLogPage,
        buf: &mut H::Dma,
        list: Option<&mut H::Dma>,
    ) -> Result<(), Error> {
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
    pub async fn abort(&mut self, hal: &H, sqid: u16, cid: u16) -> Result<bool, Error> {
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
    pub async fn create_io_queue_pair(
        &mut self,
        hal: &H,
        pair: &mut IoQueuePair<H>,
        vector: Option<u16>,
    ) -> Result<(), Error> {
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

        // linux: adapter_alloc_sq(): "Some drives have a bug that auto-enables
        // WRRU if MEDIUM isn't set. Since URGENT priority is zeroes, it makes
        // all queues URGENT."
        let priority = if self.cfg.quirks.contains(Quirks::MEDIUM_PRIO_SQ) {
            QueuePriority::Medium
        } else {
            QueuePriority::Urgent
        };
        let sq = CreateSq {
            qid,
            size: depth as u16,
            addr: pair.sq_bus_addr().0,
            cqid: qid,
            priority,
        };
        if let Err(e) = self.admin_checked(hal, sq.encode()).await {
            // linux: release_cq: adapter_delete_cq(dev, qid)
            let _ = self.admin_command(hal, DeleteQueue::cq(qid)).await;
            return Err(e);
        }
        pair.activate(vector);
        Ok(())
    }

    /// Delete the submission queue then the completion queue of `pair`
    /// (Linux `nvme_delete_io_queues()`: all SQs, then all CQs). The pair's
    /// ring state is reset; its memory can be reused or freed.
    pub async fn delete_io_queue_pair(
        &mut self,
        hal: &H,
        pair: &mut IoQueuePair<H>,
    ) -> Result<(), Error> {
        self.require_ready()?;
        let qid = pair.qid();
        let sq = self.admin_checked(hal, DeleteQueue::sq(qid)).await;
        let cq = self.admin_checked(hal, DeleteQueue::cq(qid)).await;
        pair.deactivate();
        pair.reset();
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

impl From<PrpError> for Invalid {
    fn from(e: PrpError) -> Self {
        match e {
            PrpError::ListTooSmall { need, have } => Invalid::BufferTooSmall { need, have },
            PrpError::ListMisaligned => Invalid::BufferMisaligned { align: 8 },
            PrpError::PageShift(s) => Invalid::PageShift(s),
            PrpError::Empty
            | PrpError::EmptySegment { .. }
            | PrpError::ListRequired
            | PrpError::SegmentNotPageAligned { .. } => Invalid::EmptyTransfer,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn for_pci_config_reads_the_id() {
        let pci = pure_sim::pci::ConfigBytes::new().with_id(PciId::new(0x8086, 0x0953));
        let cfg = Config::for_pci_config(&pci);
        assert_eq!(cfg, Config::for_pci(PciId::new(0x8086, 0x0953)));
        assert!(!cfg.quirks.is_empty(), "the Intel 750 row applies");
    }

    #[test]
    fn timeouts_match_linux_arithmetic() {
        // CAP.TO = 30 (15 s): (30 + 1) / 2 = 15 s
        assert_eq!(ready_timeout(30), Duration::from_secs(15));
        // CAP.TO = 1 (500 ms) rounds up to 1 s; TO = 0 gives 0 s (one check).
        assert_eq!(ready_timeout(1), Duration::from_secs(1));
        assert_eq!(ready_timeout(0), Duration::ZERO);
        assert_eq!(ready_timeout(255), Duration::from_secs(128));
        let t = Timeouts::LINUX;
        assert_eq!(t.shutdown(0), Duration::from_secs(5));
        assert_eq!(t.shutdown(1_000_000), Duration::from_secs(5));
        assert_eq!(t.shutdown(10_000_000), Duration::from_secs(10));
        assert_eq!(t.shutdown(u32::MAX), Duration::from_secs(60));
    }
}
