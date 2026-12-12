//! The control path: the IOC state machine, the doorbell handshake, the
//! message unit and diagnostic resets, IOC Facts / Port Facts / IOC Init,
//! the internal requests (configuration pages, event notification, port
//! enable, task management) and Linux's recovery ladder.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `mpt3sas_base_map_resources()` up to the first register write |
//! | [`Controller::make_ready`] | `mpt3sas_base_make_ioc_ready(SOFT_RESET)` |
//! | [`Controller::diag_reset`] | `_base_diag_reset()` with `mpt3sas_base_unlock_and_get_host_diagnostic()` |
//! | [`Controller::message_unit_reset`] | `_base_send_ioc_reset(MPI2_FUNCTION_IOC_MESSAGE_UNIT_RESET)` |
//! | [`Controller::handshake`] | `_base_handshake_req_reply_wait()` |
//! | [`Controller::ioc_facts`], [`Controller::port_facts`] | `_base_get_ioc_facts()` (with `_base_wait_for_iocstate()`), `_base_get_port_facts()` |
//! | [`Controller::geometry`] | `_base_allocate_memory_pools()`'s arithmetic |
//! | [`Controller::init`] | `_base_make_ioc_operational()` up to `mpt3sas_base_unmask_interrupts()`, with `_base_send_ioc_init()` |
//! | [`Controller::event_notification`] | `_base_event_notification()` |
//! | [`Controller::config_page`] and its wrappers | `_config_request()`, `mpt3sas_config_get_{ioc_pg8,sas_iounit_pg0,sas_device_pg0}()` |
//! | [`Controller::port_enable`] | `_base_send_port_enable()` |
//! | [`Controller::task_management`] | `mpt3sas_scsih_issue_tm()` + `scsih_tm_post_processing()` |
//! | [`Controller::recover`], [`next_escalation`] | `scsih_abort()` → `scsih_dev_reset()` → `scsih_target_reset()` → `scsih_host_reset()` |
//! | [`Controller::hard_reset`] | `mpt3sas_base_hard_reset_handler(FORCE_BIG_HAMMER)` |
//! | [`Controller::stop`] | `mpt3sas_base_free_resources()` |
//! | [`Controller::mask_interrupts`], [`Controller::unmask_interrupts`] | `mpt3sas_base_{mask,unmask}_interrupts()` |
//! | [`IrqHandle::take_irq`], [`Controller::on_irq`], [`Controller::health`] | `_base_interrupt()`, `_base_fault_reset_work()` |
//!
//! ## Requests and replies
//!
//! Before IOC Init the IOC takes messages only through the doorbell
//! handshake: [`handshake`](Controller::handshake) is the whole exchange
//! (one labelled wait per doorbell step). After it, internal requests go
//! through the [`MessageUnit`]'s slots as a sync pair
//! ([`MessageUnit::submit_message`], [`Completion::Reply`] out of
//! [`MessageUnit::completions`]); the `async fn`s here submit and reap
//! every reply queue until their reply comes, handing any other
//! completion (a SCSI IO, an event) to the caller's `done`.

use core::time::Duration;

use hw::bytes::DmaBytes;
use hw::time::{ms, s, us};
use hw::{
    Bound, Diag, DmaBuffer, Hal, Instant, Mmio, PciKey, Segment, Sleep, lifecycle, log, wait,
};
use mpi2::function;
use mpi2::ioc_init::{IOC_INIT_REPLY_BYTES, IOCINIT_CFGFLAGS_COREDUMP_ENABLE, IocInit};

use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::io::{Completion, MessageUnit, Reply, ScsiDone, Slot};
use crate::queue::{Choice, Geometry};
use crate::quirks::{self, Board, Quirks};
use crate::regs::{
    BOOT_DEVICE_SELECT_HCDW, DOORBELL, Doorbell, HCB_SIZE, HOST_DIAGNOSTIC, HOST_INTERRUPT_MASK,
    HOST_INTERRUPT_STATUS, HostDiagnostic, HostInterruptMask, HostInterruptStatus, IocState,
    MPI2_HCB_SIZE_HCB_ENABLE, MPI2_WRSEQ_FLUSH_KEY_VALUE, WRITE_SEQUENCE, WRITE_SEQUENCE_KEYS,
    doorbell_function,
};
use crate::wire::config::{
    ConfigReply, ConfigRequest, IocPage8, Page, PageHeader, SAS_DEVICE_PGAD_FORM_HANDLE,
    SasDevicePage0, action, page_matches,
};
use crate::wire::event::{EVENTMASK_WORDS, event_notification_request, port_enable_request};
use crate::wire::ioc::{self, IOC_FACTS_REPLY_BYTES, IocFacts, PORT_FACTS_REPLY_BYTES, PortFacts};
use crate::wire::scsi_io::{MSGFLAGS_LINK_RESET, Outcome, TaskMgmt, TaskMgmtReply, TaskType};
use crate::wire::{IocStatus, ReplyHeader};

/// Every bounded wait and fixed delay of the control path, with Linux's
/// values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// RESET to clear (`mpt3sas_base_make_ioc_ready()`: ten `ssleep(1)`).
    pub reset_to_ready: Bound,
    /// READY before IOC Facts (`_base_wait_for_iocstate(ioc, 10)`, a look
    /// every 1 ms).
    pub ioc_state: Bound,
    /// The IOC to take the handshake doorbell (`_base_spin_on_doorbell_int(ioc, 5)`,
    /// `udelay(500)`).
    pub handshake_start: Bound,
    /// The IOC to read each doorbell write (`_base_wait_for_doorbell_ack(ioc, 5)`).
    pub doorbell_ack: Bound,
    /// Every reply word after the first (`_base_wait_for_doorbell_int(ioc, 5)`).
    pub handshake_word: Bound,
    /// `MPI2_DOORBELL_USED` to clear after a reply (`_base_wait_for_doorbell_not_used(ioc, 5)`).
    pub doorbell_free: Bound,
    /// The IOC Facts and Port Facts replies (`timeout` 5).
    pub facts: Bound,
    /// The IOC Init reply (`timeout` 30).
    pub ioc_init: Bound,
    /// A message unit reset's doorbell ack (15 s).
    pub mur_ack: Bound,
    /// READY after a message unit reset (15 s).
    pub mur_ready: Bound,
    /// The diagnostic unlock sequence, rewritten every 100 ms, 20 tries.
    pub diag_unlock: Bound,
    /// After `RESET_ADAPTER`, before the first read
    /// (`MPI2_HARD_RESET_PCIE_FIRST_READ_DELAY_MICRO_SEC`).
    pub diag_first_read: Duration,
    /// `RESET_ADAPTER` to clear (300 s, every
    /// `MPI2_HARD_RESET_PCIE_SECOND_READ_DELAY_MICRO_SEC`).
    pub diag_reset: Bound,
    /// READY after a diagnostic reset (`_base_wait_on_iocstate(.., 20)`).
    pub diag_ready: Bound,
    /// COREDUMP to finish before a reset
    /// (`MPT3SAS_DEFAULT_COREDUMP_TIMEOUT_SECONDS`).
    pub coredump: Bound,
    /// A configuration page request (`MPT3_CONFIG_PAGE_DEFAULT_TIMEOUT`).
    pub config: Bound,
    /// Event notification (30 s).
    pub event_notification: Bound,
    /// Port enable: the IOC's discovery (300 s).
    pub port_enable: Bound,
    /// A task management request (`scsih_abort()` et al.: 30 s).
    pub task_mgmt: Bound,
    /// How often the caller should look at [`Controller::health`]
    /// (`FAULT_POLLING_INTERVAL`, 1 s).
    pub watchdog: Duration,
    /// The I/O deadline the caller applies before [`Controller::recover`]
    /// (the SCSI mid-layer's 30 s default). The data path never waits.
    pub io: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        reset_to_ready: Bound::new(s(10), s(1)),
        ioc_state: Bound::new(s(10), ms(1)),
        handshake_start: Bound::new(s(5), us(500)),
        doorbell_ack: Bound::new(s(5), ms(1)),
        handshake_word: Bound::new(s(5), ms(1)),
        doorbell_free: Bound::new(s(5), ms(1)),
        facts: Bound::new(s(5), ms(1)),
        ioc_init: Bound::new(s(30), ms(1)),
        mur_ack: Bound::new(s(15), ms(1)),
        mur_ready: Bound::new(s(15), ms(1)),
        diag_unlock: Bound::new(ms(2100), ms(100)),
        diag_first_read: ms(50),
        diag_reset: Bound::new(s(300), ms(256)),
        diag_ready: Bound::new(s(20), ms(1)),
        coredump: Bound::new(s(15), s(1)),
        config: Bound::new(s(15), ms(1)),
        event_notification: Bound::new(s(30), ms(1)),
        port_enable: Bound::new(s(300), ms(10)),
        task_mgmt: Bound::new(s(30), ms(1)),
        watchdog: s(1),
        io: s(30),
    };
}

/// Repeat counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// IOC Init attempts after the first, each after a diagnostic reset
    /// (`_base_make_ioc_operational()`: `mpt3sas_base_check_for_fault_and_issue_reset()`
    /// and once more).
    pub ioc_init: u8,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self { ioc_init: 1 };
}

/// Who climbs the error-handling ladder of [`Controller::recover`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recovery {
    /// `recover` climbs it as the SCSI mid-layer drives Linux: abort,
    /// LUN reset, target reset, host reset.
    Linux,
    /// `recover` returns the next [`Escalation`]; the caller performs it
    /// ([`Controller::task_management`], [`Controller::hard_reset`]).
    Manual,
}

/// A rung of the SCSI error-handling ladder.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Escalation {
    /// The stuck command is gone: done.
    Done,
    /// `scsih_abort()`: `MPI2_SCSITASKMGMT_TASKTYPE_ABORT_TASK`.
    AbortTask,
    /// `scsih_dev_reset()`: `LOGICAL_UNIT_RESET`.
    LogicalUnitReset,
    /// `scsih_target_reset()`: `TARGET_RESET`.
    TargetReset,
    /// `scsih_host_reset()`: a diagnostic reset and re-initialisation
    /// ([`Controller::hard_reset`]); every outstanding command fails with
    /// `DID_RESET`.
    HostReset,
    /// Nothing is left: the host reset failed.
    Offline,
}

impl core::fmt::Display for Escalation {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Done => "no recovery needed",
            Self::AbortTask => "abort task",
            Self::LogicalUnitReset => "logical unit reset",
            Self::TargetReset => "target reset",
            Self::HostReset => "host reset",
            Self::Offline => "host offline",
        })
    }
}

/// What the next rung is decided from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RecoveryState {
    /// The rung tried last and failed (`None`: nothing yet).
    pub last: Option<Escalation>,
    /// The IOC state.
    pub ioc: IocState,
    /// `MPI2_DOORBELL_USED` is set.
    pub doorbell_used: bool,
}

/// The SCSI error handler's ladder (`scsih_abort()` and successors): the
/// next rung after `last` failed. A faulted IOC, one in COREDUMP or with
/// its doorbell stuck in use goes straight to a host reset, as
/// `mpt3sas_scsih_issue_tm()` does before sending anything.
#[must_use]
pub const fn next_escalation(s: RecoveryState) -> Escalation {
    let hosed = matches!(s.ioc, IocState::Fault | IocState::Coredump) || s.doorbell_used;
    match s.last {
        Some(Escalation::HostReset | Escalation::Offline) => Escalation::Offline,
        _ if hosed => Escalation::HostReset,
        None | Some(Escalation::Done) => Escalation::AbortTask,
        Some(Escalation::AbortTask) => Escalation::LogicalUnitReset,
        Some(Escalation::LogicalUnitReset) => Escalation::TargetReset,
        Some(Escalation::TargetReset) => Escalation::HostReset,
    }
}

/// A command the caller has given up waiting for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stuck {
    /// Its SMID.
    pub smid: u16,
    /// Its target.
    pub dev_handle: u16,
    /// Its logical unit.
    pub lun: u64,
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The PCI identity.
    pub pci: PciKey,
    /// The `mpt3sas_pci_table[]` row.
    pub board: Board,
    /// The events to be told of (`ioc->event_masks`).
    pub event_masks: [u32; EVENTMASK_WORDS],
    /// Who climbs the recovery ladder.
    pub recovery: Recovery,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
    /// The repeat counts.
    pub retries: Retries,
}

impl Config {
    /// Linux's defaults for a PCI function: its table row, its event
    /// masks, the Linux ladder. `None` if Linux would not bind.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        quirks::board_for(key).map(|board| Self::for_board(key, board))
    }

    /// A configuration for an explicit board row.
    #[must_use]
    pub const fn for_board(pci: PciKey, board: Board) -> Self {
        Self {
            pci,
            board,
            event_masks: crate::wire::event::linux_event_masks(),
            recovery: Recovery::Linux,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
}

/// Where the controller is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; the hardware has only been read.
    New,
    /// The IOC is READY: it takes IOC Facts and IOC Init.
    Ready,
    /// IOC Init done, the queues handed over, reply interrupts unmasked.
    Initialized,
    /// Ports enabled: the IOC discovers and the data path runs.
    Running,
    /// Stopped (`mpt3sas_base_free_resources()`).
    Stopped,
    /// A reset failed or the device is gone.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Ready => Reset,
        Initialized => Configured,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// What the driver learnt from the IOC.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// IOC Facts, once read.
    pub facts: Option<IocFacts>,
    /// IOC Page 8, once read.
    pub ioc_page8: Option<IocPage8>,
    /// Diagnostic resets performed.
    pub diag_resets: u32,
}

/// The IOC's condition (`_base_fault_reset_work()`'s look).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Health {
    /// OPERATIONAL (or READY before IOC Init).
    Ok,
    /// `MPI2_IOC_STATE_FAULT`: Linux issues a hard reset.
    Fault {
        /// The fault code.
        code: u16,
    },
    /// `MPI2_IOC_STATE_COREDUMP`: Linux waits for it, then resets.
    Coredump {
        /// The fault code.
        code: u16,
    },
    /// Another state where OPERATIONAL is expected.
    Unexpected(IocState),
    /// The doorbell reads all ones.
    Gone,
}

/// An interrupt, as data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// `HostInterruptStatus` as read.
    pub status: HostInterruptStatus,
}

impl Irq {
    /// Reply descriptors were posted: scan the reply queues.
    #[inline]
    #[must_use]
    pub const fn reply(&self) -> bool {
        self.status
            .is_set(HostInterruptStatus::REPLY_DESCRIPTOR_INTERRUPT)
    }
    /// The status register read all ones.
    #[inline]
    #[must_use]
    pub const fn gone(&self) -> bool {
        self.status.is_all_ones()
    }
    /// Not this IOC's interrupt (`IRQ_NONE`).
    #[inline]
    #[must_use]
    pub const fn is_none(&self) -> bool {
        !self.reply() && !self.gone()
    }
}

/// The interrupt context's handle.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
}

impl<M: Mmio> IrqHandle<M> {
    /// Read `HostInterruptStatus`. The reply interrupt is acknowledged by
    /// the reply queue scan's `ReplyPostHostIndex` write, so nothing is
    /// written here. (With MSI-X the vector says which queue.)
    #[inline]
    pub fn take_irq(&self) -> Irq {
        Irq {
            status: self.regs.read(HOST_INTERRUPT_STATUS),
        }
    }
}

/// The IOC: registers, lifecycle and what it reported.
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    state: State,
    detected: Detected,
    epoch: Option<(u64, Instant)>,
}

impl<M: Mmio> Controller<M> {
    /// Attach. Reads the doorbell; writes nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        if cfg.board.quirks.contains(Quirks::MCPU_ENDPOINT) {
            return Err(Unsupported::McpuEndpoint.into());
        }
        let c = Self {
            regs,
            cfg,
            state: State::New,
            detected: Detected::default(),
            epoch: None,
        };
        if c.doorbell().is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(c)
    }

    /// The lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// What the IOC reported.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The register handle.
    #[must_use]
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// A clone of the register handle, for a [`MessageUnit`].
    #[must_use]
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }
    /// The interrupt context's handle.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
        }
    }

    fn fail<H: Diag + ?Sized>(&mut self, hal: &H, e: Error) -> Error {
        lifecycle::enter(hal, &mut self.state, State::Failed);
        e
    }

    fn require(&self, ok: bool) -> Result<()> {
        if ok {
            Ok(())
        } else {
            Err(Invalid::State { state: self.state }.into())
        }
    }

    fn aero(&self) -> bool {
        self.cfg.board.quirks.contains(Quirks::AERO)
    }

    /// The doorbell (`base_readl_ext_retry`: on Aero a zero read is
    /// retried up to 30 times).
    #[inline]
    #[must_use]
    pub fn doorbell(&self) -> Doorbell {
        let tries = if self.aero() { 30 } else { 1 };
        let mut v: Doorbell = self.regs.read(DOORBELL);
        for _ in 1..tries {
            if v.0 != 0 {
                break;
            }
            v = self.regs.read(DOORBELL);
        }
        v
    }

    /// `HostInterruptStatus` (`base_readl`: on Aero a zero read is retried
    /// up to three times).
    fn his(&self) -> HostInterruptStatus {
        let tries = if self.aero() { 3 } else { 1 };
        let mut v: HostInterruptStatus = self.regs.read(HOST_INTERRUPT_STATUS);
        for _ in 1..tries {
            if v.0 != 0 {
                break;
            }
            v = self.regs.read(HOST_INTERRUPT_STATUS);
        }
        v
    }

    /// The IOC state (`mpt3sas_base_get_iocstate(ioc, 1)`).
    #[inline]
    #[must_use]
    pub fn ioc_state(&self) -> IocState {
        self.doorbell().state()
    }

    /// The IOC's condition, for the caller's watchdog every
    /// [`Timeouts::watchdog`].
    #[must_use]
    pub fn health(&self) -> Health {
        let d = self.doorbell();
        if d.is_all_ones() {
            return Health::Gone;
        }
        match d.state() {
            IocState::Operational => Health::Ok,
            IocState::Ready if self.state != State::Running => Health::Ok,
            IocState::Fault => Health::Fault {
                code: d.fault_code(),
            },
            IocState::Coredump => Health::Coredump {
                code: d.fault_code(),
            },
            s => Health::Unexpected(s),
        }
    }

    /// Apply an [`Irq`]: the reply queues are the data path's; this
    /// looks at the IOC's condition.
    #[must_use]
    pub fn on_irq(&self, irq: Irq) -> Health {
        if irq.gone() {
            return Health::Gone;
        }
        self.health()
    }

    // ----------------------------------------------------------------------
    // Interrupt control
    // ----------------------------------------------------------------------

    /// `mpt3sas_base_mask_interrupts()`: doorbell, reply and reset
    /// interrupts masked.
    pub fn mask_interrupts(&mut self) {
        let m: HostInterruptMask = self.regs.read(HOST_INTERRUPT_MASK);
        let m = m
            .with(HostInterruptMask::DIM, 1)
            .with(HostInterruptMask::RIM, 1)
            .with(HostInterruptMask::RESET_IRQ_MASK, 1);
        self.regs.write(HOST_INTERRUPT_MASK, m);
        let _flush: HostInterruptMask = self.regs.read(HOST_INTERRUPT_MASK);
    }

    /// `mpt3sas_base_unmask_interrupts()`: the reply interrupt only.
    pub fn unmask_interrupts(&mut self) {
        let m: HostInterruptMask = self.regs.read(HOST_INTERRUPT_MASK);
        self.regs
            .write(HOST_INTERRUPT_MASK, m.without(HostInterruptMask::RIM));
    }

    // ----------------------------------------------------------------------
    // The IOC state machine
    // ----------------------------------------------------------------------

    fn fault_of(d: Doorbell) -> Option<Error> {
        match d.state() {
            IocState::Fault => Some(
                Fault::Ioc {
                    code: d.fault_code(),
                }
                .into(),
            ),
            IocState::Coredump => Some(
                Fault::Coredump {
                    code: d.fault_code(),
                }
                .into(),
            ),
            _ => None,
        }
    }

    /// `_base_wait_on_iocstate(READY)`: READY within `bound`; a FAULT or
    /// COREDUMP after the first look ends the wait.
    async fn wait_ready<H: Sleep + Diag + ?Sized>(&self, hal: &H, bound: Bound) -> Result<()> {
        let mut looks = 0u32;
        wait::until(hal, Wait::IocReady, bound, || {
            let d = self.doorbell();
            if d.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            if d.state() == IocState::Ready {
                return Some(Ok(()));
            }
            looks += 1;
            if looks > 1
                && let Some(e) = Self::fault_of(d)
            {
                return Some(Err(e));
            }
            None
        })
        .await?
    }

    /// `mpt3sas_base_make_ioc_ready(SOFT_RESET)`: bring the IOC to READY.
    /// RESET is waited out; READY is done; a doorbell in use, a FAULT or
    /// a COREDUMP (once it finishes) take a diagnostic reset; OPERATIONAL
    /// takes a message unit reset when the IOC allows one, else (or if it
    /// fails) a diagnostic reset.
    pub async fn make_ready<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let r = self.make_ready_inner(hal).await;
        match r {
            Ok(()) => {
                lifecycle::enter(hal, &mut self.state, State::Ready);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn make_ready_inner<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        let mut d = self.doorbell();
        if d.is_all_ones() {
            return Err(Error::Gone);
        }
        if d.state() == IocState::Reset {
            d = wait::until(hal, Wait::ResetToReady, t.reset_to_ready, || {
                let d = self.doorbell();
                (d.state() != IocState::Reset).then_some(d)
            })
            .await?;
            if d.is_all_ones() {
                return Err(Error::Gone);
            }
        }
        if d.state() == IocState::Ready {
            return Ok(());
        }
        if d.used() {
            log!(hal, Info, "unexpected doorbell active");
            return self.diag_reset(hal).await;
        }
        match d.state() {
            IocState::Fault => {
                log!(hal, Warn, "IOC fault {:#06x}", d.fault_code());
                self.diag_reset(hal).await
            }
            IocState::Coredump => {
                log!(hal, Warn, "IOC coredump {:#06x}", d.fault_code());
                // linux: mpt3sas_base_wait_for_coredump_completion()
                hw::ignore(
                    hal,
                    Wait::Coredump,
                    wait::until(hal, Wait::Coredump, t.coredump, || {
                        (self.ioc_state() != IocState::Coredump).then_some(())
                    })
                    .await,
                );
                self.diag_reset(hal).await
            }
            IocState::Operational => match self.message_unit_reset(hal).await {
                Ok(()) => Ok(()),
                Err(Error::Gone) => Err(Error::Gone),
                Err(e) => {
                    log!(hal, Info, "message unit reset: {e}");
                    self.diag_reset(hal).await
                }
            },
            _ => self.diag_reset(hal).await,
        }
    }

    /// `_base_send_ioc_reset(MPI2_FUNCTION_IOC_MESSAGE_UNIT_RESET)`: only
    /// when IOC Facts advertise `EVENT_REPLAY`.
    pub async fn message_unit_reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let replay = self
            .detected
            .facts
            .is_some_and(|f| f.has(ioc::capability::EVENT_REPLAY));
        if !replay {
            return Err(Unsupported::MessageUnitReset.into());
        }
        log!(hal, Info, "sending message unit reset");
        self.regs.write32(
            DOORBELL.offset,
            doorbell_function(function::IOC_MESSAGE_UNIT_RESET, 0),
        );
        self.wait_doorbell_ack(hal, self.cfg.timeouts.mur_ack)
            .await?;
        self.wait_ready(hal, self.cfg.timeouts.mur_ready).await
    }

    /// `_base_diag_reset()`: unlock the diagnostic register, reset the
    /// adapter, wait out `RESET_ADAPTER`, restart from the HCB if that is
    /// where the firmware is, release the IOC, lock the register, and wait
    /// for READY. Everything the IOC knew of host memory is gone.
    pub async fn diag_reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        log!(hal, Warn, "sending diag reset");
        let t = self.cfg.timeouts;
        let regs = &self.regs;
        let diag = wait::until(hal, Wait::DiagUnlock, t.diag_unlock, || {
            let d: HostDiagnostic = regs.read(HOST_DIAGNOSTIC);
            if d.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            if d.is_set(HostDiagnostic::DIAG_WRITE_ENABLE) {
                return Some(Ok(d));
            }
            for k in WRITE_SEQUENCE_KEYS {
                regs.write(WRITE_SEQUENCE, k);
            }
            None
        })
        .await??;
        let hcb_size: u32 = self.regs.read(HCB_SIZE);
        self.regs
            .write(HOST_DIAGNOSTIC, diag.with(HostDiagnostic::RESET_ADAPTER, 1));
        hal.sleep(t.diag_first_read).await;
        let mut diag = wait::bit(
            hal,
            Wait::DiagReset,
            &self.regs,
            HOST_DIAGNOSTIC,
            HostDiagnostic::RESET_ADAPTER,
            false,
            t.diag_reset,
        )
        .await?;
        if diag.is_set(HostDiagnostic::HCB_MODE) {
            // linux: restart the adapter assuming the HCB address points to good F/W
            diag = diag.with(HostDiagnostic::BOOT_DEVICE_SELECT, BOOT_DEVICE_SELECT_HCDW);
            self.regs.write(HOST_DIAGNOSTIC, diag);
            self.regs
                .write(HCB_SIZE, hcb_size | MPI2_HCB_SIZE_HCB_ENABLE);
        }
        self.regs.write(
            HOST_DIAGNOSTIC,
            diag.without(HostDiagnostic::HOLD_IOC_RESET),
        );
        // linux: mpt3sas_base_lock_host_diagnostic()
        self.regs.write(WRITE_SEQUENCE, MPI2_WRSEQ_FLUSH_KEY_VALUE);
        self.detected.diag_resets += 1;
        self.wait_ready(hal, t.diag_ready).await?;
        log!(hal, Info, "diag reset: success");
        Ok(())
    }

    // ----------------------------------------------------------------------
    // The doorbell handshake
    // ----------------------------------------------------------------------

    /// `MPI2_HIS_IOC2SYS_DB_STATUS` set within `bound`.
    async fn wait_db_int<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        what: Wait,
        bound: Bound,
    ) -> Result<()> {
        wait::until(hal, what, bound, || {
            let h = self.his();
            if h.is_all_ones() {
                Some(Err(Error::Gone))
            } else if h.is_set(HostInterruptStatus::IOC2SYS_DB_STATUS) {
                Some(Ok(()))
            } else {
                None
            }
        })
        .await?
    }

    /// `_base_wait_for_doorbell_ack()`: `SYS2IOC_DB_STATUS` clear; a FAULT
    /// or COREDUMP the IOC reports meanwhile ends it.
    async fn wait_doorbell_ack<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        bound: Bound,
    ) -> Result<()> {
        wait::until(hal, Wait::DoorbellAck, bound, || {
            let h = self.his();
            if h.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            if !h.is_set(HostInterruptStatus::SYS2IOC_DB_STATUS) {
                return Some(Ok(()));
            }
            if h.is_set(HostInterruptStatus::IOC2SYS_DB_STATUS) {
                let d = self.doorbell();
                if d.is_all_ones() {
                    return Some(Err(Error::Gone));
                }
                if let Some(e) = Self::fault_of(d) {
                    return Some(Err(e));
                }
            }
            None
        })
        .await?
    }

    fn clear_db_int(&self) {
        self.regs
            .write(HOST_INTERRUPT_STATUS, HostInterruptStatus(0));
    }

    fn reply_word(&self) -> Result<u16> {
        let d = self.doorbell();
        if d.is_all_ones() {
            Err(Error::Gone)
        } else {
            Ok(d.data())
        }
    }

    /// `_base_handshake_req_reply_wait()`: send `request` (whole dwords)
    /// through the doorbell and read the reply, 16 bits at a time, into
    /// `reply`; returns the reply's length in bytes (`MsgLength * 4`,
    /// which may exceed `reply.len()`: the excess is read and dropped).
    /// The first reply word may take `reply_bound` (the request's own
    /// timeout). A doorbell already in use is [`Fault::DoorbellInUse`]
    /// (Linux issues a diagnostic reset; [`make_ready`](Self::make_ready)
    /// does).
    pub async fn handshake<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        request: &[u8],
        reply: &mut [u8],
        reply_bound: Bound,
    ) -> Result<usize> {
        let t = self.cfg.timeouts;
        let function = request.get(3).copied().unwrap_or(0);
        let dwords = request.len() / 4;
        if !request.len().is_multiple_of(4) || dwords > 0xff {
            return Err(Invalid::BufferTooSmall {
                need: dwords.min(0xff) * 4,
                have: request.len(),
            }
            .into());
        }
        let d = self.doorbell();
        if d.is_all_ones() {
            return Err(Error::Gone);
        }
        if d.used() {
            log!(hal, Error, "doorbell is in use");
            return Err(Fault::DoorbellInUse.into());
        }
        // linux: clear pending doorbell interrupts from previous state changes
        if self.his().is_set(HostInterruptStatus::IOC2SYS_DB_STATUS) {
            self.clear_db_int();
        }
        // The message may name host memory just written (IOC Init): the
        // doorbell write is what publishes it (`writel()`).
        hal.fence(hw::Fence::DmaWrite);
        self.regs.write32(
            DOORBELL.offset,
            doorbell_function(function::HANDSHAKE, dwords as u8),
        );
        self.wait_db_int(hal, Wait::HandshakeStart, t.handshake_start)
            .await?;
        self.clear_db_int();
        self.wait_doorbell_ack(hal, t.doorbell_ack).await?;
        for w in request.as_chunks::<4>().0 {
            self.regs.write32(DOORBELL.offset, u32::from_le_bytes(*w));
            self.wait_doorbell_ack(hal, t.doorbell_ack).await?;
        }
        self.wait_db_int(hal, Wait::HandshakeReply { function }, reply_bound)
            .await?;
        let mut put = |i: usize, w: u16| {
            if 2 * i + 2 <= reply.len() {
                reply[2 * i..2 * i + 2].copy_from_slice(&w.to_le_bytes());
            }
        };
        put(0, self.reply_word()?);
        self.clear_db_int();
        self.wait_db_int(hal, Wait::HandshakeWord, t.handshake_word)
            .await?;
        let w1 = self.reply_word()?;
        put(1, w1);
        self.clear_db_int();
        // linux: default_reply->MsgLength (bits 16..24 of the first dword)
        let words = usize::from((w1 & 0xff) as u8) * 2;
        for i in 2..words {
            self.wait_db_int(hal, Wait::HandshakeWord, t.handshake_word)
                .await?;
            put(i, self.reply_word()?);
            self.clear_db_int();
        }
        // linux: the last interrupt and DOORBELL_USED clearing are only logged.
        let end = self
            .wait_db_int(hal, Wait::HandshakeEnd, t.handshake_word)
            .await;
        if matches!(end, Err(Error::Gone)) {
            return Err(Error::Gone);
        }
        hw::ignore(hal, Wait::HandshakeEnd, end);
        let free = wait::until(hal, Wait::DoorbellFree, t.doorbell_free, || {
            let d = self.doorbell();
            (d.is_all_ones() || !d.used()).then_some(d)
        })
        .await;
        if matches!(free, Ok(d) if d.is_all_ones()) {
            return Err(Error::Gone);
        }
        hw::ignore(hal, Wait::DoorbellFree, free);
        self.clear_db_int();
        Ok(words * 2)
    }

    /// [`handshake`](Self::handshake), and when the doorbell is already in
    /// use a diagnostic reset and one more try
    /// (`_base_handshake_req_reply_wait()`'s `doorbell_diag_reset`; Linux
    /// returns the reset's result with no reply, this driver asks again).
    async fn handshake_or_reset<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        request: &[u8],
        reply: &mut [u8],
        reply_bound: Bound,
    ) -> Result<usize> {
        match self.handshake(hal, request, reply, reply_bound).await {
            Err(Error::Device(Fault::DoorbellInUse)) => {
                self.diag_reset(hal).await?;
                self.handshake(hal, request, reply, reply_bound).await
            }
            r => r,
        }
    }

    /// `_base_wait_for_iocstate()`: READY or OPERATIONAL, else a
    /// diagnostic reset (doorbell in use, FAULT) or a wait for READY.
    async fn wait_for_iocstate<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let d = self.doorbell();
        if d.is_all_ones() {
            return Err(Error::Gone);
        }
        match d.state() {
            IocState::Ready | IocState::Operational => Ok(()),
            _ if d.used() => self.diag_reset(hal).await,
            IocState::Fault => self.diag_reset(hal).await,
            IocState::Coredump => Err(Fault::Coredump {
                code: d.fault_code(),
            }
            .into()),
            _ => self.wait_ready(hal, self.cfg.timeouts.ioc_state).await,
        }
    }

    /// `_base_get_ioc_facts()`: IOC Facts through the handshake, kept in
    /// [`Detected::facts`]. An IOC that is not MPI 2.x is
    /// [`Unsupported::MsgVersion`].
    pub async fn ioc_facts<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<IocFacts> {
        match self.ioc_facts_inner(hal).await {
            Ok(f) => Ok(f),
            Err(e @ Error::Unsupported(_)) => Err(e),
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn ioc_facts_inner<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<IocFacts> {
        self.wait_for_iocstate(hal).await?;
        let mut b = [0u8; IOC_FACTS_REPLY_BYTES];
        let req = ioc::ioc_facts_request();
        self.handshake_or_reset(hal, &req, &mut b, self.cfg.timeouts.facts)
            .await?;
        let f = IocFacts::parse(&b[..]);
        if f.mpi_major() != 2 {
            return Err(Unsupported::MsgVersion {
                version: f.msg_version,
            }
            .into());
        }
        if !f.ioc_status.is_success() {
            return Err(Fault::Request {
                function: function::IOC_FACTS,
                status: f.ioc_status,
                log_info: 0,
            }
            .into());
        }
        log!(
            hal,
            Info,
            "MPI {:#06x}, request credit {}, frames {}/{} bytes, {} MSI-X, fw {:#010x}",
            f.msg_version,
            f.request_credit,
            f.request_bytes(),
            f.reply_bytes(),
            f.max_msix_vectors,
            f.fw_version
        );
        self.detected.facts = Some(f);
        if self.state == State::New {
            lifecycle::enter(hal, &mut self.state, State::Ready);
        }
        Ok(f)
    }

    /// `_base_get_port_facts()`.
    pub async fn port_facts<H: Hal + ?Sized>(&mut self, hal: &H, port: u8) -> Result<PortFacts> {
        let mut b = [0u8; PORT_FACTS_REPLY_BYTES];
        let req = ioc::port_facts_request(port);
        self.handshake_or_reset(hal, &req, &mut b, self.cfg.timeouts.facts)
            .await?;
        Ok(PortFacts::parse(&b[..]))
    }

    /// The message unit geometry for `choice`, from IOC Facts.
    pub fn geometry(&self, choice: Choice) -> Result<Geometry> {
        let f = self.detected.facts.ok_or(Invalid::NoFacts)?;
        Geometry::new(&f, &self.cfg.board, choice).map_err(|e| Invalid::Geometry(e).into())
    }

    // ----------------------------------------------------------------------
    // IOC Init
    // ----------------------------------------------------------------------

    fn timestamp<H: Sleep + ?Sized>(&self, hal: &H) -> u64 {
        match self.epoch {
            Some((ms0, at)) => ms0 + (hal.now() - at).as_millis() as u64,
            None => 0,
        }
    }

    /// `_base_make_ioc_operational()` up to the interrupts: prepare `mu`'s
    /// queues, send IOC Init (with `epoch_ms`, the host's time in
    /// milliseconds since 1970), hand the queues over and unmask the reply
    /// interrupt. A failure is retried after a diagnostic reset
    /// [`Retries::ioc_init`] times.
    pub async fn init<H: Hal + ?Sized, MM: Mmio, D: DmaBuffer>(
        &mut self,
        hal: &H,
        mu: &mut MessageUnit<MM, D>,
        epoch_ms: u64,
    ) -> Result<()> {
        self.require(matches!(self.state, State::Ready) && self.detected.facts.is_some())?;
        self.epoch = Some((epoch_ms, hal.now()));
        let mut attempt = 0u8;
        loop {
            match self.send_ioc_init(hal, mu).await {
                Ok(()) => break,
                Err(Error::Gone) => return Err(self.fail(hal, Error::Gone)),
                Err(e) if attempt < self.cfg.retries.ioc_init => {
                    log!(hal, Warn, "IOC init failed ({e}), resetting");
                    attempt += 1;
                    if let Err(e) = self.diag_reset(hal).await {
                        return Err(self.fail(hal, e));
                    }
                }
                Err(e) => return Err(self.fail(hal, e)),
            }
        }
        mu.publish(hal);
        self.unmask_interrupts();
        lifecycle::enter(hal, &mut self.state, State::Initialized);
        Ok(())
    }

    /// `_base_send_ioc_init()`.
    async fn send_ioc_init<H: Hal + ?Sized, MM: Mmio, D: DmaBuffer>(
        &mut self,
        hal: &H,
        mu: &mut MessageUnit<MM, D>,
    ) -> Result<()> {
        let a = mu.reset();
        let g = *mu.geometry();
        let req = IocInit {
            msg_flags: 0,
            msg_version: g.version.msg_version(),
            header_version: ioc::MPI2_HEADER_VERSION,
            configuration_flags: IOCINIT_CFGFLAGS_COREDUMP_ENABLE,
            host_page_size: ioc::HOST_PAGE_SIZE_4K,
            host_msix_vectors: g.msix_vectors,
            system_request_frame_size: (g.request_bytes / 4) as u16,
            reply_descriptor_post_queue_depth: g.reply_post_depth,
            reply_free_queue_depth: g.reply_free_depth,
            sense_buffer_address_high: a.sense_high,
            system_reply_address_high: a.reply_high,
            system_request_frame_base_address: a.request_frames,
            reply_descriptor_post_queue_address: a.reply_post_queues,
            reply_free_queue_address: a.reply_free_queue,
            time_stamp: self.timestamp(hal),
        }
        .to_bytes();
        let mut b = [0u8; IOC_INIT_REPLY_BYTES];
        self.handshake_or_reset(hal, &req, &mut b, self.cfg.timeouts.ioc_init)
            .await?;
        let h = ReplyHeader::parse(&b[..]);
        if !h.ioc_status.is_success() || h.log_info != 0 {
            log!(hal, Error, "IOC init failed: {}", h.ioc_status);
            return Err(Fault::Request {
                function: function::IOC_INIT,
                status: h.ioc_status,
                log_info: h.log_info,
            }
            .into());
        }
        Ok(())
    }

    // ----------------------------------------------------------------------
    // Internal requests through the message unit
    // ----------------------------------------------------------------------

    /// Post `msg` on `slot` and reap every reply queue until its reply
    /// comes (other completions go to `done`), within `bound`; an IOC that
    /// faults or vanishes meanwhile ends the wait. A timeout frees the
    /// slot (a late reply is dropped).
    async fn exchange<H: Hal + ?Sized, MM: Mmio, D: DmaBuffer>(
        &self,
        hal: &H,
        mu: &mut MessageUnit<MM, D>,
        slot: Slot,
        msg: &[u8],
        bound: Bound,
        done: &mut impl FnMut(Completion),
    ) -> Result<Reply> {
        let function = msg.get(3).copied().unwrap_or(0);
        let smid = mu.submit_message(hal, slot, msg)?;
        let r = wait::until(hal, Wait::Reply { function }, bound, || {
            let d = self.doorbell();
            if d.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            if let Some(e) = Self::fault_of(d) {
                return Some(Err(e));
            }
            let mut got = None;
            for q in 0..mu.geometry().reply_queues() {
                for c in mu.completions(hal, q) {
                    match c {
                        Completion::Reply(r) if r.smid == smid => got = Some(r),
                        c => done(c),
                    }
                }
            }
            got.map(Ok)
        })
        .await;
        match r {
            Ok(Ok(rep)) => Ok(rep),
            Ok(Err(e)) => {
                mu.cancel(slot);
                Err(e)
            }
            Err(w) => {
                mu.cancel(slot);
                Err(w.into())
            }
        }
    }

    fn require_up(&self) -> Result<()> {
        self.require(matches!(self.state, State::Initialized | State::Running))
    }

    /// `_base_event_notification()`: tell the IOC which events to send
    /// ([`Config::event_masks`]).
    pub async fn event_notification<H: Hal + ?Sized, MM: Mmio, D: DmaBuffer>(
        &mut self,
        hal: &H,
        mu: &mut MessageUnit<MM, D>,
        mut done: impl FnMut(Completion),
    ) -> Result<()> {
        self.require_up()?;
        let req = event_notification_request(&self.cfg.event_masks);
        self.exchange(
            hal,
            mu,
            Slot::Control,
            &req,
            self.cfg.timeouts.event_notification,
            &mut done,
        )
        .await?;
        Ok(())
    }

    /// `_config_request()` for `page` at `address`: the `PAGE_HEADER`
    /// request, then `PAGE_READ_CURRENT` into `buf`. Returns the page's
    /// header (its length says how much of `buf` is the page).
    pub async fn config_page<H: Hal + ?Sized, MM: Mmio, D: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        mu: &mut MessageUnit<MM, D>,
        page: Page,
        address: u32,
        buf: &mut B,
        mut done: impl FnMut(Completion),
    ) -> Result<PageHeader> {
        self.require_up()?;
        let t = self.cfg.timeouts.config;
        let ask = ConfigRequest {
            action: action::PAGE_HEADER,
            header: PageHeader::of(page),
            page_address: address,
            buffer: None,
        };
        let rep = self
            .exchange(hal, mu, Slot::Control, &ask.to_bytes(), t, &mut done)
            .await?;
        let r = Self::config_reply(&rep, page)?;
        let n = r.header.page_bytes();
        if buf.len() < n {
            return Err(Invalid::BufferTooSmall {
                need: n,
                have: buf.len(),
            }
            .into());
        }
        buf.zero(0, n);
        buf.sync_for_device(0, n);
        let read = ConfigRequest {
            action: action::PAGE_READ_CURRENT,
            header: r.header,
            page_address: address,
            buffer: Some(Segment::new(buf.bus_addr(), n as u32)),
        };
        let rep = self
            .exchange(hal, mu, Slot::Control, &read.to_bytes(), t, &mut done)
            .await?;
        Self::config_reply(&rep, page)?;
        buf.sync_for_cpu(0, n);
        if !page_matches(&DmaBytes(&*buf), page) {
            return Err(Fault::ConfigMismatch.into());
        }
        Ok(r.header)
    }

    fn config_reply(rep: &Reply, page: Page) -> Result<ConfigReply> {
        let r = ConfigReply::parse(rep.frame());
        if !r.ioc_status.is_success() {
            return Err(Fault::Request {
                function: function::CONFIG,
                status: r.ioc_status,
                log_info: r.log_info,
            }
            .into());
        }
        if !r.matches(page) {
            return Err(Fault::ConfigMismatch.into());
        }
        Ok(r)
    }

    /// `mpt3sas_config_get_ioc_pg8()`, kept in [`Detected::ioc_page8`].
    pub async fn ioc_page8<H: Hal + ?Sized, MM: Mmio, D: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        mu: &mut MessageUnit<MM, D>,
        buf: &mut B,
        done: impl FnMut(Completion),
    ) -> Result<IocPage8> {
        self.config_page(hal, mu, Page::Ioc8, 0, buf, done).await?;
        let p = IocPage8::parse(&DmaBytes(&*buf));
        self.detected.ioc_page8 = Some(p);
        Ok(p)
    }

    /// `mpt3sas_config_get_sas_iounit_pg0()`: the page is in `buf` (read
    /// its phys with [`crate::wire::config::SasIoUnit0Phy::parse`]);
    /// returns `NumPhys`.
    pub async fn sas_iounit_page0<H: Hal + ?Sized, MM: Mmio, D: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        mu: &mut MessageUnit<MM, D>,
        buf: &mut B,
        done: impl FnMut(Completion),
    ) -> Result<u8> {
        self.config_page(hal, mu, Page::SasIoUnit0, 0, buf, done)
            .await?;
        Ok(crate::wire::config::SasIoUnit0Phy::num_phys(&DmaBytes(
            &*buf,
        )))
    }

    /// `mpt3sas_config_get_sas_device_pg0(MPI2_SAS_DEVICE_PGAD_FORM_HANDLE)`.
    pub async fn sas_device_page0<H: Hal + ?Sized, MM: Mmio, D: DmaBuffer, B: DmaBuffer>(
        &mut self,
        hal: &H,
        mu: &mut MessageUnit<MM, D>,
        handle: u16,
        buf: &mut B,
        done: impl FnMut(Completion),
    ) -> Result<SasDevicePage0> {
        self.config_page(
            hal,
            mu,
            Page::SasDevice0,
            SAS_DEVICE_PGAD_FORM_HANDLE | u32::from(handle),
            buf,
            done,
        )
        .await?;
        Ok(SasDevicePage0::parse(&DmaBytes(&*buf)))
    }

    /// `_base_send_port_enable()`: the IOC discovers its ports (events
    /// arrive meanwhile, through `done`) and answers when done.
    pub async fn port_enable<H: Hal + ?Sized, MM: Mmio, D: DmaBuffer>(
        &mut self,
        hal: &H,
        mu: &mut MessageUnit<MM, D>,
        mut done: impl FnMut(Completion),
    ) -> Result<()> {
        self.require_up()?;
        log!(hal, Info, "sending port enable");
        let rep = self
            .exchange(
                hal,
                mu,
                Slot::Control,
                &port_enable_request(),
                self.cfg.timeouts.port_enable,
                &mut done,
            )
            .await?;
        let h = rep.header();
        if !h.ioc_status.is_success() {
            return Err(Fault::Request {
                function: function::PORT_ENABLE,
                status: h.ioc_status,
                log_info: h.log_info,
            }
            .into());
        }
        lifecycle::enter(hal, &mut self.state, State::Running);
        Ok(())
    }

    /// `mpt3sas_scsih_issue_tm()`: post a task management request and
    /// wait [`Timeouts::task_mgmt`] for its reply; then reap every reply
    /// queue once more for completions the reply overtook
    /// (`scsih_tm_post_processing()`).
    pub async fn task_management<H: Hal + ?Sized, MM: Mmio, D: DmaBuffer>(
        &mut self,
        hal: &H,
        mu: &mut MessageUnit<MM, D>,
        tm: TaskMgmt,
        mut done: impl FnMut(Completion),
    ) -> Result<TaskMgmtReply> {
        self.require_up()?;
        let rep = self
            .exchange(
                hal,
                mu,
                Slot::Task,
                &tm.to_bytes(),
                self.cfg.timeouts.task_mgmt,
                &mut done,
            )
            .await?;
        for q in 0..mu.geometry().reply_queues() {
            for c in mu.completions(hal, q) {
                done(c);
            }
        }
        Ok(TaskMgmtReply::parse(rep.frame()))
    }

    // ----------------------------------------------------------------------
    // Recovery
    // ----------------------------------------------------------------------

    /// The state [`next_escalation`] decides from.
    #[must_use]
    pub fn recovery_state(&self, last: Option<Escalation>) -> RecoveryState {
        let d = self.doorbell();
        RecoveryState {
            last,
            ioc: d.state(),
            doorbell_used: d.used(),
        }
    }

    /// The SCSI error handler for a command that timed out: abort it,
    /// then reset its logical unit, its target, and the host, until it is
    /// no longer outstanding. With [`Recovery::Linux`] it performs each
    /// rung and returns the one that worked; with [`Recovery::Manual`] it
    /// returns the next rung without taking it. Completions found on the
    /// way (the aborted command's among them) go to `done`.
    pub async fn recover<H: Hal + ?Sized, MM: Mmio, D: DmaBuffer>(
        &mut self,
        hal: &H,
        mu: &mut MessageUnit<MM, D>,
        cmd: Stuck,
        mut done: impl FnMut(Completion),
    ) -> Result<Escalation> {
        let mut last = None;
        loop {
            if !mu.is_outstanding(cmd.smid) {
                return Ok(Escalation::Done);
            }
            if self.doorbell().is_all_ones() {
                return Err(self.fail(hal, Error::Gone));
            }
            let step = next_escalation(self.recovery_state(last));
            if self.cfg.recovery == Recovery::Manual {
                return Ok(step);
            }
            log!(hal, Warn, "smid {}: {step}", cmd.smid);
            let task = |task_type, task_mid| TaskMgmt {
                dev_handle: cmd.dev_handle,
                task_type,
                lun: cmd.lun,
                task_mid,
                tr_method: MSGFLAGS_LINK_RESET,
            };
            let tm = match step {
                Escalation::Done => return Ok(Escalation::Done),
                Escalation::AbortTask => Some(task(TaskType::AbortTask, cmd.smid)),
                Escalation::LogicalUnitReset => Some(task(TaskType::LogicalUnitReset, 0)),
                Escalation::TargetReset => Some(task(TaskType::TargetReset, 0)),
                Escalation::HostReset => None,
                Escalation::Offline => return Err(Fault::Stopped.into()),
            };
            let Some(tm) = tm else {
                return match self.hard_reset(hal, mu, &mut done).await {
                    Ok(_) => Ok(Escalation::HostReset),
                    Err(e) => Err(e),
                };
            };
            match self.task_management(hal, mu, tm, &mut done).await {
                Ok(r) => {
                    let cleared = match step {
                        Escalation::AbortTask => !mu.is_outstanding(cmd.smid),
                        Escalation::LogicalUnitReset => {
                            mu.outstanding_for(cmd.dev_handle, Some(cmd.lun)) == 0
                        }
                        _ => mu.outstanding_for(cmd.dev_handle, None) == 0,
                    };
                    if cleared {
                        return Ok(step);
                    }
                    if !r.succeeded() {
                        log!(
                            hal,
                            Warn,
                            "{step} failed: response {:#04x}, {}",
                            r.response_code,
                            r.ioc_status
                        );
                    }
                    last = Some(step);
                }
                Err(Error::Gone) => return Err(self.fail(hal, Error::Gone)),
                Err(e) => {
                    // linux: a task management timeout issues a hard reset.
                    log!(hal, Warn, "{step}: {e}");
                    last = Some(Escalation::TargetReset);
                }
            }
        }
    }

    /// `mpt3sas_base_hard_reset_handler(FORCE_BIG_HAMMER)`: mask
    /// interrupts, diagnostic reset, fail every outstanding SCSI IO with
    /// `DID_RESET` (through `done`, as `_scsih_flush_running_cmds()`), read
    /// IOC Facts again (they must still fit the unit), IOC Init, event
    /// notification, port enable. Returns the tags failed.
    pub async fn hard_reset<H: Hal + ?Sized, MM: Mmio, D: DmaBuffer>(
        &mut self,
        hal: &H,
        mu: &mut MessageUnit<MM, D>,
        mut done: impl FnMut(Completion),
    ) -> Result<u64> {
        log!(hal, Warn, "hard reset");
        let r = self.hard_reset_inner(hal, mu, &mut done).await;
        match r {
            Ok(t) => Ok(t),
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn hard_reset_inner<H: Hal + ?Sized, MM: Mmio, D: DmaBuffer>(
        &mut self,
        hal: &H,
        mu: &mut MessageUnit<MM, D>,
        done: &mut impl FnMut(Completion),
    ) -> Result<u64> {
        self.mask_interrupts();
        self.diag_reset(hal).await?;
        lifecycle::enter(hal, &mut self.state, State::Ready);
        let failed = mu.abandon();
        let mut m = failed;
        while m != 0 {
            let t = m.trailing_zeros();
            m &= m - 1;
            done(Completion::Scsi(ScsiDone {
                smid: t as u16 + 1,
                outcome: Outcome::Reset,
                residual: 0,
                sense_len: 0,
                ioc_status: IocStatus::SCSI_IOC_TERMINATED,
                log_info: 0,
            }));
        }
        let facts = self.ioc_facts_inner(hal).await?;
        let g = mu.geometry();
        let choice = Choice {
            slots: g.slots,
            msix_vectors: g.msix_vectors,
            chains: g.sgl.chains as u8,
        };
        // linux: _base_check_ioc_facts_changes()
        if Geometry::new(&facts, &self.cfg.board, choice).ok().as_ref() != Some(g) {
            return Err(Invalid::Geometry(crate::queue::GeometryError::Frames).into());
        }
        let epoch = self.timestamp(hal);
        self.init(hal, mu, epoch).await?;
        self.event_notification(hal, mu, &mut *done).await?;
        self.port_enable(hal, mu, &mut *done).await?;
        Ok(failed)
    }

    /// `mpt3sas_base_free_resources()`: mask interrupts and bring the IOC
    /// back to READY (a message unit reset, or a diagnostic reset).
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.mask_interrupts();
        match self.make_ready_inner(hal).await {
            Ok(()) => {
                lifecycle::enter(hal, &mut self.state, State::Stopped);
                Ok(())
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::{VENDOR_LSI, id};
    use hw::PciId;

    #[test]
    fn for_pci_binds_the_table() {
        let key = PciKey::new(PciId::new(VENDOR_LSI, id::SAS3008));
        let cfg = Config::for_pci(key).unwrap();
        assert_eq!(cfg.timeouts, Timeouts::LINUX);
        assert_eq!(cfg.retries, Retries::LINUX);
        assert_eq!(cfg.event_masks, crate::wire::event::linux_event_masks());
        assert!(Config::for_pci(PciKey::new(PciId::new(VENDOR_LSI, 0x0054))).is_none());
    }

    #[test]
    fn escalation_ladder() {
        let s = |last, ioc, used| RecoveryState {
            last,
            ioc,
            doorbell_used: used,
        };
        let op = IocState::Operational;
        assert_eq!(next_escalation(s(None, op, false)), Escalation::AbortTask);
        assert_eq!(
            next_escalation(s(Some(Escalation::AbortTask), op, false)),
            Escalation::LogicalUnitReset
        );
        assert_eq!(
            next_escalation(s(Some(Escalation::LogicalUnitReset), op, false)),
            Escalation::TargetReset
        );
        assert_eq!(
            next_escalation(s(Some(Escalation::TargetReset), op, false)),
            Escalation::HostReset
        );
        assert_eq!(
            next_escalation(s(Some(Escalation::HostReset), op, false)),
            Escalation::Offline
        );
        assert_eq!(
            next_escalation(s(None, IocState::Fault, false)),
            Escalation::HostReset
        );
        assert_eq!(next_escalation(s(None, op, true)), Escalation::HostReset);
        assert_eq!(
            next_escalation(s(Some(Escalation::HostReset), IocState::Fault, false)),
            Escalation::Offline
        );
    }
}
