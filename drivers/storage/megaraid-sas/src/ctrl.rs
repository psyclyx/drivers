//! The control path: firmware handoff, INIT, the polled DCMDs, interrupt
//! control, the adapter reset and Linux's recovery ladder, once for both
//! command interfaces ([`Transport`]).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`], [`Controller::fusion`] | `megasas_probe_one()` up to the first register write |
//! | [`Controller::make_ready`] | `megasas_init_fw()`: `megasas_transition_to_ready()`, and on failure MFI's `adp_reset` + `ssleep(30)` + once more, Fusion's `megasas_adp_reset_wait_for_ready()` when the status allows it |
//! | [`Controller::transition_to_ready`] | `megasas_transition_to_ready()` |
//! | [`Controller::geometry`] | `megasas_init_adapter_mfi()`'s reads of the status register; Fusion: `megasas_fusion_update_can_queue()`, `megasas_configure_queue_sizes()`, the MSI-X/RDPQ reads of `megasas_init_fw()` |
//! | [`Controller::init_firmware`] | `megasas_issue_init_mfi()`; `megasas_ioc_init_fusion()` (with `megasas_init_adapter_fusion()`'s reset-and-retry) |
//! | [`Controller::ctrl_info`] | `megasas_get_ctrl_info()` |
//! | [`Controller::start`] | `instance->instancet->enable_intr()` at the end of `megasas_init_fw()` |
//! | [`Controller::pd_list`], [`Controller::ld_list`] | `megasas_get_pd_list()`, `megasas_ld_list_query()` → `megasas_get_ld_list()` |
//! | [`Controller::flush_cache`], [`Controller::shutdown`] | `megasas_flush_cache()`, `megasas_shutdown_controller()` |
//! | [`Controller::kill`] | `megaraid_sas_kill_hba()` |
//! | [`Controller::adp_reset`] | `megasas_adp_reset_gen2()`, `megasas_adp_reset_fusion()` |
//! | [`Controller::adapter_reset`] | `process_fw_state_change_wq()` + `megasas_issue_pending_cmds_again()`; Fusion: the body of `megasas_reset_fusion()`'s reset loop |
//! | [`Controller::recover`], [`next_escalation`] | `megasas_wait_for_outstanding()`; `megasas_reset_fusion()` with `megasas_wait_for_outstanding_fusion()` |
//! | [`Controller::health`] | `megasas_fault_detect_work()` (Fusion's fault watchdog) |
//! | [`IrqHandle::take_irq`], [`Controller::on_irq`] | `clear_intr`, `megasas_deplete_reply_queue()` |
//!
//! ## The polled command channel
//!
//! Every internal command runs polled (`megasas_issue_polled()`:
//! `cmd_status = 0xFF`, `MFI_FRAME_DONT_POST_IN_REPLY_QUEUE`, then
//! `wait_and_poll()` on the frame). The transport owns one MFI frame for
//! them (Fusion wraps it in a pass-through request at its own SMID), so
//! the control path never shares the data path's frames:
//! [`submit_dcmd`](Controller::submit_dcmd) and
//! [`poll_dcmd`](Controller::poll_dcmd) are the sync pair,
//! [`dcmd`](Controller::dcmd) the `async` wrapper.

use core::time::Duration;

use hw::bytes::DmaBytes;
use hw::time::{ms, s};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Hal, Mmio, PciKey, Segment, Sleep, lifecycle, log, wait,
};

use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::fusion::FusionGeometry;
use crate::io::{Completion, Geometry, need_len};
use crate::quirks::{self, AdpReset, Board, Chip, ChipInfo, Quirks};
use crate::regs::{
    FwState, FwStatus, HostDiag, MFI_INIT_CLEAR_HANDSHAKE, MFI_INIT_HOTPLUG,
    MFI_INTR_FLAG_FIRMWARE_STATE_CHANGE, MFI_INTR_FLAG_REPLY_MESSAGE, MFI_RESET_FLAGS,
    MFI_STOP_ADP, OUTBOUND_DOORBELL_CLEAR, OUTBOUND_INTR_MASK, OUTBOUND_INTR_STATUS,
};
use crate::transport::{CONTROL_CONTEXT, Fusion, Mfi, Queues, Transport, dcmd_sge};
use crate::wire::dcmd::{
    self, CTRL_INFO_SIZE, LD_LIST_SIZE, LD_TARGETID_LIST_SIZE, MR_DCMD_CTRL_CACHE_FLUSH,
    MR_DCMD_CTRL_GET_INFO, MR_DCMD_LD_GET_LIST, MR_DCMD_LD_LIST_QUERY, MR_DCMD_PD_LIST_QUERY,
    MR_FLUSH_CTRL_CACHE, MR_FLUSH_DISK_CACHE, MR_LD_QUERY_TYPE_EXPOSED_TO_HOST,
    MR_PD_QUERY_TYPE_EXPOSED_TO_HOST, PD_LIST_SIZE,
};
use crate::wire::frame::cmd;
use crate::wire::{CtrlInfo, Dcmd, MfiStatus, SgeFormat, TargetSet};

pub use crate::transport::MFI_CONTROL_BYTES as CONTROL_FRAME_BYTES;

/// Every bounded wait and fixed delay of the control path, with Linux's
/// values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// How long one firmware state may last on the way to READY, looked
    /// at every 20 ms (`megasas_transition_to_ready()`:
    /// `MEGASAS_RESET_WAIT_TIME` = 180 s, `msleep(20)`).
    pub fw_state: Bound,
    /// A polled command (`wait_and_poll()`: `MFI_IO_TIMEOUT_SECS` = 180 s,
    /// `msleep(20)`).
    pub polled: Bound,
    /// How often a polled wait reads the firmware status to notice a
    /// FAULT (`wait_and_poll()`: every 5000 ms) or a vanished device.
    pub fault_check: Duration,
    /// The I/O deadline the caller should apply before recovering
    /// (`scmd_timeout`: `MEGASAS_DEFAULT_CMD_TIMEOUT` = 90 s). The data
    /// path never waits.
    pub io: Duration,
    /// Outstanding commands to drain before a reset
    /// (`megasas_wait_for_outstanding()`, `_fusion()`: `resetwaittime` =
    /// 180 s, one look a second).
    pub reset_wait: Bound,
    /// After the gen2 diagnostic write sequence (`msleep(1000)`).
    pub diag_settle: Duration,
    /// `DIAG_WRITE_ENABLE` (100 looks, `msleep(100)`).
    pub diag_write_enable: Bound,
    /// After setting `DIAG_RESET_ADAPTER` on gen2 and skinny (`ssleep(10)`).
    pub diag_reset_settle: Duration,
    /// After setting `HOST_DIAG_RESET_ADAPTER` on Fusion
    /// (`megasas_adp_reset_fusion()`: `msleep(3000)`).
    pub fusion_reset_settle: Duration,
    /// `DIAG_RESET_ADAPTER` to clear (1000 looks, `msleep(100)`).
    pub diag_reset: Bound,
    /// The firmware to pass `FW_INIT` after a Fusion reset (1000 looks,
    /// `msleep(100)`).
    pub fw_init: Bound,
    /// Fusion's doorbell busy bit (`for (i = 0; i < 10 * 1000; i += 20)
    /// msleep(20)`); Linux goes on when it expires.
    pub doorbell: Bound,
    /// After an MFI adapter reset, before the firmware is asked for READY
    /// (`process_fw_state_change_wq()`: 30 × `msleep(1000)`;
    /// `megasas_init_fw()`: `ssleep(30)`).
    pub ocr_settle: Duration,
    /// After an online controller reset in the recovery ladder (10 ×
    /// `msleep(500)`).
    pub ocr_quiesce: Duration,
    /// Before `MFI_STOP_ADP` (`megaraid_sas_kill_hba()`: `msleep(1000)`).
    pub kill_settle: Duration,
    /// How often the caller should look at [`Controller::health`] on
    /// Fusion, which reports no state change by interrupt
    /// (`MEGASAS_WATCHDOG_THREAD_INTERVAL`).
    pub fault_watchdog: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        fw_state: Bound::new(s(180), ms(20)),
        polled: Bound::new(s(180), ms(20)),
        fault_check: s(5),
        io: s(90),
        reset_wait: Bound::new(s(180), s(1)),
        diag_settle: s(1),
        diag_write_enable: Bound::new(s(10), ms(100)),
        diag_reset_settle: s(10),
        fusion_reset_settle: s(3),
        diag_reset: Bound::new(s(100), ms(100)),
        fw_init: Bound::new(s(100), ms(100)),
        doorbell: Bound::new(s(10), ms(20)),
        ocr_settle: s(30),
        ocr_quiesce: s(5),
        kill_settle: s(1),
        fault_watchdog: s(1),
    };
}

/// Repeat counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Online controller resets before the adapter is killed
    /// (`megasas_wait_for_outstanding()`: "if (i == 3) goto kill_hba";
    /// `MEGASAS_FUSION_MAX_RESET_TRIES` = 3).
    pub ocr: u8,
    /// Times one command is reissued across resets before the adapter is
    /// killed (MFI `megasas_issue_pending_cmds_again()`:
    /// `retry_for_fw_reset == 3`).
    pub reissue: u8,
    /// Firmware state changes `transition_to_ready` follows before giving
    /// up. Not Linux's (its loop is unbounded; each state is bounded by
    /// [`Timeouts::fw_state`]): a bound on a firmware that cycles.
    pub fw_transitions: u8,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self {
        ocr: 3,
        reissue: 3,
        fw_transitions: 16,
    };
}

/// Who climbs the reset ladder of [`Controller::recover`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recovery {
    /// `recover` climbs it as Linux does: drain, online controller reset
    /// up to [`Retries::ocr`] times, kill.
    Linux,
    /// `recover` drains and returns the next [`Escalation`]; the caller
    /// performs it ([`Controller::adapter_reset`], [`Controller::kill`]).
    Manual,
}

/// A rung of the reset ladder.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing outstanding and the firmware not faulted: done.
    Done,
    /// An online controller reset ([`Controller::adapter_reset`]).
    AdapterReset,
    /// Stop the adapter ([`Controller::kill`]): OCR is disabled by the
    /// firmware, the fault is not resettable, or OCR has been tried
    /// [`Retries::ocr`] times.
    KillAdapter,
}

impl core::fmt::Display for Escalation {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Done => "no reset needed",
            Self::AdapterReset => "online controller reset due",
            Self::KillAdapter => "adapter must be stopped",
        })
    }
}

/// What the ladder decides from after its drain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RecoveryState {
    /// Commands still outstanding.
    pub outstanding: bool,
    /// The firmware state.
    pub fw: FwState,
    /// `ctrl_info.properties.OnOffProperties.disableOnlineCtrlReset`.
    pub ocr_disabled: bool,
    /// A FAULT the host may reset: always on MFI; on Fusion only with
    /// `MFI_RESET_ADAPTER` in the status word (`megasas_reset_fusion()`:
    /// "Reset not supported, kill adapter").
    pub resettable: bool,
    /// Online controller resets already done in this recovery.
    pub attempts: u8,
    /// [`Retries::ocr`].
    pub max_attempts: u8,
}

/// `megasas_wait_for_outstanding()` / `megasas_reset_fusion()` after the
/// drain: done if nothing is outstanding and the firmware has not
/// faulted; else kill if OCR is disabled, the fault is not resettable or
/// the attempts are spent; else reset.
#[must_use]
pub const fn next_escalation(s: RecoveryState) -> Escalation {
    let faulted = matches!(s.fw, FwState::Fault);
    if !s.outstanding && !faulted {
        Escalation::Done
    } else if s.ocr_disabled || (faulted && !s.resettable) || s.attempts >= s.max_attempts {
        Escalation::KillAdapter
    } else {
        Escalation::AdapterReset
    }
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The PCI identity.
    pub pci: PciKey,
    /// The `megasas_pci_table[]` row.
    pub board: Board,
    /// MFI: the SGL format when the firmware does not take IEEE SGLs:
    /// `Sge64` on a 64-bit kernel (`IS_DMA64`), `Sge32` otherwise. (Fusion
    /// request frames always carry IEEE SGLs.)
    pub sge: SgeFormat,
    /// Who climbs the reset ladder.
    pub recovery: Recovery,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
    /// The repeat counts.
    pub retries: Retries,
}

impl Config {
    /// Linux's defaults for a PCI function: its `megasas_pci_table[]` row,
    /// 64-bit SGLs, the Linux ladder. `None` if Linux would not bind.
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
            sge: SgeFormat::Sge64,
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
    /// The firmware is READY: it takes an INIT frame.
    Ready,
    /// INIT accepted: the firmware is OPERATIONAL, the reply queues are
    /// set, interrupts are masked.
    Initialized,
    /// Interrupts enabled: the data path completes.
    Running,
    /// The controller was shut down (`MR_DCMD_CTRL_SHUTDOWN`).
    Stopped,
    /// Killed (`MFI_STOP_ADP`), gone, or a wait failed.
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

/// What the driver learnt from the firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// The status word read once the firmware was READY.
    pub status: FwStatus,
    /// `disableOnlineCtrlReset` from the controller info.
    pub ocr_disabled: bool,
    /// `MR_DCMD_PD_LIST_QUERY` failed once: not sent again
    /// (`pd_list_not_supported`).
    pub pd_list_not_supported: bool,
    /// The controller info's `memory_size` is zero.
    pub is_imr: bool,
    /// `max_sectors_per_req`.
    pub max_sectors: u32,
}

/// What a firmware state change interrupt (MFI) or the fault watchdog
/// (Fusion) means.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Health {
    /// Nothing wrong.
    Ok,
    /// The firmware faulted. Linux schedules an online controller reset
    /// unless `ocr_disabled`.
    Fault {
        /// `MFI_STATE_FAULT_CODE`.
        code: u16,
        /// OCR is disabled by the firmware.
        ocr_disabled: bool,
    },
    /// The status register reads all ones.
    Gone,
}

/// An interrupt, as data (`clear_intr`'s result).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// `outbound_intr_status` as read.
    pub status: u32,
    /// `MFI_INTR_FLAG_*`.
    pub flags: u32,
}

impl Irq {
    /// Completions were posted: reap the reply queue(s).
    #[inline]
    #[must_use]
    pub const fn reply(&self) -> bool {
        self.flags & MFI_INTR_FLAG_REPLY_MESSAGE != 0
    }
    /// The firmware state changed: [`Controller::on_irq`].
    #[inline]
    #[must_use]
    pub const fn fw_state_change(&self) -> bool {
        self.flags & MFI_INTR_FLAG_FIRMWARE_STATE_CHANGE != 0
    }
    /// Not this controller's interrupt (`IRQ_NONE`).
    #[inline]
    #[must_use]
    pub const fn is_none(&self) -> bool {
        self.flags == 0
    }
    /// The status register read all ones.
    #[inline]
    #[must_use]
    pub const fn gone(&self) -> bool {
        self.status == u32::MAX
    }
}

/// The interrupt context's handle: registers and the chip template.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    chip: ChipInfo,
}

impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge (`clear_intr`). A device that has left the bus
    /// reads all ones: [`Irq::gone`], nothing written. With MSI-X, Fusion
    /// has nothing to acknowledge (`megasas_isr_fusion()` calls
    /// `clear_intr` only without vectors): the vector names the queue.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        let status: u32 = self.regs.read(OUTBOUND_INTR_STATUS);
        if status == u32::MAX {
            return Irq { status, flags: 0 };
        }
        let fault = matches!(self.chip.chip, Chip::Skinny)
            && self.regs.read(self.chip.status).state() == FwState::Fault;
        let flags = self.chip.decode(status, fault);
        self.chip.acknowledge(&self.regs, status, flags);
        Irq { status, flags }
    }
}

/// The controller over one command interface: the transport (registers,
/// its own polled frame), state, what the firmware reported.
pub struct Controller<X> {
    x: X,
    cfg: Config,
    state: State,
    detected: Detected,
    polled: Option<u8>,
    interrupts: bool,
}

impl<M: Mmio, D: DmaBuffer> Controller<Mfi<M, D>> {
    /// Attach an MFI controller. Reads the firmware status; writes
    /// nothing. `frame` is the controller's own frame
    /// ([`CONTROL_FRAME_BYTES`], 256-byte aligned, below 4 GiB). A Fusion
    /// board is [`Invalid::Interface`]: attach it with
    /// [`Controller::fusion`].
    pub fn new(regs: M, frame: D, cfg: Config) -> Result<Self> {
        Self::with_transport(Mfi::new(regs, frame, &cfg.board)?, cfg)
    }

    /// Give back the control frame.
    pub fn into_buffer(self) -> D {
        self.x.into_buffer()
    }

    /// What an [`IoQueue`](crate::io::IoQueue) needs: from the status word
    /// read at READY (`megasas_init_adapter_mfi()`), the SGL format
    /// (`fw_support_ieee`, else [`Config::sge`]) and the chip.
    #[must_use]
    pub fn geometry(&self) -> Geometry {
        let s = self.detected.status;
        Geometry {
            fw_cmds: s.get(FwStatus::MAX_CMDS) as u16,
            max_sge: s.get(FwStatus::MAX_SGE) as u8,
            sge: if s.is_set(FwStatus::IEEE) {
                SgeFormat::Skinny
            } else {
                self.cfg.sge
            },
            chip: *self.x.chip(),
        }
    }
}

impl<M: Mmio, D: DmaBuffer> Controller<Fusion<M, D>> {
    /// Attach a Fusion controller (Thunderbolt, Invader, Ventura, Aero).
    /// Reads the firmware status; writes nothing. `head` is the request
    /// pool's first two frames ([`SMID_HEAD_BYTES`](crate::transport::SMID_HEAD_BYTES):
    /// its address is `SystemRequestFrameBaseAddress`, every queue's frames
    /// are placed after it), `control` the controller's MFI frame, IOC INIT
    /// request and RDPQ array
    /// ([`FUSION_CONTROL_BYTES`](crate::transport::FUSION_CONTROL_BYTES),
    /// 256-byte aligned); before Ventura both below 4 GiB. An MFI board is
    /// [`Invalid::Interface`].
    pub fn fusion(regs: M, head: D, control: D, cfg: Config) -> Result<Self> {
        Self::with_transport(Fusion::new(regs, head, control, &cfg.board)?, cfg)
    }

    /// What [`FusionQueue`](crate::fusion::FusionQueue)s need, from the
    /// status word and scratch pads read at READY; `None` before
    /// [`make_ready`](Self::make_ready).
    #[must_use]
    pub fn geometry(&self) -> Option<FusionGeometry> {
        self.x.geometry()
    }

    /// `atomic_desc_support` after INIT: hand to
    /// [`FusionQueues::set_atomic`](crate::fusion::FusionQueues::set_atomic).
    #[must_use]
    pub fn atomic_descriptors(&self) -> bool {
        self.x.atomic_descriptors()
    }

    /// `fw_sync_cache_support` after INIT (for
    /// [`completed_by_driver`](crate::fusion::completed_by_driver)).
    #[must_use]
    pub fn sync_cache(&self) -> bool {
        self.x.sync_cache()
    }

    /// Give back the request pool head and the control buffer.
    pub fn into_buffers(self) -> (D, D) {
        self.x.into_buffers()
    }
}

impl<X: Transport> Controller<X> {
    /// Attach over a transport. Reads the firmware status; writes nothing.
    pub fn with_transport(x: X, cfg: Config) -> Result<Self> {
        let status: FwStatus = x.regs().read(x.chip().status);
        if status.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(Self {
            x,
            cfg,
            state: State::New,
            detected: Detected {
                status,
                ocr_disabled: false,
                pd_list_not_supported: cfg.board.quirks.contains(Quirks::PD_LIST_NOT_SUPPORTED),
                is_imr: false,
                max_sectors: 0,
            },
            polled: None,
            interrupts: false,
        })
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
    /// The chip template.
    #[must_use]
    pub fn chip(&self) -> &ChipInfo {
        self.x.chip()
    }
    /// The transport.
    #[must_use]
    pub const fn transport(&self) -> &X {
        &self.x
    }
    /// What the firmware told us.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The register handle.
    #[must_use]
    pub fn mmio(&self) -> &X::Regs {
        self.x.regs()
    }
    /// A clone of the register handle, for a queue.
    #[must_use]
    pub fn mmio_handle(&self) -> X::Regs
    where
        X::Regs: Clone,
    {
        self.x.regs().clone()
    }

    /// The firmware status word (`read_fw_status_reg`).
    #[inline]
    #[must_use]
    pub fn fw_status(&self) -> FwStatus {
        self.x.regs().read(self.x.chip().status)
    }

    /// The interrupt context's handle.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<X::Regs>
    where
        X::Regs: Clone,
    {
        IrqHandle {
            regs: self.x.regs().clone(),
            chip: *self.x.chip(),
        }
    }

    fn is_fusion(&self) -> bool {
        self.x.chip().chip == Chip::Fusion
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

    // ----------------------------------------------------------------------
    // Interrupt control
    // ----------------------------------------------------------------------

    /// `disable_intr`. On QEMU's MFI a full mask also soft-resets the
    /// emulated firmware, which is why Linux masks only before INIT.
    pub fn disable_interrupts(&mut self) {
        let regs = self.x.regs();
        regs.write(OUTBOUND_INTR_MASK, self.x.chip().disable_mask);
        let _flush: u32 = regs.read(OUTBOUND_INTR_MASK);
        self.interrupts = false;
    }

    /// `enable_intr`.
    pub fn enable_interrupts(&mut self) {
        let chip = *self.x.chip();
        let regs = self.x.regs();
        if chip.enable_clears_status {
            // linux: megasas_enable_intr_fusion(): "also clear intr on enable".
            regs.write(OUTBOUND_INTR_STATUS, 0xffff_ffff);
            let _flush: u32 = regs.read(OUTBOUND_INTR_STATUS);
        }
        if chip.enable_clears_doorbell {
            regs.write(OUTBOUND_DOORBELL_CLEAR, 0xffff_ffff);
        }
        if chip.enable_masks_first {
            regs.write(OUTBOUND_INTR_MASK, 0xffff_ffff);
        }
        regs.write(OUTBOUND_INTR_MASK, chip.enable_mask);
        let _flush: u32 = regs.read(OUTBOUND_INTR_MASK);
        self.interrupts = true;
    }

    /// Interrupts enabled (the firmware posts to the reply queue)?
    #[must_use]
    pub const fn interrupts_enabled(&self) -> bool {
        self.interrupts
    }

    /// Fusion's doorbell busy bit to clear, at most [`Timeouts::doorbell`];
    /// Linux goes on regardless, so an expiry is only an event.
    async fn doorbell_settle<H: Sleep + Diag + ?Sized>(&self, hal: &H) {
        if !self.is_fusion() {
            return;
        }
        let r = wait::until(hal, Wait::Doorbell, self.cfg.timeouts.doorbell, || {
            (!self.x.doorbell_busy()).then_some(())
        })
        .await;
        // linux: megasas_transition_to_ready(), megasas_ioc_init_fusion():
        // the loop ends after 10 s whatever the doorbell says.
        hw::ignore(hal, Wait::Doorbell, r);
    }

    // ----------------------------------------------------------------------
    // Handoff
    // ----------------------------------------------------------------------

    /// `megasas_init_fw()`'s handoff: bring the firmware to READY. If it
    /// will not come, MFI resets the adapter (where the chip can), waits
    /// [`Timeouts::ocr_settle`] and tries once more; Fusion resets and
    /// tries once more only when the status word says `MFI_RESET_ADAPTER`.
    /// Records the READY status word ([`geometry`](Controller::geometry)).
    pub async fn make_ready<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        match self.transition_to_ready(hal, false).await {
            Ok(()) => {}
            Err(Error::Gone) => return Err(self.fail(hal, Error::Gone)),
            Err(e) => {
                if self.fw_status().is_all_ones() {
                    return Err(self.fail(hal, Error::Gone));
                }
                let resettable = if self.is_fusion() {
                    // linux: megasas_init_fw(): status_reg & MFI_RESET_ADAPTER.
                    self.fw_status().reset_adapter()
                } else {
                    !matches!(self.x.chip().reset, AdpReset::ConfigSpace)
                };
                if !resettable {
                    return Err(self.fail(hal, e));
                }
                log!(hal, Warn, "firmware not ready ({e}), resetting the adapter");
                if let Err(e) = self.adp_reset(hal).await {
                    return Err(self.fail(hal, e));
                }
                if !self.is_fusion() {
                    hal.sleep(self.cfg.timeouts.ocr_settle).await;
                }
                if let Err(e) = self.transition_to_ready(hal, false).await {
                    return Err(self.fail(hal, e));
                }
                log!(hal, Info, "firmware restarted");
            }
        }
        self.detected.status = self.fw_status();
        if self.detected.status.is_all_ones() {
            return Err(self.fail(hal, Error::Gone));
        }
        self.x.on_ready(self.detected.status);
        lifecycle::enter(hal, &mut self.state, State::Ready);
        Ok(())
    }

    /// `megasas_transition_to_ready()`: walk the firmware to READY,
    /// writing the doorbell where a state needs the host (handshake, boot
    /// message, OPERATIONAL → READY) and waiting at most
    /// [`Timeouts::fw_state`] for each state to change. With `ocr` a FAULT
    /// is waited out (the reset path), without it it fails.
    pub async fn transition_to_ready<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        ocr: bool,
    ) -> Result<()> {
        let mut abs = self.fw_status();
        if abs.is_all_ones() {
            return Err(Error::Gone);
        }
        if abs.state() != FwState::Ready {
            log!(hal, Info, "waiting for firmware to come to ready state");
        }
        let doorbell = self.x.chip().init_doorbell;
        let mut changes = 0u8;
        while abs.state() != FwState::Ready {
            let state = abs.state();
            match state {
                FwState::Fault => {
                    if !ocr {
                        return Err(Fault::Firmware {
                            code: abs.fault_code(),
                            subcode: abs.fault_subcode(),
                        }
                        .into());
                    }
                }
                FwState::WaitHandshake => {
                    self.x
                        .regs()
                        .write(doorbell, MFI_INIT_CLEAR_HANDSHAKE | MFI_INIT_HOTPLUG);
                }
                FwState::BootMessagePending => {
                    self.x.regs().write(doorbell, MFI_INIT_HOTPLUG);
                }
                FwState::Operational => {
                    self.disable_interrupts();
                    self.x.regs().write(doorbell, MFI_RESET_FLAGS);
                    self.doorbell_settle(hal).await;
                }
                FwState::Undefined
                | FwState::BbInit
                | FwState::FwInit
                | FwState::FwInit2
                | FwState::DeviceScan
                | FwState::FlushCache => {}
                FwState::Ready | FwState::Unknown(_) => {
                    return Err(Fault::UnknownState { status: abs.0 }.into());
                }
            }
            if changes >= self.cfg.retries.fw_transitions {
                return Err(Error::Timeout {
                    waiting_for: Wait::FwState { state },
                    timeout: hw::Timeout::new(self.cfg.timeouts.fw_state.limit),
                });
            }
            changes += 1;
            let x = &self.x;
            let before = abs;
            abs = wait::until(
                hal,
                Wait::FwState { state },
                self.cfg.timeouts.fw_state,
                || {
                    let now: FwStatus = x.regs().read(x.chip().status);
                    (now != before).then_some(now)
                },
            )
            .await?;
            if abs.is_all_ones() {
                return Err(Error::Gone);
            }
        }
        log!(hal, Info, "firmware ready");
        Ok(())
    }

    // ----------------------------------------------------------------------
    // The polled command channel
    // ----------------------------------------------------------------------

    /// Post a polled DCMD. Never waits; the status comes back through
    /// [`poll_dcmd`](Self::poll_dcmd). One at a time.
    pub fn submit_dcmd<B: Barrier + ?Sized>(&mut self, b: &B, d: &Dcmd) -> Result<()> {
        self.require(
            matches!(self.state, State::Initialized | State::Running) && self.polled.is_none(),
        )?;
        if let Some(seg) = d.data
            && !self.x.control_64bit()
            && seg.end() > 1 << 32
        {
            return Err(Invalid::AboveFourGiB.into());
        }
        let bytes = d.encode_with(CONTROL_CONTEXT, dcmd_sge(&self.x));
        self.x.issue_polled(b, &bytes);
        self.polled = Some(cmd::DCMD);
        Ok(())
    }

    /// Has the polled command completed? `Some(status)` once its
    /// `cmd_status` leaves `0xFF` (then `Fence::DmaRead`, so its data may
    /// be read).
    pub fn poll_dcmd<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<MfiStatus> {
        self.polled?;
        let st = self.x.polled_status();
        if st == MfiStatus::INVALID_STATUS {
            return None;
        }
        b.fence(hw::Fence::DmaRead);
        self.polled = None;
        Some(st)
    }

    /// `wait_and_poll()`: poll the control frame under [`Timeouts::polled`],
    /// reading the firmware status every [`Timeouts::fault_check`] for a
    /// FAULT or a vanished device.
    async fn wait_polled<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<MfiStatus> {
        let cmd = self.polled.unwrap_or(cmd::INVALID);
        let t = self.cfg.timeouts;
        let mut last_check = hal.now();
        let r = wait::until(hal, Wait::Polled { cmd }, t.polled, || {
            if let Some(st) = self.poll_dcmd(hal) {
                return Some(Ok(st));
            }
            let now = hal.now();
            if now - last_check >= t.fault_check {
                last_check = now;
                let s = self.fw_status();
                if s.is_all_ones() {
                    return Some(Err(Error::Gone));
                }
                if s.state() == FwState::Fault {
                    return Some(Err(Error::from(Fault::Firmware {
                        code: s.fault_code(),
                        subcode: s.fault_subcode(),
                    })));
                }
            }
            None
        })
        .await;
        match r {
            Ok(Ok(st)) => Ok(st),
            Ok(Err(e)) => {
                self.polled = None;
                Err(e)
            }
            Err(w) => {
                self.polled = None;
                // A timeout with the device gone is Gone.
                if self.fw_status().is_all_ones() {
                    Err(Error::Gone)
                } else {
                    Err(w.into())
                }
            }
        }
    }

    /// Issue one polled DCMD and wait for its status (not checked). A
    /// timeout kills the adapter, as Linux does
    /// (`dcmd_timeout_ocr_possible()` → `KILL_ADAPTER` for MFI; Fusion
    /// probe-time DCMDs too).
    pub async fn dcmd<H: Hal + ?Sized>(&mut self, hal: &H, d: &Dcmd) -> Result<MfiStatus> {
        self.submit_dcmd(hal, d)?;
        match self.wait_polled(hal).await {
            Ok(st) => Ok(st),
            Err(e @ Error::Timeout { .. }) => {
                self.kill(hal).await;
                Err(e)
            }
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    /// Post INIT and poll it; the MFI status.
    async fn init_once<H: Hal + ?Sized>(&mut self, hal: &H, init: &X::Init) -> Result<MfiStatus> {
        self.disable_interrupts();
        self.doorbell_settle(hal).await;
        let now_ms =
            u64::try_from(hal.now().since(hw::Instant::ZERO).as_millis()).unwrap_or(u64::MAX);
        self.x.post_init(hal, init, now_ms)?;
        self.polled = Some(cmd::INIT);
        self.wait_polled(hal).await
    }

    /// INIT: mask interrupts, then post the transport's INIT
    /// (`megasas_issue_init_mfi()` with the reply queue from
    /// [`IoQueue::reset`](crate::io::IoQueue::reset);
    /// `megasas_ioc_init_fusion()` with the reply queues from
    /// [`FusionQueues`](crate::fusion::FusionQueues)), polled. A Fusion
    /// INIT that fails with the firmware in a resettable FAULT is retried
    /// once after a reset (`megasas_init_adapter_fusion()`).
    pub async fn init_firmware<H: Hal + ?Sized>(&mut self, hal: &H, init: X::Init) -> Result<()> {
        self.require(self.state == State::Ready && self.polled.is_none())?;
        let first = self.init_once(hal, &init).await;
        let retry = match &first {
            Ok(st) => !st.is_ok(),
            Err(Error::Timeout { .. } | Error::Device(_)) => true,
            Err(_) => false,
        };
        let st = if retry && self.is_fusion() && self.resettable_fault() {
            // linux: megasas_init_adapter_fusion(): "Do a chip reset and
            // then retry IOC INIT once".
            log!(
                hal,
                Warn,
                "IOC INIT failed with the firmware faulted, resetting"
            );
            if let Err(e) = self.adp_reset(hal).await {
                return Err(self.fail(hal, e));
            }
            if let Err(e) = self.transition_to_ready(hal, false).await {
                return Err(self.fail(hal, e));
            }
            self.init_once(hal, &init).await
        } else {
            first
        };
        match st {
            Ok(st) => self.finish_init(hal, st),
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    /// A FAULT with `MFI_RESET_ADAPTER` (and not a vanished device).
    fn resettable_fault(&self) -> bool {
        let s = self.fw_status();
        !s.is_all_ones() && s.state() == FwState::Fault && s.reset_adapter()
    }

    fn finish_init<H: Diag + ?Sized>(&mut self, hal: &H, st: MfiStatus) -> Result<()> {
        if !st.is_ok() {
            log!(hal, Error, "failed to init firmware ({st})");
            return Err(self.fail(
                hal,
                Fault::Command {
                    cmd: cmd::INIT,
                    status: st,
                }
                .into(),
            ));
        }
        self.x.on_initialized();
        lifecycle::enter(hal, &mut self.state, State::Initialized);
        Ok(())
    }

    /// A control buffer must sit below 4 GiB where the coherent mask is
    /// 32-bit.
    fn check_control<B: DmaBuffer>(&self, buf: &B) -> Result<()> {
        if self.x.control_64bit() {
            Ok(())
        } else {
            crate::io::below_4g(buf)
        }
    }

    /// Zero `len` bytes of `buf` for the firmware (Linux's `memset(ci, 0, ..)`).
    fn clear<B: DmaBuffer>(buf: &mut B, len: usize) {
        buf.zero(0, len);
        buf.sync_for_device(0, len);
    }

    /// A DCMD reading `len` bytes into `buf`, checked; `Ok(None)` when it
    /// completed with a non-OK status.
    async fn read_dcmd<H: Hal + ?Sized, B: DmaBuffer>(
        &mut self,
        hal: &H,
        d: Dcmd,
        buf: &mut B,
        len: usize,
    ) -> Result<Option<()>> {
        need_len(buf, len)?;
        self.check_control(buf)?;
        Self::clear(buf, len);
        let d = d.reading(Segment::new(buf.bus_addr(), len as u32));
        let st = self.dcmd(hal, &d).await?;
        if st.is_ok() {
            buf.sync_for_cpu(0, len);
            Ok(Some(()))
        } else {
            log!(hal, Info, "DCMD {:#010x}: {st}", d.opcode);
            Ok(None)
        }
    }

    /// `megasas_get_ctrl_info()`: `MR_DCMD_CTRL_GET_INFO` into `buf`
    /// ([`CTRL_INFO_SIZE`] bytes; below 4 GiB before Ventura). A failure
    /// kills the adapter, as Linux does.
    pub async fn ctrl_info<H: Hal + ?Sized, B: DmaBuffer>(
        &mut self,
        hal: &H,
        buf: &mut B,
    ) -> Result<CtrlInfo> {
        let d = Dcmd::new(MR_DCMD_CTRL_GET_INFO).with_mbox(0, 1);
        if self.read_dcmd(hal, d, buf, CTRL_INFO_SIZE).await?.is_none() {
            let status = self.last_status();
            self.kill(hal).await;
            return Err(Fault::Dcmd {
                opcode: MR_DCMD_CTRL_GET_INFO,
                status,
            }
            .into());
        }
        let info = CtrlInfo::parse(&DmaBytes(&*buf));
        self.detected.ocr_disabled = info.disable_online_ctrl_reset;
        self.detected.is_imr = info.is_imr();
        self.detected.max_sectors = dcmd::max_sectors_per_req(
            self.detected.status.get(FwStatus::MAX_SGE) as u8,
            info.max_sectors_limit(),
        );
        log!(
            hal,
            Info,
            "controller type {} ({}MB), online controller reset {}",
            if info.is_imr() { "iMR" } else { "MR" },
            info.memory_size,
            if info.disable_online_ctrl_reset {
                "disabled"
            } else {
                "enabled"
            }
        );
        Ok(info)
    }

    fn last_status(&self) -> MfiStatus {
        self.x.polled_status()
    }

    /// Enable interrupts: the firmware posts completions to the reply
    /// queue from now on (QEMU's MFI advances the producer only then). The
    /// end of `megasas_init_fw()`'s adapter bring-up.
    pub fn start<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.require(self.state == State::Initialized)?;
        self.enable_interrupts();
        lifecycle::enter(hal, &mut self.state, State::Running);
        Ok(())
    }

    /// `megasas_get_pd_list()`: the system PDs exposed to the host, from
    /// `MR_DCMD_PD_LIST_QUERY` into `buf` ([`PD_LIST_SIZE`] bytes). A
    /// firmware that fails it never gets it again and the list is empty
    /// (Linux: `pd_list_not_supported`).
    pub async fn pd_list<H: Hal + ?Sized, B: DmaBuffer>(
        &mut self,
        hal: &H,
        buf: &mut B,
    ) -> Result<TargetSet> {
        if self.detected.pd_list_not_supported {
            log!(hal, Info, "MR_DCMD_PD_LIST_QUERY not supported by firmware");
            return Ok(TargetSet::EMPTY);
        }
        let d = Dcmd::new(MR_DCMD_PD_LIST_QUERY).with_mbox(0, MR_PD_QUERY_TYPE_EXPOSED_TO_HOST);
        if self.read_dcmd(hal, d, buf, PD_LIST_SIZE).await?.is_none() {
            log!(
                hal,
                Info,
                "MR_DCMD_PD_LIST_QUERY failed/not supported by firmware"
            );
            self.detected.pd_list_not_supported = true;
            return Ok(TargetSet::EMPTY);
        }
        Ok(dcmd::pd_targets(&DmaBytes(&*buf)).unwrap_or_default())
    }

    /// `megasas_ld_list_query(EXPOSED_TO_HOST)`, falling back to
    /// `megasas_get_ld_list()` when the firmware fails it: the logical
    /// drives' target ids, through `buf` ([`LD_LIST_SIZE`] bytes). If
    /// both fail the adapter is killed, as Linux does.
    pub async fn ld_list<H: Hal + ?Sized, B: DmaBuffer>(
        &mut self,
        hal: &H,
        buf: &mut B,
    ) -> Result<TargetSet> {
        need_len(buf, LD_LIST_SIZE)?;
        let max = self.x.max_lds();
        let d = Dcmd::new(MR_DCMD_LD_LIST_QUERY).with_mbox(0, MR_LD_QUERY_TYPE_EXPOSED_TO_HOST);
        if self
            .read_dcmd(hal, d, buf, LD_TARGETID_LIST_SIZE)
            .await?
            .is_some()
        {
            return Ok(dcmd::ld_targetid_list(&DmaBytes(&*buf), max).unwrap_or_default());
        }
        log!(hal, Info, "DCMD not supported by firmware - LD list query");
        let d = Dcmd::new(MR_DCMD_LD_GET_LIST);
        if self.read_dcmd(hal, d, buf, LD_LIST_SIZE).await?.is_some() {
            return Ok(dcmd::ld_list(&DmaBytes(&*buf), max).unwrap_or_default());
        }
        let status = self.last_status();
        self.kill(hal).await;
        Err(Fault::Dcmd {
            opcode: MR_DCMD_LD_GET_LIST,
            status,
        }
        .into())
    }

    /// `megasas_flush_cache()`: flush the controller and disk caches.
    pub async fn flush_cache<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let d = Dcmd::new(MR_DCMD_CTRL_CACHE_FLUSH)
            .with_mbox(0, MR_FLUSH_CTRL_CACHE | MR_FLUSH_DISK_CACHE);
        let st = self.dcmd(hal, &d).await?;
        if st.is_ok() {
            Ok(())
        } else {
            Err(Fault::Dcmd {
                opcode: d.opcode,
                status: st,
            }
            .into())
        }
    }

    /// `megasas_shutdown_controller(opcode)`: `MR_DCMD_CTRL_SHUTDOWN` (or
    /// `MR_DCMD_HIBERNATE_SHUTDOWN`).
    pub async fn shutdown<H: Hal + ?Sized>(&mut self, hal: &H, opcode: u32) -> Result<()> {
        let st = self.dcmd(hal, &Dcmd::new(opcode)).await?;
        if !st.is_ok() {
            return Err(Fault::Dcmd { opcode, status: st }.into());
        }
        lifecycle::enter(hal, &mut self.state, State::Stopped);
        Ok(())
    }

    // ----------------------------------------------------------------------
    // Interrupts and health
    // ----------------------------------------------------------------------

    /// Apply an [`Irq`] (`megasas_deplete_reply_queue()`): on a firmware
    /// state change, read the state. Completions are the data path's.
    pub fn on_irq(&mut self, irq: Irq) -> Health {
        if irq.gone() {
            return Health::Gone;
        }
        if !irq.fw_state_change() {
            return Health::Ok;
        }
        self.health()
    }

    /// Read the firmware state (`megasas_fault_detect_work()`, which Linux
    /// runs every [`Timeouts::fault_watchdog`] on Fusion: its firmware
    /// raises no state-change interrupt).
    pub fn health(&self) -> Health {
        let s = self.fw_status();
        if s.is_all_ones() {
            Health::Gone
        } else if s.state() == FwState::Fault {
            Health::Fault {
                code: s.fault_code(),
                ocr_disabled: self.detected.ocr_disabled,
            }
        } else {
            Health::Ok
        }
    }

    // ----------------------------------------------------------------------
    // Reset and recovery
    // ----------------------------------------------------------------------

    /// `megaraid_sas_kill_hba()`: wait [`Timeouts::kill_settle`], then
    /// `MFI_STOP_ADP`. The controller is [`State::Failed`]; the caller
    /// fails everything outstanding.
    pub async fn kill<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) {
        lifecycle::enter(hal, &mut self.state, State::Failed);
        self.polled = None;
        hal.sleep(self.cfg.timeouts.kill_settle).await;
        let chip = *self.x.chip();
        self.x.regs().write(chip.init_doorbell, MFI_STOP_ADP);
        if matches!(chip.chip, Chip::Skinny | Chip::Fusion) {
            let _flush: u32 = self.x.regs().read(chip.init_doorbell);
        }
    }

    /// `adp_reset`: the diagnostic reset of gen2 and skinny
    /// (`megasas_adp_reset_gen2()`) or Fusion (`megasas_adp_reset_fusion()`,
    /// which also waits for the firmware to pass `FW_INIT`). xscale and ppc
    /// reset through configuration space, which is
    /// [`Unsupported::AdapterReset`].
    pub async fn adp_reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let AdpReset::Diag {
            seq,
            diag,
            keys,
            fusion,
        } = self.x.chip().reset
        else {
            return Err(Unsupported::AdapterReset.into());
        };
        let t = self.cfg.timeouts;
        let regs = self.x.regs();
        for &k in keys {
            regs.write(seq, k);
        }
        if !fusion {
            hal.sleep(t.diag_settle).await;
        }
        let d = wait::bit(
            hal,
            Wait::DiagWriteEnable,
            regs,
            diag,
            HostDiag::WRITE_ENABLE,
            true,
            t.diag_write_enable,
        )
        .await?;
        if d.is_all_ones() {
            return Err(Error::Gone);
        }
        log!(hal, Info, "adapter reset: host diag {:#x}", d.raw());
        regs.write(diag, d.with(HostDiag::RESET_ADAPTER, 1));
        hal.sleep(if fusion {
            t.fusion_reset_settle
        } else {
            t.diag_reset_settle
        })
        .await;
        wait::bit(
            hal,
            Wait::DiagReset,
            regs,
            diag,
            HostDiag::RESET_ADAPTER,
            false,
            t.diag_reset,
        )
        .await?;
        if fusion {
            // linux: while (abs_state <= MFI_STATE_FW_INIT) msleep(100).
            let reg = self.x.chip().status;
            let s = wait::until(hal, Wait::FwInit, t.fw_init, || {
                let s: FwStatus = regs.read(reg);
                (s.0 & crate::regs::MFI_STATE_MASK > 0x4000_0000).then_some(s)
            })
            .await?;
            if s.is_all_ones() {
                return Err(Error::Gone);
            }
        }
        Ok(())
    }

    /// An online controller reset. MFI (`process_fw_state_change_wq()`):
    /// mask interrupts, [`adp_reset`](Self::adp_reset), wait
    /// [`Timeouts::ocr_settle`], wait for READY (a FAULT is waited out),
    /// INIT again with the queue's indices zeroed, unmask, and post every
    /// outstanding command again (`megasas_issue_pending_cmds_again()`).
    /// Fusion (one pass of `megasas_reset_fusion()`'s loop, after the
    /// outstanding commands went back for requeueing): reset, READY, the
    /// reply queues cleared (`megasas_reset_reply_desc()`), IOC INIT,
    /// unmask. Returns the tags reposted. Any failure leaves the
    /// controller [`State::Failed`].
    pub async fn adapter_reset<H: Hal + ?Sized, Q: Queues<Init = X::Init>>(
        &mut self,
        hal: &H,
        q: &mut Q,
    ) -> Result<u64> {
        let r = self.adapter_reset_inner(hal, q).await;
        match r {
            Ok(tags) => Ok(tags),
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn adapter_reset_inner<H: Hal + ?Sized, Q: Queues<Init = X::Init>>(
        &mut self,
        hal: &H,
        q: &mut Q,
    ) -> Result<u64> {
        log!(hal, Warn, "adapter reset: restarting firmware");
        let interrupts = self.interrupts || self.state == State::Running;
        self.disable_interrupts();
        self.polled = None;
        self.adp_reset(hal).await?;
        if !self.is_fusion() {
            hal.sleep(self.cfg.timeouts.ocr_settle).await;
        }
        self.transition_to_ready(hal, true).await?;
        self.detected.status = self.fw_status();
        lifecycle::enter(hal, &mut self.state, State::Ready);
        let init = q.reset();
        let st = self.init_once(hal, &init).await?;
        self.finish_init(hal, st)?;
        if interrupts {
            self.start(hal)?;
        }
        let tags = q.reissue(hal);
        if self.is_fusion() && self.fw_status().state() != FwState::Operational {
            // linux: megasas_reset_fusion(): logged, not failed.
            log!(hal, Warn, "adapter is not OPERATIONAL after the reset");
        }
        log!(
            hal,
            Info,
            "adapter reset done, {} commands reissued",
            tags.count_ones()
        );
        Ok(tags)
    }

    /// The state [`next_escalation`] decides from.
    #[must_use]
    pub fn recovery_state(&self, outstanding: bool, attempts: u8) -> RecoveryState {
        let s = self.fw_status();
        RecoveryState {
            outstanding,
            fw: s.state(),
            ocr_disabled: self.detected.ocr_disabled,
            resettable: !self.is_fusion() || s.reset_adapter(),
            attempts,
            max_attempts: self.cfg.retries.ocr,
        }
    }

    /// Reap `q` until nothing is outstanding or `bound` passes, handing
    /// each completion to `done`; Fusion stops early on a firmware FAULT
    /// (`megasas_wait_for_outstanding_fusion()`). Returns whether it
    /// drained.
    pub async fn drain<H: Hal + ?Sized, Q: Queues>(
        &mut self,
        hal: &H,
        q: &mut Q,
        bound: Bound,
        done: &mut impl FnMut(Completion),
    ) -> bool {
        let fusion = self.is_fusion();
        let x = &self.x;
        wait::until(hal, Wait::Outstanding, bound, || {
            q.reap(hal, done);
            if q.in_flight() == 0 {
                return Some(true);
            }
            let s: FwStatus = x.regs().read(x.chip().status);
            (fusion && (s.state() == FwState::Fault || s.is_all_ones())).then_some(false)
        })
        .await
        .unwrap_or(false)
    }

    /// The reset ladder: drain for [`Timeouts::reset_wait`], then climb
    /// [`next_escalation`]. MFI (`megasas_wait_for_outstanding()`) keeps
    /// outstanding commands across a reset and reposts them; Fusion
    /// (`megasas_reset_fusion()`) masks interrupts first and returns every
    /// outstanding command to `done` as
    /// [`Outcome::Requeue`](crate::Outcome::Requeue) before resetting, and
    /// tries a failed reset again. With [`Recovery::Linux`] it performs
    /// each step (resets, then a final drain of [`Timeouts::ocr_quiesce`];
    /// a kill releases every outstanding tag) and returns the last step
    /// taken ([`Escalation::Done`] on success); with [`Recovery::Manual`]
    /// it returns the next step without taking it. Completions found on
    /// the way go to `done`.
    pub async fn recover<H: Hal + ?Sized, Q: Queues<Init = X::Init>>(
        &mut self,
        hal: &H,
        q: &mut Q,
        mut done: impl FnMut(Completion),
    ) -> Result<Escalation> {
        if self.state == State::Failed {
            return Err(Fault::Killed.into());
        }
        let t = self.cfg.timeouts;
        let running = self.state == State::Running;
        if self.is_fusion() {
            self.disable_interrupts();
        }
        self.drain(hal, q, t.reset_wait, &mut done).await;
        let mut attempts = 0u8;
        loop {
            if self.fw_status().is_all_ones() {
                return Err(self.fail(hal, Error::Gone));
            }
            let step = next_escalation(self.recovery_state(q.in_flight() != 0, attempts));
            if step == Escalation::Done {
                if self.is_fusion() && running && !self.interrupts {
                    self.enable_interrupts();
                }
                return Ok(step);
            }
            if self.cfg.recovery == Recovery::Manual {
                return Ok(step);
            }
            if !X::REISSUES {
                q.requeue(&mut done);
            }
            match step {
                Escalation::Done => unreachable!(),
                Escalation::KillAdapter => {
                    log!(
                        hal,
                        Error,
                        "killing adapter, {} commands outstanding",
                        q.in_flight()
                    );
                    self.kill(hal).await;
                    q.abandon();
                    return Err(Fault::Killed.into());
                }
                Escalation::AdapterReset => loop {
                    attempts += 1;
                    match self.adapter_reset(hal, q).await {
                        Ok(_) => break,
                        Err(Error::Gone) => return Err(Error::Gone),
                        Err(e) if X::RETRIES_FAILED_RESET && attempts < self.cfg.retries.ocr => {
                            log!(hal, Warn, "reset attempt {attempts} failed ({e})");
                        }
                        Err(e) => {
                            self.kill(hal).await;
                            q.abandon();
                            return Err(e);
                        }
                    }
                },
            }
            let quiesce = Bound::new(t.ocr_quiesce, t.reset_wait.poll.min(t.ocr_quiesce));
            self.drain(hal, q, quiesce, &mut done).await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::{LSI_LOGIC, id};
    use hw::PciId;

    #[test]
    fn for_pci_binds_the_table() {
        let key = PciKey::new(PciId::new(LSI_LOGIC, id::SAS0079GEN2));
        let cfg = Config::for_pci(key).unwrap();
        assert_eq!(cfg.board.chip, Chip::Gen2);
        assert_eq!(cfg.timeouts, Timeouts::LINUX);
        assert_eq!(cfg.retries, Retries::LINUX);
        assert!(Config::for_pci(PciKey::new(PciId::new(LSI_LOGIC, 0xbeef))).is_none());
    }

    #[test]
    fn escalation_ladder() {
        let s = |outstanding, fw, ocr_disabled, attempts| RecoveryState {
            outstanding,
            fw,
            ocr_disabled,
            resettable: true,
            attempts,
            max_attempts: 3,
        };
        assert_eq!(
            next_escalation(s(false, FwState::Operational, false, 0)),
            Escalation::Done
        );
        assert_eq!(
            next_escalation(s(false, FwState::Ready, false, 0)),
            Escalation::Done
        );
        assert_eq!(
            next_escalation(s(true, FwState::Operational, false, 0)),
            Escalation::AdapterReset
        );
        assert_eq!(
            next_escalation(s(false, FwState::Fault, false, 2)),
            Escalation::AdapterReset
        );
        assert_eq!(
            next_escalation(s(true, FwState::Operational, true, 0)),
            Escalation::KillAdapter
        );
        assert_eq!(
            next_escalation(s(true, FwState::Fault, false, 3)),
            Escalation::KillAdapter
        );
        let unresettable = RecoveryState {
            resettable: false,
            ..s(false, FwState::Fault, false, 0)
        };
        assert_eq!(next_escalation(unresettable), Escalation::KillAdapter);
    }
}
