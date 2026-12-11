//! The control path: firmware handoff, INIT, the polled DCMDs, interrupt
//! control, the adapter reset and Linux's recovery ladder.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `megasas_probe_one()` up to the first register write |
//! | [`Controller::make_ready`] | `megasas_init_fw()`: `megasas_transition_to_ready()`, and on failure `adp_reset` + `ssleep(30)` + once more |
//! | [`Controller::transition_to_ready`] | `megasas_transition_to_ready()` |
//! | [`Controller::geometry`] | `megasas_init_adapter_mfi()`'s reads of the status register |
//! | [`Controller::init_firmware`] | `megasas_issue_init_mfi()` |
//! | [`Controller::ctrl_info`] | `megasas_get_ctrl_info()` |
//! | [`Controller::start`] | `instance->instancet->enable_intr()` at the end of `megasas_init_fw()` |
//! | [`Controller::pd_list`], [`Controller::ld_list`] | `megasas_get_pd_list()`, `megasas_ld_list_query()` → `megasas_get_ld_list()` |
//! | [`Controller::flush_cache`], [`Controller::shutdown`] | `megasas_flush_cache()`, `megasas_shutdown_controller()` |
//! | [`Controller::kill`] | `megaraid_sas_kill_hba()` |
//! | [`Controller::adp_reset`] | `megasas_adp_reset_gen2()` |
//! | [`Controller::adapter_reset`] | `process_fw_state_change_wq()` + `megasas_issue_pending_cmds_again()` |
//! | [`Controller::recover`], [`next_escalation`] | `megasas_wait_for_outstanding()` |
//! | [`IrqHandle::take_irq`], [`Controller::on_irq`] | `clear_intr`, `megasas_deplete_reply_queue()` |
//!
//! ## The polled command channel
//!
//! MFI controllers run every internal command polled
//! (`megasas_issue_polled()`: `cmd_status = 0xFF`,
//! `MFI_FRAME_DONT_POST_IN_REPLY_QUEUE`, then `wait_and_poll()` on the
//! frame). The controller owns one frame of its own for them, so the
//! control path never shares the data path's frames or reply queue:
//! [`submit_dcmd`](Controller::submit_dcmd) and
//! [`poll_dcmd`](Controller::poll_dcmd) are the sync pair,
//! [`dcmd`](Controller::dcmd) the `async` wrapper.

use core::time::Duration;

use hw::bytes::DmaBytes;
use hw::time::{ms, s};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Hal, Mmio, PciKey, Segment, Sleep, lifecycle, log, wait,
};

use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::io::{Completion, Geometry, IoQueue, ReplyQueue, below_4g, fire, need_len};
use crate::quirks::{self, AdpReset, Board, Chip, ChipInfo, Quirks};
use crate::regs::{
    FwState, FwStatus, HostDiag, MFI_INIT_CLEAR_HANDSHAKE, MFI_INIT_HOTPLUG,
    MFI_INTR_FLAG_FIRMWARE_STATE_CHANGE, MFI_INTR_FLAG_REPLY_MESSAGE, MFI_RESET_FLAGS,
    MFI_STOP_ADP, OUTBOUND_DOORBELL_CLEAR, OUTBOUND_INTR_MASK, OUTBOUND_INTR_STATUS,
};
use crate::wire::dcmd::{
    self, CTRL_INFO_SIZE, LD_LIST_SIZE, LD_TARGETID_LIST_SIZE, MAX_LOGICAL_DRIVES,
    MR_DCMD_CTRL_CACHE_FLUSH, MR_DCMD_CTRL_GET_INFO, MR_DCMD_LD_GET_LIST, MR_DCMD_LD_LIST_QUERY,
    MR_DCMD_PD_LIST_QUERY, MR_FLUSH_CTRL_CACHE, MR_FLUSH_DISK_CACHE,
    MR_LD_QUERY_TYPE_EXPOSED_TO_HOST, MR_PD_QUERY_TYPE_EXPOSED_TO_HOST, PD_LIST_SIZE,
};
use crate::wire::frame::{FRAME_ALIGN, MEGAMFI_FRAME_SIZE, cmd, init_frame, off};
use crate::wire::{CtrlInfo, Dcmd, MfiStatus, SgeFormat, TargetSet};

/// Bytes of the controller's own frame: an INIT frame and its queue info.
pub const CONTROL_FRAME_BYTES: usize = 2 * MEGAMFI_FRAME_SIZE;

/// The context the control frame carries: no data-path tag
/// ([`crate::io::MAX_SLOTS`] and above) ever equals it.
pub const CONTROL_CONTEXT: u32 = 0xffff;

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
    /// (`megasas_wait_for_outstanding()`: `resetwaittime` = 180 s, one look
    /// a second).
    pub reset_wait: Bound,
    /// After the diagnostic write sequence (`msleep(1000)`).
    pub diag_settle: Duration,
    /// `DIAG_WRITE_ENABLE` (100 looks, `msleep(100)`).
    pub diag_write_enable: Bound,
    /// After setting `DIAG_RESET_ADAPTER` (`ssleep(10)`).
    pub diag_reset_settle: Duration,
    /// `DIAG_RESET_ADAPTER` to clear (1000 looks, `msleep(100)`).
    pub diag_reset: Bound,
    /// After an adapter reset, before the firmware is asked for READY
    /// (`process_fw_state_change_wq()`: 30 × `msleep(1000)`;
    /// `megasas_init_fw()`: `ssleep(30)`).
    pub ocr_settle: Duration,
    /// After an online controller reset in the recovery ladder (10 ×
    /// `msleep(500)`).
    pub ocr_quiesce: Duration,
    /// Before `MFI_STOP_ADP` (`megaraid_sas_kill_hba()`: `msleep(1000)`).
    pub kill_settle: Duration,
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
        diag_reset: Bound::new(s(100), ms(100)),
        ocr_settle: s(30),
        ocr_quiesce: s(5),
        kill_settle: s(1),
    };
}

/// Repeat counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Online controller resets before the adapter is killed
    /// (`megasas_wait_for_outstanding()`: "if (i == 3) goto kill_hba").
    pub ocr: u8,
    /// Times one command is reissued across resets before the adapter is
    /// killed (`megasas_issue_pending_cmds_again()`:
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

/// A rung of `megasas_wait_for_outstanding()`'s ladder.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing outstanding and the firmware not faulted: done.
    Done,
    /// An online controller reset ([`Controller::adapter_reset`]).
    AdapterReset,
    /// Stop the adapter ([`Controller::kill`]): OCR is disabled by the
    /// firmware or has been tried [`Retries::ocr`] times.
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

/// What `megasas_wait_for_outstanding()` decides from after its drain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RecoveryState {
    /// Commands still outstanding.
    pub outstanding: bool,
    /// The firmware state.
    pub fw: FwState,
    /// `ctrl_info.properties.OnOffProperties.disableOnlineCtrlReset`.
    pub ocr_disabled: bool,
    /// Online controller resets already done in this recovery.
    pub attempts: u8,
    /// [`Retries::ocr`].
    pub max_attempts: u8,
}

/// `megasas_wait_for_outstanding()` after its drain: done if nothing is
/// outstanding and the firmware has not faulted; else kill if OCR is
/// disabled or spent; else reset.
#[must_use]
pub const fn next_escalation(s: RecoveryState) -> Escalation {
    let faulted = matches!(s.fw, FwState::Fault);
    if !s.outstanding && !faulted {
        Escalation::Done
    } else if s.ocr_disabled || s.attempts >= s.max_attempts {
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
    /// The SGL format when the firmware does not take IEEE SGLs:
    /// `Sge64` on a 64-bit kernel (`IS_DMA64`), `Sge32` otherwise.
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
    /// INIT accepted: the firmware is OPERATIONAL, the reply queue is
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

/// What a firmware state change interrupt means.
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
    /// Completions were posted: reap the reply queue.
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
    /// reads all ones: [`Irq::gone`], nothing written.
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

/// The MFI controller: registers, its own polled frame, state.
pub struct Controller<M, D> {
    regs: M,
    frame: D,
    cfg: Config,
    chip: ChipInfo,
    state: State,
    detected: Detected,
    polled: Option<u8>,
    interrupts: bool,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach. Reads the firmware status; writes nothing. `frame` is the
    /// controller's own frame ([`CONTROL_FRAME_BYTES`], 256-byte aligned,
    /// below 4 GiB).
    pub fn new(regs: M, frame: D, cfg: Config) -> Result<Self> {
        let Some(chip) = ChipInfo::of(cfg.board.chip) else {
            return Err(Unsupported::Fusion {
                device: cfg.pci.id.device,
            }
            .into());
        };
        need_len(&frame, CONTROL_FRAME_BYTES)?;
        if !frame.bus_addr().is_aligned(FRAME_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: FRAME_ALIGN }.into());
        }
        below_4g(&frame)?;
        let status: FwStatus = regs.read(chip.status);
        if status.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(Self {
            regs,
            frame,
            cfg,
            chip,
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

    /// Give back the control frame.
    pub fn into_buffer(self) -> D {
        self.frame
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
    pub const fn chip(&self) -> &ChipInfo {
        &self.chip
    }
    /// What the firmware told us.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The register handle.
    #[must_use]
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// A clone of the register handle, for an [`IoQueue`].
    #[must_use]
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }

    /// The firmware status word (`read_fw_status_reg`).
    #[inline]
    #[must_use]
    pub fn fw_status(&self) -> FwStatus {
        self.regs.read(self.chip.status)
    }

    /// What an [`IoQueue`] needs: from the status word read at READY
    /// (`megasas_init_adapter_mfi()`), the SGL format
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
            chip: self.chip,
        }
    }

    /// The interrupt context's handle.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            chip: self.chip,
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

    // ----------------------------------------------------------------------
    // Interrupt control
    // ----------------------------------------------------------------------

    /// `disable_intr`. On QEMU a full mask also soft-resets the emulated
    /// firmware, which is why Linux masks only before INIT.
    pub fn disable_interrupts(&mut self) {
        self.regs.write(OUTBOUND_INTR_MASK, self.chip.disable_mask);
        let _flush: u32 = self.regs.read(OUTBOUND_INTR_MASK);
        self.interrupts = false;
    }

    /// `enable_intr`.
    pub fn enable_interrupts(&mut self) {
        if self.chip.enable_clears_doorbell {
            self.regs.write(OUTBOUND_DOORBELL_CLEAR, 0xffff_ffff);
        }
        if self.chip.enable_masks_first {
            self.regs.write(OUTBOUND_INTR_MASK, 0xffff_ffff);
        }
        self.regs.write(OUTBOUND_INTR_MASK, self.chip.enable_mask);
        let _flush: u32 = self.regs.read(OUTBOUND_INTR_MASK);
        self.interrupts = true;
    }

    /// Interrupts enabled (the firmware posts to the reply queue)?
    #[must_use]
    pub const fn interrupts_enabled(&self) -> bool {
        self.interrupts
    }

    // ----------------------------------------------------------------------
    // Handoff
    // ----------------------------------------------------------------------

    /// `megasas_init_fw()`'s handoff: bring the firmware to READY; if it
    /// will not come, reset the adapter (where the chip can), wait
    /// [`Timeouts::ocr_settle`] and try once more. Records the READY
    /// status word ([`geometry`](Self::geometry)).
    pub async fn make_ready<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        match self.transition_to_ready(hal, false).await {
            Ok(()) => {}
            Err(Error::Gone) => return Err(self.fail(hal, Error::Gone)),
            Err(e) => {
                if matches!(self.chip.reset, AdpReset::ConfigSpace) {
                    return Err(self.fail(hal, e));
                }
                log!(hal, Warn, "firmware not ready ({e}), resetting the adapter");
                if let Err(e) = self.adp_reset(hal).await {
                    return Err(self.fail(hal, e));
                }
                hal.sleep(self.cfg.timeouts.ocr_settle).await;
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
                    self.regs.write(
                        self.chip.init_doorbell,
                        MFI_INIT_CLEAR_HANDSHAKE | MFI_INIT_HOTPLUG,
                    );
                }
                FwState::BootMessagePending => {
                    self.regs.write(self.chip.init_doorbell, MFI_INIT_HOTPLUG);
                }
                FwState::Operational => {
                    self.disable_interrupts();
                    self.regs.write(self.chip.init_doorbell, MFI_RESET_FLAGS);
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
            let regs = &self.regs;
            let reg = self.chip.status;
            let before = abs;
            abs = wait::until(
                hal,
                Wait::FwState { state },
                self.cfg.timeouts.fw_state,
                || {
                    let now: FwStatus = regs.read(reg);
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

    /// Write `bytes` as the control frame and post it (`issue_dcmd`:
    /// `fire_cmd(frame, 0)`), fenced.
    fn post_polled<B: Barrier + ?Sized>(&mut self, b: &B, bytes: &[u8]) {
        self.frame.write_bytes(0, bytes);
        self.frame.sync_for_device(0, bytes.len());
        b.fence(Fence::DmaWrite);
        self.polled = Some(bytes[off::CMD]);
        fire(&self.regs, &self.chip, self.frame.bus_addr().0, 0);
    }

    /// Post a polled DCMD. Never waits; the status comes back through
    /// [`poll_dcmd`](Self::poll_dcmd). One at a time.
    pub fn submit_dcmd<B: Barrier + ?Sized>(&mut self, b: &B, d: &Dcmd) -> Result<()> {
        self.require(
            matches!(self.state, State::Initialized | State::Running) && self.polled.is_none(),
        )?;
        if let Some(seg) = d.data
            && seg.end() > 1 << 32
        {
            return Err(Invalid::AboveFourGiB.into());
        }
        let bytes = d.encode(CONTROL_CONTEXT);
        self.post_polled(b, &bytes);
        Ok(())
    }

    /// Has the polled command completed? `Some(status)` once its
    /// `cmd_status` leaves `0xFF` (then `Fence::DmaRead`, so its data may
    /// be read).
    pub fn poll_dcmd<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<MfiStatus> {
        self.polled?;
        self.frame.sync_for_cpu(off::CMD_STATUS, 1);
        let st = MfiStatus(self.frame.read_u8(off::CMD_STATUS));
        if st == MfiStatus::INVALID_STATUS {
            return None;
        }
        b.fence(Fence::DmaRead);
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
    /// timeout kills the adapter, as Linux does for MFI
    /// (`dcmd_timeout_ocr_possible()` → `KILL_ADAPTER`).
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

    /// `megasas_issue_init_mfi()`: mask interrupts, then post the INIT
    /// frame with the reply queue (from [`IoQueue::reset`]) polled.
    pub async fn init_firmware<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        reply: ReplyQueue,
    ) -> Result<()> {
        self.require(self.state == State::Ready && self.polled.is_none())?;
        let bytes = init_frame(
            CONTROL_CONTEXT,
            self.frame.bus_addr().0,
            &reply.queue_info(),
        );
        self.disable_interrupts();
        self.post_polled(hal, &bytes);
        let st = match self.wait_polled(hal).await {
            Ok(st) => st,
            Err(e) => return Err(self.fail(hal, e)),
        };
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
        lifecycle::enter(hal, &mut self.state, State::Initialized);
        Ok(())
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
        below_4g(buf)?;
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
    /// ([`CTRL_INFO_SIZE`] bytes, below 4 GiB). A failure kills the
    /// adapter, as Linux does.
    pub async fn ctrl_info<H: Hal + ?Sized, B: DmaBuffer>(
        &mut self,
        hal: &H,
        buf: &mut B,
    ) -> Result<CtrlInfo> {
        let d = Dcmd::new(MR_DCMD_CTRL_GET_INFO).with_mbox(0, 1);
        if self.read_dcmd(hal, d, buf, CTRL_INFO_SIZE).await?.is_none() {
            self.kill(hal).await;
            return Err(Fault::Dcmd {
                opcode: MR_DCMD_CTRL_GET_INFO,
                status: self.last_status(),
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
        MfiStatus(self.frame.read_u8(off::CMD_STATUS))
    }

    /// Enable interrupts: the firmware posts completions to the reply
    /// queue from now on (QEMU advances the producer only then). The end
    /// of `megasas_init_fw()`'s adapter bring-up.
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
        let d = Dcmd::new(MR_DCMD_LD_LIST_QUERY).with_mbox(0, MR_LD_QUERY_TYPE_EXPOSED_TO_HOST);
        if self
            .read_dcmd(hal, d, buf, LD_TARGETID_LIST_SIZE)
            .await?
            .is_some()
        {
            return Ok(
                dcmd::ld_targetid_list(&DmaBytes(&*buf), MAX_LOGICAL_DRIVES).unwrap_or_default()
            );
        }
        log!(hal, Info, "DCMD not supported by firmware - LD list query");
        let d = Dcmd::new(MR_DCMD_LD_GET_LIST);
        if self.read_dcmd(hal, d, buf, LD_LIST_SIZE).await?.is_some() {
            return Ok(dcmd::ld_list(&DmaBytes(&*buf), MAX_LOGICAL_DRIVES).unwrap_or_default());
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
    // Interrupts
    // ----------------------------------------------------------------------

    /// Apply an [`Irq`] (`megasas_deplete_reply_queue()`): on a firmware
    /// state change, read the state. Completions are the data path's
    /// ([`IoQueue::completions`]).
    pub fn on_irq(&mut self, irq: Irq) -> Health {
        if irq.gone() {
            return Health::Gone;
        }
        if !irq.fw_state_change() {
            return Health::Ok;
        }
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
    /// fails everything outstanding ([`IoQueue::abandon`]).
    pub async fn kill<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) {
        lifecycle::enter(hal, &mut self.state, State::Failed);
        self.polled = None;
        hal.sleep(self.cfg.timeouts.kill_settle).await;
        self.regs.write(self.chip.init_doorbell, MFI_STOP_ADP);
        if self.chip.chip == Chip::Skinny {
            let _flush: u32 = self.regs.read(self.chip.init_doorbell);
        }
    }

    /// `adp_reset`: `megasas_adp_reset_gen2()`'s diagnostic reset (gen2,
    /// skinny). xscale and ppc reset through configuration space, which
    /// is [`Unsupported::AdapterReset`].
    pub async fn adp_reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let AdpReset::Diag { seq, diag } = self.chip.reset else {
            return Err(Unsupported::AdapterReset.into());
        };
        let t = self.cfg.timeouts;
        for w in crate::regs::DIAG_WRITE_SEQUENCE {
            self.regs.write(seq, w);
        }
        hal.sleep(t.diag_settle).await;
        let d = wait::bit(
            hal,
            Wait::DiagWriteEnable,
            &self.regs,
            diag,
            HostDiag::WRITE_ENABLE,
            true,
            t.diag_write_enable,
        )
        .await?;
        log!(hal, Info, "adapter reset: host diag {:#x}", d.raw());
        self.regs.write(diag, d.with(HostDiag::RESET_ADAPTER, 1));
        hal.sleep(t.diag_reset_settle).await;
        wait::bit(
            hal,
            Wait::DiagReset,
            &self.regs,
            diag,
            HostDiag::RESET_ADAPTER,
            false,
            t.diag_reset,
        )
        .await?;
        Ok(())
    }

    /// An online controller reset (`process_fw_state_change_wq()`): mask
    /// interrupts, [`adp_reset`](Self::adp_reset), wait
    /// [`Timeouts::ocr_settle`], wait for READY (a FAULT is waited out),
    /// INIT again with the queue's indices zeroed, unmask, and post every
    /// outstanding command again (`megasas_issue_pending_cmds_again()`).
    /// Returns the tags reposted. Any failure leaves the controller
    /// [`State::Failed`].
    pub async fn adapter_reset<H: Hal + ?Sized, QM: Mmio, QD: DmaBuffer>(
        &mut self,
        hal: &H,
        q: &mut IoQueue<QM, QD>,
    ) -> Result<u64> {
        let r = self.adapter_reset_inner(hal, q).await;
        match r {
            Ok(tags) => Ok(tags),
            Err(e) => Err(self.fail(hal, e)),
        }
    }

    async fn adapter_reset_inner<H: Hal + ?Sized, QM: Mmio, QD: DmaBuffer>(
        &mut self,
        hal: &H,
        q: &mut IoQueue<QM, QD>,
    ) -> Result<u64> {
        log!(hal, Warn, "adapter reset: restarting firmware");
        let interrupts = self.interrupts || self.state == State::Running;
        self.disable_interrupts();
        self.polled = None;
        self.adp_reset(hal).await?;
        hal.sleep(self.cfg.timeouts.ocr_settle).await;
        self.transition_to_ready(hal, true).await?;
        lifecycle::enter(hal, &mut self.state, State::Ready);
        let rq = q.reset();
        self.init_firmware(hal, rq).await?;
        if interrupts {
            self.start(hal)?;
        }
        let tags = q.reissue(hal);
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
        RecoveryState {
            outstanding,
            fw: self.fw_status().state(),
            ocr_disabled: self.detected.ocr_disabled,
            attempts,
            max_attempts: self.cfg.retries.ocr,
        }
    }

    /// Reap `q` until nothing is outstanding or `bound` passes, handing
    /// each completion to `done`. Returns whether it drained.
    pub async fn drain<H: Hal + ?Sized, QM: Mmio, QD: DmaBuffer>(
        &mut self,
        hal: &H,
        q: &mut IoQueue<QM, QD>,
        bound: Bound,
        done: &mut impl FnMut(Completion),
    ) -> bool {
        wait::until(hal, Wait::Outstanding, bound, || {
            for c in q.completions(hal) {
                done(c);
            }
            (q.outstanding() == 0).then_some(())
        })
        .await
        .is_ok()
    }

    /// `megasas_wait_for_outstanding()`: drain for
    /// [`Timeouts::reset_wait`], then climb [`next_escalation`]'s ladder.
    /// With [`Recovery::Linux`] it performs each step (resets, then a
    /// final drain of [`Timeouts::ocr_quiesce`]; a kill fails every
    /// outstanding tag) and returns the last step taken
    /// ([`Escalation::Done`] on success); with [`Recovery::Manual`] it
    /// returns the next step without taking it. Completions found on the
    /// way go to `done`.
    pub async fn recover<H: Hal + ?Sized, QM: Mmio, QD: DmaBuffer>(
        &mut self,
        hal: &H,
        q: &mut IoQueue<QM, QD>,
        mut done: impl FnMut(Completion),
    ) -> Result<Escalation> {
        if self.state == State::Failed {
            return Err(Fault::Killed.into());
        }
        let t = self.cfg.timeouts;
        self.drain(hal, q, t.reset_wait, &mut done).await;
        let mut attempts = 0u8;
        loop {
            if self.fw_status().is_all_ones() {
                return Err(self.fail(hal, Error::Gone));
            }
            let step = next_escalation(self.recovery_state(q.outstanding() != 0, attempts));
            if self.cfg.recovery == Recovery::Manual || step == Escalation::Done {
                return Ok(step);
            }
            match step {
                Escalation::Done => unreachable!(),
                Escalation::KillAdapter => {
                    log!(
                        hal,
                        Error,
                        "killing adapter, {} commands outstanding",
                        q.outstanding().count_ones()
                    );
                    self.kill(hal).await;
                    q.abandon();
                    return Err(Fault::Killed.into());
                }
                Escalation::AdapterReset => {
                    attempts += 1;
                    if let Err(e) = self.adapter_reset(hal, q).await {
                        if matches!(e, Error::Gone) {
                            return Err(e);
                        }
                        self.kill(hal).await;
                        q.abandon();
                        return Err(e);
                    }
                    let quiesce = Bound::new(t.ocr_quiesce, t.reset_wait.poll.min(t.ocr_quiesce));
                    self.drain(hal, q, quiesce, &mut done).await;
                }
            }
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
    }
}
