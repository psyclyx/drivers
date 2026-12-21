//! Error handling: what Linux's interrupt handler records
//! (`ufshcd_check_errors()`, `ufshcd_update_uic_error()`) as a pure state
//! value, the decision `ufshcd_err_handler()` takes from it, and the
//! recovery itself as one `async fn` with no workqueue: abort what is
//! outstanding (`ufshcd_abort_all()`, `ufshcd_try_to_abort_task()`),
//! restore the power mode, or reset and restore the host and device
//! (`ufshcd_reset_and_restore()`, `ufshcd_host_reset_and_restore()`).
//!
//! With [`Recovery::Manual`] the handler takes
//! one step of the ladder and returns the next ([`Escalation`]), so the
//! caller decides whether to escalate; [`Recovery::Linux`]
//! climbs it as Linux does.
//!
//! ```text
//!   IRQ: irq = handle.take_irq(); if irq.errors() { wake the control task }
//!   control task: if ctrl.on_irq(irq) { ctrl.err_handler(hal, &mut transport, &mut dev, &mut tasks, &mut on_complete).await }
//! ```

use hw::Hal;
use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep, log};

use crate::ctrl::{Controller, LinkState, Recovery, State, Transport};
use crate::error::{Error, Fault, Wait};
use crate::queue::{Completion, DevCmdSlot, Queue, Tag};
use crate::quirks::DevQuirks;
use crate::regs::{
    self, REG_UIC_ERROR_CODE_DATA_LINK_LAYER, REG_UIC_ERROR_CODE_DME,
    REG_UIC_ERROR_CODE_NETWORK_LAYER, REG_UIC_ERROR_CODE_PHY_ADAPTER_LAYER,
    REG_UIC_ERROR_CODE_TRANSPORT_LAYER,
};
use crate::tmf::TaskList;
use crate::wire::uic::{attr, pwr_mode};
use crate::wire::upiu::{Header, tm_function, tm_response};
use crate::wire::utrd::ocs;

/// The software UIC error flags (`enum` in `ufshcd.c`:
/// `UFSHCD_UIC_DL_PA_INIT_ERROR` ...).
pub mod uic_err {
    /// `UFSHCD_UIC_DL_PA_INIT_ERROR`: fatal, needs a reset.
    pub const DL_PA_INIT: u32 = 1 << 0;
    /// `UFSHCD_UIC_DL_NAC_RECEIVED_ERROR`.
    pub const DL_NAC_RECEIVED: u32 = 1 << 1;
    /// `UFSHCD_UIC_DL_TCx_REPLAY_ERROR`.
    pub const DL_TCX_REPLAY: u32 = 1 << 2;
    /// `UFSHCD_UIC_NL_ERROR`.
    pub const NL: u32 = 1 << 3;
    /// `UFSHCD_UIC_TL_ERROR`.
    pub const TL: u32 = 1 << 4;
    /// `UFSHCD_UIC_DME_ERROR`.
    pub const DME: u32 = 1 << 5;
    /// `UFSHCD_UIC_PA_GENERIC_ERROR`: a LINERESET; the power mode may need
    /// restoring.
    pub const PA_GENERIC: u32 = 1 << 6;
}

/// The five UIC error code registers (each clears on read).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct UicErrors {
    /// `UECPA`.
    pub pa: u32,
    /// `UECDL`.
    pub dl: u32,
    /// `UECN`.
    pub nl: u32,
    /// `UECT`.
    pub tl: u32,
    /// `UECDME`.
    pub dme: u32,
}

impl UicErrors {
    /// Read (and so clear) all five, in Linux's order.
    pub fn read<M: Mmio>(m: &M) -> Self {
        Self {
            pa: m.read(REG_UIC_ERROR_CODE_PHY_ADAPTER_LAYER),
            dl: m.read(REG_UIC_ERROR_CODE_DATA_LINK_LAYER),
            nl: m.read(REG_UIC_ERROR_CODE_NETWORK_LAYER),
            tl: m.read(REG_UIC_ERROR_CODE_TRANSPORT_LAYER),
            dme: m.read(REG_UIC_ERROR_CODE_DME),
        }
    }

    /// `ufshcd_update_uic_error()` as a pure function: the software flags
    /// these registers mean. `nac_quirk` is
    /// `UFS_DEVICE_QUIRK_RECOVERY_FROM_DL_NAC_ERRORS`; `pwr_dme_set` says a
    /// `DME_SET` power mode change is in flight (its LINERESET is
    /// expected and ignored).
    #[must_use]
    pub const fn flags(&self, nac_quirk: bool, pwr_dme_set: bool) -> u32 {
        let mut f = 0;
        if self.pa & regs::UIC_LAYER_ERROR != 0
            && self.pa & regs::UIC_PHY_ADAPTER_LAYER_ERROR_CODE_MASK != 0
            && self.pa & regs::UIC_PHY_ADAPTER_LAYER_GENERIC_ERROR != 0
            && !pwr_dme_set
        {
            f |= uic_err::PA_GENERIC;
        }
        if self.dl & regs::UIC_LAYER_ERROR != 0
            && self.dl & regs::UIC_DATA_LINK_LAYER_ERROR_CODE_MASK != 0
        {
            if self.dl & regs::UIC_DATA_LINK_LAYER_ERROR_PA_INIT != 0 {
                f |= uic_err::DL_PA_INIT;
            } else if nac_quirk {
                if self.dl & regs::UIC_DATA_LINK_LAYER_ERROR_NAC_RECEIVED != 0 {
                    f |= uic_err::DL_NAC_RECEIVED;
                } else if self.dl & regs::UIC_DATA_LINK_LAYER_ERROR_TCX_REPLAY_TIMEOUT != 0 {
                    f |= uic_err::DL_TCX_REPLAY;
                }
            }
        }
        if self.nl & regs::UIC_LAYER_ERROR != 0
            && self.nl & regs::UIC_NETWORK_LAYER_ERROR_CODE_MASK != 0
        {
            f |= uic_err::NL;
        }
        if self.tl & regs::UIC_LAYER_ERROR != 0
            && self.tl & regs::UIC_TRANSPORT_LAYER_ERROR_CODE_MASK != 0
        {
            f |= uic_err::TL;
        }
        if self.dme & regs::UIC_LAYER_ERROR != 0 && self.dme & regs::UIC_DME_ERROR_CODE_MASK != 0 {
            f |= uic_err::DME;
        }
        f
    }
}

/// The sticky error state (`hba->saved_err`, `hba->saved_uic_err`,
/// `hba->force_reset`, the broken-link flag).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct ErrorState {
    /// `IS` error bits seen (`UFSHCD_ERROR_MASK` and the hibernate bits).
    pub saved_err: u32,
    /// [`uic_err`] flags seen.
    pub saved_uic_err: u32,
    /// A reset was requested.
    pub force_reset: bool,
    /// The link is broken.
    pub link_broken: bool,
}

/// The next step of the error handler's escalation ladder
/// (`ufshcd_err_handler()`'s branches): what [`ErrorState::next_step`]
/// decides, and what [`Controller::err_handler`] reports is left after a
/// [`Recovery::Manual`] step.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Escalation {
    /// Nothing to do.
    Nothing,
    /// Reset and restore the host and device.
    Reset,
    /// Abort what is outstanding; then, if `check_pwr_mode`, compare
    /// `PA_PWRMODE` with what was configured and restore it.
    Abort {
        /// A LINERESET was seen.
        check_pwr_mode: bool,
    },
}

impl ErrorState {
    /// `ufshcd_check_errors()` with the UIC registers already read: record
    /// `is`'s error bits and the UIC flags; returns whether the error
    /// handler must run (`queue_eh_work`). The controller handles automatic
    /// hibernation errors separately, after matching control completions.
    pub fn record(
        &mut self,
        is: u32,
        uic: Option<&UicErrors>,
        nac_quirk: bool,
        pwr_dme_set: bool,
    ) -> bool {
        let errors = regs::UFSHCD_ERROR_MASK & is;
        let mut queue = errors & regs::INT_FATAL_ERRORS != 0;
        let mut uic_error = 0;
        if errors & regs::UIC_ERROR != 0
            && let Some(u) = uic
        {
            uic_error = u.flags(nac_quirk, pwr_dme_set);
            if uic_error != 0 {
                queue = true;
            }
        }
        if queue {
            self.saved_err |= errors;
            self.saved_uic_err |= uic_error;
        }
        queue
    }

    /// `ufshcd_is_saved_err_fatal()`.
    #[must_use]
    pub const fn is_fatal(&self) -> bool {
        self.saved_uic_err & uic_err::DL_PA_INIT != 0
            || self.saved_err & (regs::INT_FATAL_ERRORS | regs::UFSHCD_UIC_HIBERN8_MASK) != 0
    }

    /// Would the handler go straight to a reset (`EH_SCHEDULED_FATAL`)?
    #[must_use]
    pub const fn needs_reset_now(&self) -> bool {
        self.force_reset || self.link_broken || self.is_fatal()
    }

    /// Is there anything to handle (`!ufshcd_err_handling_should_stop()`)?
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.saved_err != 0 || self.saved_uic_err != 0 || self.force_reset || self.link_broken
    }

    /// `ufshcd_err_handler()`'s decision after the DL NAC quirk check.
    #[must_use]
    pub const fn next_step(&self) -> Escalation {
        if !self.pending() {
            return Escalation::Nothing;
        }
        let nac_or_replay = self.saved_err & regs::UIC_ERROR != 0
            && self.saved_uic_err & (uic_err::DL_NAC_RECEIVED | uic_err::DL_TCX_REPLAY) != 0;
        if self.needs_reset_now() || nac_or_replay {
            return Escalation::Reset;
        }
        Escalation::Abort {
            check_pwr_mode: self.saved_uic_err & uic_err::PA_GENERIC != 0,
        }
    }
}

/// How a recovery ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Recovered {
    /// Nothing needed doing.
    Nothing,
    /// Outstanding requests were aborted (their completions went to the
    /// callback); no reset.
    Aborted,
    /// The power mode was restored after a LINERESET.
    PowerModeRestored,
    /// The host and device were reset and restored; every outstanding
    /// request was handed to the callback for requeueing.
    Reset,
}

/// What one [`err_handler`](Controller::err_handler) run did and what is
/// left: `next` is [`Escalation::Nothing`] once the errors are handled
/// (always, under [`Recovery::Linux`]); under [`Recovery::Manual`] it is
/// the step a further run would take.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Handled {
    /// The last thing done.
    pub recovered: Recovered,
    /// The next step, if errors remain.
    pub next: Escalation,
}

/// A completion for a request the controller dropped (reset, clear):
/// `OCS_INVALID_COMMAND_STATUS`, which [`crate::queue::outcome`] maps to
/// `Requeue` (Linux: `DID_REQUEUE` from `ufshcd_complete_requests(force)`).
#[must_use]
pub const fn dropped(tag: Tag) -> Completion {
    Completion {
        tag,
        ocs: ocs::INVALID_COMMAND_STATUS,
        header: Header {
            transaction_code: 0,
            flags: 0,
            lun: 0,
            task_tag: tag.0,
            iid: 0,
            command_set_type: 0,
            function: 0,
            response: 0,
            status: 0,
            ehs_length: 0,
            device_information: 0,
            data_segment_length: 0,
        },
        residual: 0,
    }
}

impl<M: Mmio, P> Controller<M, P> {
    /// Deliver every outstanding request whose completion is already there
    /// (`ufshcd_complete_requests()` before recovery).
    fn complete_done<B: Barrier + ?Sized, Q: Queue>(
        b: &B,
        q: &mut Q,
        on_complete: &mut impl FnMut(Completion),
    ) {
        for tag in q.outstanding() {
            if let Some(c) = q.take(b, tag) {
                on_complete(c);
            }
        }
    }

    /// `ufshcd_try_to_abort_task()`: QUERY TASK until the device says the
    /// command is pending (or it completed meanwhile), ABORT TASK, then
    /// clear it from the controller. The request's completion (or a
    /// [`dropped`] one) goes to `on_complete`.
    pub async fn abort_task<H, Q, TM, TD>(
        &self,
        hal: &H,
        q: &mut Q,
        tasks: &mut TaskList<TM, TD>,
        tag: Tag,
        on_complete: &mut impl FnMut(Completion),
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        Q: Queue,
        TM: Mmio,
        TD: DmaBuffer,
    {
        let t = *self.timeouts();
        if !q.outstanding().contains(tag) {
            return Err(crate::IssueError::NotReserved.into());
        }
        if q.try_nullify(hal, &t, tag).await? {
            q.release(tag);
            on_complete(dropped(tag));
            return Ok(());
        }
        let lun = q.lun(tag);
        let mut pending = false;
        for _ in 0..self.config().retries.abort_query {
            let resp = self
                .task_management(hal, tasks, lun, tag, tm_function::QUERY_TASK)
                .await?;
            if resp == tm_response::SUCCEEDED {
                // "cmd pending in the device"
                pending = true;
                break;
            } else if resp == tm_response::COMPL {
                // "cmd not pending in the device, check if it is in transition"
                if let Some(c) = q.take(hal, tag) {
                    on_complete(c);
                    return Ok(());
                }
                hal.sleep(t.abort_poll).await;
            } else {
                log!(hal, Error, "no response from device. tag = {}", tag.0);
                return Err(Fault::TaskManagement {
                    function: tm_function::QUERY_TASK,
                    response: resp,
                }
                .into());
            }
        }
        if !pending {
            return Err(Fault::Busy.into());
        }
        let resp = self
            .task_management(hal, tasks, lun, tag, tm_function::ABORT_TASK)
            .await?;
        if resp != tm_response::COMPL {
            return Err(Fault::TaskManagement {
                function: tm_function::ABORT_TASK,
                response: resp,
            }
            .into());
        }
        q.clear(hal, &t, tag).await?;
        if let Some(c) = q.take(hal, tag) {
            on_complete(c);
        } else {
            q.release(tag);
            on_complete(dropped(tag));
        }
        Ok(())
    }

    /// `ufshcd_abort_all()`: abort every outstanding request, then clear
    /// every outstanding task management request. Returns whether a reset
    /// is needed (an abort failed).
    pub async fn abort_all<H, Q, TM, TD>(
        &self,
        hal: &H,
        q: &mut Q,
        tasks: &mut TaskList<TM, TD>,
        on_complete: &mut impl FnMut(Completion),
    ) -> bool
    where
        H: Hal + ?Sized,
        Q: Queue,
        TM: Mmio,
        TD: DmaBuffer,
    {
        for tag in q.outstanding() {
            let r = self.abort_task(hal, q, tasks, tag, on_complete).await;
            if let Err(e) = r {
                log!(hal, Error, "Aborting tag {} failed: {}", tag.0, e);
                return true;
            }
        }
        let t = *self.timeouts();
        let out = tasks.outstanding();
        for slot in 0..8u8 {
            if out & (1 << slot) != 0 && tasks.clear(hal, &t, slot).await.is_err() {
                return true;
            }
        }
        Self::complete_done(hal, q, on_complete);
        false
    }

    /// `ufshcd_host_reset_and_restore()`: stop the controller, hand every
    /// outstanding request to `on_complete` as [`dropped`], enable, link
    /// startup, start the lists, re-initialise the device and restore the
    /// power mode.
    pub async fn host_reset_and_restore<H, T, D, TM, TD>(
        &mut self,
        hal: &H,
        t: &mut T,
        dev: &mut DevCmdSlot<D>,
        tasks: &mut TaskList<TM, TD>,
        on_complete: &mut impl FnMut(Completion),
    ) -> Result<(), Error>
    where
        P: crate::platform::Platform<H>,
        H: Hal + ?Sized,
        T: Transport,
        D: DmaBuffer,
        TM: Mmio,
        TD: DmaBuffer,
    {
        self.recover_resources(hal).await?;
        // linux: ufshcd_hba_stop() only logs a failure here.
        let r = self.stop(hal).await;
        hw::ignore(hal, Wait::HceDisable, r);
        for tag in t.on_stop() {
            on_complete(dropped(tag));
        }
        dev.forget();
        tasks.abort_all();
        tasks.set_running(false);
        self.enable(hal).await?;
        self.link_startup(hal).await?;
        self.make_operational(hal, t, tasks)?;
        self.init_device(hal, dev, t, false).await?;
        Ok(())
    }

    /// `ufshcd_reset_and_restore()`: up to [`Retries::host_reset`](crate::ctrl::Retries::host_reset)
    /// attempts of [`host_reset_and_restore`](Self::host_reset_and_restore),
    /// each starting from a clean error state; on failure the state is
    /// `Error` and the saved errors are put back.
    pub async fn reset_and_restore<H, T, D, TM, TD>(
        &mut self,
        hal: &H,
        t: &mut T,
        dev: &mut DevCmdSlot<D>,
        tasks: &mut TaskList<TM, TD>,
        on_complete: &mut impl FnMut(Completion),
    ) -> Result<(), Error>
    where
        P: crate::platform::Platform<H>,
        H: Hal + ?Sized,
        T: Transport,
        D: DmaBuffer,
        TM: Mmio,
        TD: DmaBuffer,
    {
        let mut saved = ErrorState::default();
        let mut r = Err(Fault::Dead.into());
        for _ in 0..self.config().retries.host_reset {
            saved.saved_err |= self.errors.saved_err;
            saved.saved_uic_err |= self.errors.saved_uic_err;
            self.errors = ErrorState::default();
            self.enter(hal, State::Reset);
            r = self
                .host_reset_and_restore(hal, t, dev, tasks, on_complete)
                .await;
            match &r {
                Ok(()) => break,
                Err(e) => log!(hal, Error, "Host init failed {}", e),
            }
            if matches!(r, Err(Error::Gone)) {
                break;
            }
        }
        if r.is_err() {
            self.enter(hal, State::Error);
            self.errors.saved_err |= saved.saved_err;
            self.errors.saved_uic_err |= saved.saved_uic_err;
        }
        r
    }

    /// `ufshcd_is_pwr_mode_restore_needed()`: does `PA_PWRMODE` differ from
    /// what was configured?
    async fn pwr_mode_restore_needed<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> bool {
        let Ok(mode) = self.dme_get(hal, attr::PA_PWRMODE).await else {
            return true;
        };
        let (rx, tx) = pwr_mode::decode(mode);
        rx != self.pwr_info().pwr_rx || tx != self.pwr_info().pwr_tx
    }

    /// `ufshcd_quirk_dl_nac_errors()`: with the DL NAC device quirk, a NAC
    /// alone is checked with a NOP OUT after 50 ms rather than reset.
    /// Returns whether error handling must go on.
    async fn dl_nac_check<H, Q, D>(&mut self, hal: &H, dev: &mut DevCmdSlot<D>, q: &mut Q) -> bool
    where
        H: Hal + ?Sized,
        Q: Queue,
        D: DmaBuffer,
    {
        let e = self.errors;
        if e.saved_err & (regs::CONTROLLER_FATAL_ERROR | regs::SYSTEM_BUS_FATAL_ERROR) != 0 {
            return true;
        }
        if e.saved_err & regs::DEVICE_FATAL_ERROR != 0
            || (e.saved_err & regs::UIC_ERROR != 0 && e.saved_uic_err & uic_err::DL_TCX_REPLAY != 0)
        {
            return true;
        }
        if e.saved_err & regs::UIC_ERROR != 0 && e.saved_uic_err & uic_err::DL_NAC_RECEIVED != 0 {
            hal.sleep(self.timeouts().dl_nac_wait).await;
            self.poll_errors();
            let e = self.errors;
            if e.saved_err & regs::INT_FATAL_ERRORS != 0
                || (e.saved_err & regs::UIC_ERROR != 0
                    && e.saved_uic_err & !uic_err::DL_NAC_RECEIVED != 0)
            {
                return true;
            }
            if self.verify_dev_init(hal, dev, q).await.is_err() {
                return true;
            }
            if self.errors.saved_uic_err == uic_err::DL_NAC_RECEIVED {
                self.errors.saved_err &= !regs::UIC_ERROR;
            }
            self.errors.saved_uic_err &= !uic_err::DL_NAC_RECEIVED;
            if self.errors.saved_uic_err == 0 {
                return false;
            }
        }
        true
    }

    /// One step of `ufshcd_err_handler()`: decide
    /// ([`ErrorState::next_step`]) and act: abort everything outstanding,
    /// restore the power mode after a LINERESET, or reset and restore.
    async fn err_step<H, T, D, TM, TD>(
        &mut self,
        hal: &H,
        t: &mut T,
        dev: &mut DevCmdSlot<D>,
        tasks: &mut TaskList<TM, TD>,
        on_complete: &mut impl FnMut(Completion),
        outcome: &mut Recovered,
    ) where
        P: crate::platform::Platform<H>,
        H: Hal + ?Sized,
        T: Transport,
        D: DmaBuffer,
        TM: Mmio,
        TD: DmaBuffer,
    {
        self.enter(hal, State::Reset);
        if !self.errors.pending() {
            self.enter(hal, State::Operational);
            return;
        }
        if self
            .dev_quirks()
            .contains(DevQuirks::RECOVERY_FROM_DL_NAC_ERRORS)
            && !self.errors.force_reset
            && !self.dl_nac_check(hal, dev, t).await
            && !self.errors.pending()
        {
            self.enter(hal, State::Operational);
            return;
        }
        let mut needs_reset = false;
        let mut needs_restore = false;
        let mut escalated = false;
        match self.errors.next_step() {
            Escalation::Nothing => {}
            Escalation::Reset => needs_reset = true,
            Escalation::Abort { check_pwr_mode } => {
                let mut skip = false;
                if check_pwr_mode {
                    self.errors.saved_uic_err &= !uic_err::PA_GENERIC;
                    if self.errors.saved_uic_err == 0 {
                        self.errors.saved_err &= !regs::UIC_ERROR;
                    }
                    needs_restore = self.pwr_mode_restore_needed(hal).await;
                    skip = self.errors.saved_err == 0 && !needs_restore;
                }
                if !skip {
                    needs_reset = self.abort_all(hal, t, tasks, on_complete).await;
                    escalated = needs_reset;
                    *outcome = Recovered::Aborted;
                    if !needs_reset && needs_restore {
                        let p = *self.pwr_info();
                        if self.config_pwr_mode(hal, &p, true).await.is_err() {
                            needs_reset = true;
                            escalated = true;
                        } else {
                            *outcome = Recovered::PowerModeRestored;
                        }
                    }
                }
            }
        }
        if needs_reset && escalated && self.config().recovery == Recovery::Manual {
            // The abort or the power-mode restore failed: the next rung is a
            // reset, which the caller takes (or not) with another call.
            self.errors.force_reset = true;
            return;
        }
        if needs_reset {
            self.errors.force_reset = false;
            match self
                .reset_and_restore(hal, t, dev, tasks, on_complete)
                .await
            {
                Ok(()) => *outcome = Recovered::Reset,
                Err(e) => log!(hal, Error, "reset and restore failed with err {}", e),
            }
        } else if self.state == State::Reset {
            self.enter(hal, State::Operational);
            if self.link == LinkState::Broken {
                self.link = LinkState::Active;
            }
        }
    }

    /// `ufshcd_err_handler()` without the workqueue: deliver completions
    /// already there, then take steps of the escalation ladder
    /// ([`ErrorState::next_step`]): abort everything outstanding, restore
    /// the power mode after a LINERESET, or reset and restore. Every
    /// request that finishes or is dropped along the way goes to
    /// `on_complete`.
    ///
    /// Under [`Recovery::Linux`] it runs up to
    /// [`Retries::err_handler`](crate::ctrl::Retries::err_handler) steps
    /// and ends `Operational` or `Error`. Under [`Recovery::Manual`] it
    /// runs one and returns the next ([`Handled::next`]); the state is
    /// `EhScheduled*` while errors remain.
    pub async fn err_handler<H, T, D, TM, TD>(
        &mut self,
        hal: &H,
        t: &mut T,
        dev: &mut DevCmdSlot<D>,
        tasks: &mut TaskList<TM, TD>,
        on_complete: &mut impl FnMut(Completion),
    ) -> Result<Handled, Error>
    where
        P: crate::platform::Platform<H>,
        H: Hal + ?Sized,
        T: Transport,
        D: DmaBuffer,
        TM: Mmio,
        TD: DmaBuffer,
    {
        if self.state == State::Error {
            return Err(Fault::Dead.into());
        }
        self.recover_resources(hal).await?;
        log!(
            hal,
            Info,
            "err_handler started; saved_err = {:#x}; saved_uic_err = {:#x}; force_reset = {}",
            self.errors.saved_err,
            self.errors.saved_uic_err,
            self.errors.force_reset
        );
        let mut recovered = Recovered::Nothing;
        if !self.errors.pending() {
            self.enter(hal, State::Operational);
            return Ok(Handled {
                recovered,
                next: Escalation::Nothing,
            });
        }
        Self::complete_done(hal, t, on_complete);
        let steps = match self.config().recovery {
            Recovery::Linux => self.config().retries.err_handler,
            Recovery::Manual => 1,
        };
        for _ in 0..steps {
            self.err_step(hal, t, dev, tasks, on_complete, &mut recovered)
                .await;
            if matches!(self.state, State::Operational | State::Error) {
                break;
            }
        }
        let mut next = Escalation::Nothing;
        if !matches!(self.state, State::Operational | State::Error) {
            if self.config().recovery == Recovery::Manual && self.errors.pending() {
                next = self.errors.next_step();
                self.schedule_eh();
            } else {
                self.enter(hal, State::Error);
            }
        }
        if self.state == State::Error {
            Err(Fault::Dead.into())
        } else {
            Ok(Handled { recovered, next })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uic_flags_follow_linux() {
        let lr = UicErrors {
            pa: 0x8000_0010,
            ..UicErrors::default()
        };
        assert_eq!(lr.flags(false, false), uic_err::PA_GENERIC);
        assert_eq!(
            lr.flags(false, true),
            0,
            "LINERESET during a DME_SET power change"
        );
        let lane = UicErrors {
            pa: 0x8000_0001,
            ..UicErrors::default()
        };
        assert_eq!(lane.flags(false, false), 0);
        let init = UicErrors {
            dl: 0x8000_2000,
            ..UicErrors::default()
        };
        assert_eq!(init.flags(false, false), uic_err::DL_PA_INIT);
        let nac = UicErrors {
            dl: 0x8000_0001,
            ..UicErrors::default()
        };
        assert_eq!(nac.flags(false, false), 0);
        assert_eq!(nac.flags(true, false), uic_err::DL_NAC_RECEIVED);
        let all = UicErrors {
            pa: 0,
            dl: 0,
            nl: 0x8000_0001,
            tl: 0x8000_0001,
            dme: 0x8000_0001,
        };
        assert_eq!(
            all.flags(false, false),
            uic_err::NL | uic_err::TL | uic_err::DME
        );
        assert_eq!(
            UicErrors {
                nl: 1,
                ..UicErrors::default()
            }
            .flags(false, false),
            0
        );
    }

    #[test]
    fn plans() {
        let mut s = ErrorState::default();
        assert_eq!(s.next_step(), Escalation::Nothing);
        assert!(!s.record(regs::UTP_TRANSFER_REQ_COMPL, None, false, false));
        assert!(s.record(regs::CONTROLLER_FATAL_ERROR, None, false, false));
        assert_eq!(s.next_step(), Escalation::Reset);
        let mut s = ErrorState::default();
        let tl = UicErrors {
            tl: 0x8000_0001,
            ..UicErrors::default()
        };
        assert!(s.record(regs::UIC_ERROR, Some(&tl), false, false));
        assert_eq!(
            s.next_step(),
            Escalation::Abort {
                check_pwr_mode: false
            }
        );
        let mut s = ErrorState::default();
        let lr = UicErrors {
            pa: 0x8000_0010,
            ..UicErrors::default()
        };
        assert!(s.record(regs::UIC_ERROR, Some(&lr), false, false));
        assert_eq!(
            s.next_step(),
            Escalation::Abort {
                check_pwr_mode: true
            }
        );
        // A UE with no meaningful code does not queue the handler.
        let mut s = ErrorState::default();
        assert!(!s.record(regs::UIC_ERROR, Some(&UicErrors::default()), false, false));
        assert!(!s.pending());
        let s = ErrorState {
            link_broken: true,
            ..ErrorState::default()
        };
        assert_eq!(s.next_step(), Escalation::Reset);
        let s = ErrorState {
            saved_err: regs::UIC_ERROR,
            saved_uic_err: uic_err::DL_NAC_RECEIVED,
            ..ErrorState::default()
        };
        assert_eq!(s.next_step(), Escalation::Reset);
        assert!(!s.needs_reset_now());
    }

    #[test]
    fn dropped_requeues() {
        assert_eq!(
            dropped(Tag(3)).outcome(crate::quirks::Quirks::NONE),
            crate::queue::Outcome::Requeue { ocs: 0xF }
        );
    }
}
