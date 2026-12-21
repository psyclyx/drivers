//! linux: msm_restart_prepare, deassert_ps_hold, do_msm_poweroff.
//! Preparation can be rolled back up to the first deassert call.
use crate::{
    Causes, Error, Fault, Invalid, Mode, Pmic, Request, Result, Storage, Trigger, Unsupported,
    Wait,
    pon::{self, Saved},
    regs::{PS_HOLD, RESTART_REASON, WD_RST_S2_CTL2},
    wire,
};
use core::{convert::Infallible, time::Duration};
use hw::{
    Diag, Fence, Hal, Instant, Mmio, Sleep,
    lifecycle::enter,
    time::{s, us},
    wait::delay,
};
use nvmem::Writer;
use spmi::{Peripheral, Spmi};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No I/O.
    Attached,
    /// Reading the firmware configuration.
    Probing,
    /// Prepared for requests.
    Running,
    /// Updating PMIC settings.
    Preparing,
    /// All fields confirmed.
    Armed,
    /// Restoring prior settings.
    Restoring,
    /// Terminal operation in progress.
    Issuing,
    /// PS_HOLD deasserted.
    Issued,
    /// Released without a power transition.
    Stopped,
    /// Probe or terminal operation failed.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Probing => Handoff,
        Running => Running,
        Preparing => Configured,
        Armed => Configured,
        Restoring => Handoff,
        Issuing => Reset,
        Issued => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Power transition delays.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// PON reset disable to action change.
    pub settle: Duration,
    /// Maximum wait before returning control to another power handler.
    pub shutdown: Duration,
}

impl Timeouts {
    /// linux: qpnp_pon_reset_config, do_msm_restart.
    pub const LINUX: Self = Self {
        settle: us(500),
        shutdown: s(10),
    };
}
/// The primary system reset page comes first, followed by secondaries.
#[derive(Clone, Copy, Debug)]
pub struct Config<const N: usize> {
    /// PON routes in programming order.
    pub pmics: [Pmic; N],
    /// Physical delays.
    pub timeouts: Timeouts,
}
impl Config<1> {
    /// One unmodified route.
    #[must_use]
    pub const fn single(page: Peripheral) -> Self {
        Self {
            pmics: [Pmic::new(page)],
            timeouts: Timeouts::LINUX,
        }
    }
}
/// One reset sequencer. Both MMIO resources start at zero in their
/// own register windows. The SPMI and firmware transports are borrowed.
pub struct Controller<M, W, const N: usize> {
    hold: M,
    imem: M,
    storage: Storage<W>,
    cfg: Config<N>,
    state: State,
    saved: [Saved; N],
    request: Option<Request>,
    imem_old: u32,
    stored_old: u8,
    expires: Instant,
}
impl<M: Mmio, W, const N: usize> Controller<M, W, N> {
    /// Attach. No register or firmware access.
    pub fn new(hold: M, imem: M, storage: Storage<W>, cfg: Config<N>) -> Result<Self> {
        if N == 0
            || cfg
                .pmics
                .iter()
                .enumerate()
                .any(|(i, p)| cfg.pmics[..i].iter().any(|x| x.page == p.page))
        {
            return Err(Invalid::Pmic.into());
        }
        Ok(Self {
            hold,
            imem,
            storage,
            cfg,
            state: State::Attached,
            saved: [Saved::EMPTY; N],
            request: None,
            imem_old: 0,
            stored_old: 0,
            expires: Instant::ZERO,
        })
    }
    /// Current progress.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Active operation, including an interrupted preparation.
    #[must_use]
    pub const fn request(&self) -> Option<Request> {
        self.request
    }
    /// Whether there is a persistent restart reason field.
    #[must_use]
    pub const fn persistent(&self) -> bool {
        self.storage.present()
    }
    /// Release both mappings and the reason provider. Stop the controller
    /// first when detaching without a reset.
    pub fn into_parts(self) -> (M, M, Storage<W>) {
        (self.hold, self.imem, self.storage)
    }
    /// Identify and snapshot all routes before modifying any of them.
    pub async fn start<B: Spmi + ?Sized>(
        &mut self,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Probing | State::Stopped | State::Failed
        ) || self.request.is_some()
        {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Probing);
        for (slot, &pmic) in self.saved.iter_mut().zip(&self.cfg.pmics) {
            match Saved::probe(b, h, pmic).await {
                Ok(v) => *slot = v,
                Err(e) => {
                    enter(h, &mut self.state, State::Failed);
                    return Err(e);
                }
            }
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    fn gen2(&self, index: usize) -> Result<Peripheral> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let saved = self.saved.get(index).ok_or(Invalid::Index)?;
        if !saved.gen2() {
            return Err(Unsupported::Gen3.into());
        }
        Ok(self.cfg.pmics[index].page)
    }
    /// Read present Gen2 power and reset latches.
    pub async fn causes<B: Spmi + ?Sized>(
        &self,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        index: usize,
    ) -> Result<Causes> {
        Causes::read(b, h, self.gen2(index)?).await
    }
    /// Update a primary power-on trigger. This persists across controller
    /// detach and is independent of reset preparation.
    pub async fn trigger<B: Spmi + ?Sized>(
        &mut self,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        source: Trigger,
        enable: bool,
    ) -> Result<()> {
        let (reg, mask) = source.field();
        pon::update(
            b,
            h,
            self.gen2(0)?,
            reg,
            mask,
            if enable { mask } else { 0 },
        )
        .await
    }
    /// Route a Gen2 PMIC watchdog reset. Keep the watchdog running
    /// under its separate owner. linux: qpnp_pon_wd_config.
    pub async fn watchdog<B: Spmi + ?Sized>(
        &mut self,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        enable: bool,
    ) -> Result<()> {
        pon::update(
            b,
            h,
            self.gen2(0)?,
            WD_RST_S2_CTL2,
            0x80,
            if enable { 0x80 } else { 0 },
        )
        .await
    }
    fn read_imem(&self) -> Result<u32> {
        match self.imem.read(RESTART_REASON) {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    fn write_imem(&self, word: u32) -> Result<()> {
        self.imem.write(RESTART_REASON, word);
        if self.read_imem()? != word {
            return Err(Fault::Imem.into());
        }
        Ok(())
    }
    /// Configure every reset route and the requested reason. All writes
    /// are verified before arming. A failed or dropped operation may be
    /// repeated with the same request, or undone with [Self::cancel].
    pub async fn prepare<B: Spmi + ?Sized>(
        &mut self,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        request: Request,
    ) -> Result<()>
    where
        W: Writer<B>,
    {
        match self.state {
            State::Running => {
                if request.mode == Mode::Shutdown && request.reason.is_some() {
                    return Err(Invalid::Request.into());
                }
                if self.cfg.pmics[0].hold.action(request.mode).is_none() {
                    return Err(Invalid::Route.into());
                }
                if request.reason.is_some() {
                    self.imem_old = self.read_imem()?;
                    self.stored_old = self.storage.read(b, h).await?;
                }
                self.request = Some(request);
                enter(h, &mut self.state, State::Preparing);
            }
            State::Preparing if self.request == Some(request) => {}
            State::Armed if self.request == Some(request) => return Ok(()),
            _ => return Err(Invalid::State.into()),
        }
        for (&saved, &pmic) in self.saved.iter().zip(&self.cfg.pmics) {
            saved
                .program(b, h, pmic, Some(request.mode), self.cfg.timeouts.settle)
                .await?;
        }
        if let Some(reason) = request.reason {
            self.write_imem(reason.imem())?;
            self.storage.set(b, h, reason.stored()).await?;
        }
        enter(h, &mut self.state, State::Armed);
        Ok(())
    }
    /// Restore the firmware settings after cancellation. Recover transport
    /// errors first. A failed rollback may be restarted from the beginning.
    pub async fn cancel<B: Spmi + ?Sized>(
        &mut self,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()>
    where
        W: Writer<B>,
    {
        match self.state {
            State::Running => return Ok(()),
            State::Preparing | State::Armed | State::Restoring => {}
            _ => return Err(Invalid::State.into()),
        }
        enter(h, &mut self.state, State::Restoring);
        for (&saved, &pmic) in self.saved.iter().zip(&self.cfg.pmics).rev() {
            saved
                .program(b, h, pmic, None, self.cfg.timeouts.settle)
                .await?;
        }
        if self.request.is_some_and(|r| r.reason.is_some()) {
            self.storage.set(b, h, self.stored_old).await?;
            self.write_imem(self.imem_old)?;
        }
        self.request = None;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Detach without issuing a reset.
    pub async fn stop<B: Spmi + ?Sized>(
        &mut self,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()>
    where
        W: Writer<B>,
    {
        self.cancel(b, h).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Start the irreversible operation. Firmware is called first, then
    /// the direct register is written if execution continues. The controller
    /// cannot be rearmed even after an uncertain transport failure.
    pub async fn issue<S: scm::Scm + ?Sized>(
        &mut self,
        service: &mut S,
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        if self.state != State::Armed {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Issuing);
        h.fence(Fence::Full);
        let result = scm::invoke(service, h, &wire::deassert()).await;
        if matches!(result, Err(scm::Error::Gone)) {
            enter(h, &mut self.state, State::Failed);
            return Err(Error::Gone);
        }
        // linux: deassert_ps_hold writes the direct register even after
        // a firmware error. A1 is not a service status for this operation.
        hw::ignore(h, Wait::Firmware, result);
        h.fence(Fence::DmaWrite);
        self.hold.write(PS_HOLD, 0);
        self.expires = h.now().saturating_add(self.cfg.timeouts.shutdown);
        enter(h, &mut self.state, State::Issued);
        Ok(())
    }
    /// Allow time for power loss. Execution past the deadline means
    /// PS_HOLD failed to reset the system. A retry keeps the deadline.
    pub async fn wait(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<Infallible> {
        if self.state != State::Issued {
            return Err(Invalid::State.into());
        }
        delay(h, self.expires.since(h.now())).await;
        enter(h, &mut self.state, State::Failed);
        Err(Fault::Returned.into())
    }
}
