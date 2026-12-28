//! EUD handoff and event service.
//! linux: drivers/soc/qcom/eud.c msm_eud_probe, disable_eud,
//! handle_eud_irq, pet_eud and msm_eud_suspend.
use crate::{Cable, Change, Error, Fault, Invalid, Result, regs as r};
use core::time::Duration;
use hw::{
    Diag, Fence, Hal, Kind, Mmio, Reg,
    error::BusError,
    lifecycle::{Votes, enter},
    time::us,
    wait,
};
use scm::{Scm, io};

/// Attachment recovery timing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Minimum time to leave the software attachment bit low.
    pub detach: Duration,
}
impl Timeouts {
    /// linux: eud.c pet_eud.
    pub const LINUX: Self = Self { detach: us(100) };
}
/// Per-instance local and protected controls. Addresses are physical
/// firmware arguments, never CPU pointers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Local interrupt mask register byte offset.
    pub mask: usize,
    /// Optional MODE_MGR2 EUD_EN2 word managed by secure firmware.
    pub manager: Option<u64>,
    /// Optional TCSR check request word.
    pub check: Option<u64>,
    /// Maintain an AHB2PHY clock vote while awake.
    pub clock: bool,
    /// Set the enable delay counter before looking at the route.
    /// linux: eud.c msm_eud_probe, `EUD_CHIKNBIT_EN_DEL_CNTR`.
    pub enable_delay: bool,
    /// UTMI switch delay for an active route, at least 28. Without one
    /// the reset value stays. linux: eud.c set_eud_utmi_switch_delay.
    pub utmi_delay: Option<u16>,
    /// Recovery timing.
    pub timeouts: Timeouts,
}
impl Config {
    /// Standard local bank, no secure words and an always-on bus.
    pub const DIRECT: Self = Self {
        mask: r::INT1_EN_MASK.offset,
        manager: None,
        check: None,
        clock: false,
        enable_delay: false,
        utmi_delay: None,
        timeouts: Timeouts::LINUX,
    };
    /// OnePlus 15 device tree, `qcom,msm-eud@88e0000`: the mode manager is
    /// protected, the UTMI switch delay is 0xff and no clock is listed.
    pub const SM8850: Self = Self {
        manager: Some(0x088e_2000),
        enable_delay: true,
        utmi_delay: Some(0xff),
        ..Self::DIRECT
    };
    /// Check locations, protected aliases and timing without I/O.
    pub fn valid(self) -> bool {
        (r::INT1_EN_MASK.offset..r::INT_STATUS_1.offset).contains(&self.mask)
            && self.mask.is_multiple_of(4)
            && self
                .manager
                .is_none_or(|a| a.is_multiple_of(4) && Some(a) != self.check)
            && self.check.is_none_or(|a| a.is_multiple_of(4))
            && self.utmi_delay.is_none_or(|delay| delay >= 28)
            && self.timeouts.detach >= Timeouts::LINUX.detach
    }
}
/// Result of sampling the active mux.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Route {
    /// Firmware owns the transceiver. Keep the PHY online.
    Firmware(Cable),
    /// USB may claim the PHY through the normal controller.
    Usb,
}
/// Exclusive ownership state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed without I/O.
    Attached,
    /// Acquiring the clock or observing firmware ownership.
    Starting,
    /// No firmware route was observed or it was released.
    Bypass,
    /// Receiving mux and charger events.
    Running,
    /// Host IRQ masked and configuration clock released.
    Suspended,
    /// Committed to returning the mux. Retry release until verified.
    Releasing,
    /// Committed to removing the listener.
    Stopping,
    /// No resources held. The host must resample the route at restart.
    Stopped,
}
hw::staged! {State{
    Attached=>Attached,Starting=>Handoff,Bypass=>Configured,Running=>Running,
    Suspended=>Stopped,Releasing=>Handoff,Stopping=>Stopped,Stopped=>Stopped,
}}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Recovery {
    Idle,
    Pending,
    Low,
}

/// Acknowledged cable changes tagged with a listener epoch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    epoch: u64,
    change: Change,
}
impl Irq {
    /// True for an interrupt owned by the cable listener.
    pub const fn pending(self) -> bool {
        self.change.pending()
    }
}
/// Cloneable, allocation-free interrupt reader. Use a single serialized
/// caller for pulse acknowledgement.
#[derive(Clone)]
pub struct IrqHandle<M> {
    mmio: M,
    mask: Reg<u32>,
    epoch: u64,
}
fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    let value = m.read(reg);
    if value == u32::MAX {
        Err(Error::Gone)
    } else {
        Ok(value)
    }
}
fn set(m: &impl Mmio, reg: Reg<u32>, mask: u32, value: u32) -> Result<()> {
    let v = read(m, reg)?;
    let wanted = (v & !mask) | (value & mask);
    if v != wanted {
        m.write(reg, wanted);
        if read(m, reg)? & mask != wanted & mask {
            return Err(Fault::Readback(reg.offset).into());
        }
    }
    Ok(())
}
// Read a stable register between the two posted writes. The pulse registers
// need not themselves be readable.
fn ack(m: &impl Mmio, clear: Reg<u32>) -> Result<()> {
    m.write(clear, 1);
    read(m, r::INT_STATUS_1)?;
    m.write(clear, 0);
    Ok(())
}
fn take(m: &impl Mmio, mask: Reg<u32>, epoch: u64) -> Result<Irq> {
    let enabled = read(m, mask)?;
    let status = read(m, r::INT_STATUS_1)?;
    let owned = enabled & status & r::events();
    if owned & r::Interrupt::VBUS.mask() != 0 {
        ack(m, r::VBUS_INT_CLR)?;
    }
    if owned & r::Interrupt::CHGR.mask() != 0 {
        ack(m, r::CHGR_INT_CLR)?;
    }
    // Sampling after the pulses also captures a new level appearing
    // between the status snapshot and its acknowledgement.
    let control = if owned == 0 {
        0
    } else {
        read(m, r::CTL_OUT_1)?
    };
    Ok(Irq {
        epoch,
        change: Change::decode(status, enabled, control),
    })
}
impl<M: Mmio> IrqHandle<M> {
    /// Snapshot and acknowledge cable sources without a HAL or waits.
    /// Defer recovery to the owner before unmasking a level interrupt.
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.mmio, self.mask, self.epoch)
    }
}

fn secure_error(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Secure(k).into(),
    }
}
// linux: drivers/firmware/qcom_scm-smc.c __qcom_scm_io_readl and
// __qcom_scm_io_writel. The return status is the SCM transport status.
// Read data is in the first result register.
async fn load(s: &mut (impl Scm + ?Sized), h: &(impl Hal + ?Sized), address: u64) -> Result<u32> {
    let word = io::read32(s, h, address).await.map_err(secure_error)?;
    if word == u32::MAX {
        Err(Error::Gone)
    } else {
        Ok(word)
    }
}
/// Single owner of the cable interrupt, resource votes and mux handoff.
pub struct Controller<M> {
    mmio: M,
    cfg: Config,
    state: State,
    epoch: u64,
    saved: Option<u32>,
    route: Option<Route>,
    votes: Votes,
    recovery: Recovery,
}
impl<M: Mmio> Controller<M> {
    /// Validate configuration. No hardware or monitor access.
    pub fn new(mmio: M, cfg: Config) -> Result<Self> {
        if !cfg.valid() {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            mmio,
            cfg,
            state: State::Attached,
            epoch: 0,
            saved: None,
            route: None,
            votes: Votes::new(),
            recovery: Recovery::Idle,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last verified route, including a held route during suspend.
    /// Treat an unknown route as reserved.
    pub const fn route(&self) -> Option<Route> {
        self.route
    }
    /// Return the local mapping after stop or isolation.
    pub fn into_inner(self) -> M {
        self.mmio
    }
    fn mask(&self) -> Reg<u32> {
        Reg::new(self.cfg.mask)
    }
    fn next_epoch(&mut self) {
        self.epoch = self.epoch.wrapping_add(1);
    }
    async fn vote(
        &mut self,
        clock: &mut impl AsyncFnMut(bool) -> bool,
        enable: bool,
    ) -> Result<()> {
        if self.cfg.clock
            && !self
                .votes
                .set(0, enable, async || clock(enable).await)
                .await
        {
            return Err(Fault::Clock(enable).into());
        }
        Ok(())
    }
    async fn begin(
        &mut self,
        h: &(impl Diag + ?Sized),
        clock: &mut impl AsyncFnMut(bool) -> bool,
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Starting
        ) || self.saved.is_some()
        {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Starting);
        self.vote(clock, true).await
    }
    fn delay_enable(&self) {
        if self.cfg.enable_delay {
            self.mmio.write(r::EN_DEL_CNTR, 1);
        }
    }
    fn adopt(&mut self, h: &(impl Diag + ?Sized), enabled: bool) -> Result<Route> {
        let (state, route) = if enabled {
            let mask = self.mask();
            self.saved = Some(read(&self.mmio, mask)? & r::events());
            if let Some(delay) = self.cfg.utmi_delay {
                self.mmio.write(r::UTMI_DELAY_MSB, delay >> 8);
                self.mmio.write(r::UTMI_DELAY_LSB, delay & 0xff);
            }
            set(&self.mmio, mask, r::events(), r::events())?;
            (State::Running, Route::Firmware(Cable::HANDOFF))
        } else {
            (State::Bypass, Route::Usb)
        };
        self.next_epoch();
        self.route = Some(route);
        enter(h, &mut self.state, state);
        Ok(route)
    }
    /// Observe boot firmware's route, enabling cable notifications only
    /// when active. The optional clock callback changes one vote atomically.
    /// On an interrupted start, retry this call or use [`Self::stop`].
    /// Reconcile pending clock requests idempotently on the next call.
    /// Monitor denials never fall back to an unprotected access.
    pub async fn start(
        &mut self,
        h: &(impl Hal + ?Sized),
        s: &mut (impl Scm + ?Sized),
        clock: &mut impl AsyncFnMut(bool) -> bool,
    ) -> Result<Route> {
        self.begin(h, clock).await?;
        if let Some(check) = self.cfg.check {
            io::write32(s, h, check, 1).await.map_err(secure_error)?;
        }
        self.delay_enable();
        let word = if let Some(manager) = self.cfg.manager {
            load(s, h, manager).await?
        } else {
            read(&self.mmio, r::CSR_EUD_EN)?
        };
        self.adopt(h, word & 1 != 0)
    }
    /// Local-only variant for hardware without protected registers.
    pub async fn start_local(
        &mut self,
        h: &(impl Diag + ?Sized),
        clock: &mut impl AsyncFnMut(bool) -> bool,
    ) -> Result<Route> {
        if self.cfg.manager.is_some() || self.cfg.check.is_some() {
            return Err(Invalid::Config.into());
        }
        self.begin(h, clock).await?;
        self.delay_enable();
        let enabled = read(&self.mmio, r::CSR_EUD_EN)? & 1 != 0;
        self.adopt(h, enabled)
    }

    /// Borrow the active listener epoch for a split handler.
    pub fn irq_handle(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(IrqHandle {
            mmio: self.mmio.clone(),
            mask: self.mask(),
            epoch: self.epoch,
        })
    }
    /// Poll the same interrupt snapshot in a single-owner system.
    pub fn take_irq(&self) -> Result<Irq> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        take(&self.mmio, self.mask(), self.epoch)
    }
    /// Merge one acknowledged sample and return the independent changes.
    /// If [`Change::recovery`] is set keep the host interrupt masked until
    /// [`Self::service`] completes.
    pub fn on_irq(&mut self, irq: Irq) -> Result<Change> {
        if irq.epoch != self.epoch {
            return Err(Invalid::Epoch.into());
        }
        let (State::Running, Some(Route::Firmware(old))) = (self.state, self.route) else {
            return Err(Invalid::State.into());
        };
        self.route = Some(Route::Firmware(old.apply(irq.change)));
        if irq.change.recovery && self.recovery == Recovery::Idle {
            self.recovery = Recovery::Pending;
        }
        Ok(irq.change)
    }
    /// Attachment restoration remains outstanding, including a cancelled delay.
    pub const fn pending(&self) -> bool {
        !matches!(self.recovery, Recovery::Idle)
    }
    /// Respond to a safe-mode notification with the required attachment
    /// edge. On cancellation the next call observes the entire low interval.
    pub async fn service(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if !self.pending() {
            return Ok(());
        }
        if self.recovery == Recovery::Pending && read(&self.mmio, r::SW_ATTACH_DET)? & 1 != 0 {
            self.recovery = Recovery::Low;
        }
        if self.recovery == Recovery::Low {
            set(&self.mmio, r::SW_ATTACH_DET, 1, 0)?;
            h.fence(Fence::Full);
            wait::delay(h, self.cfg.timeouts.detach).await;
        }
        set(&self.mmio, r::SW_ATTACH_DET, 1, 1)?;
        h.fence(Fence::Full);
        self.recovery = Recovery::Idle;
        Ok(())
    }

    /// Gate the optional clock while the host can wake on this IRQ.
    pub async fn suspend(
        &mut self,
        h: &(impl Diag + ?Sized),
        clock: &mut impl AsyncFnMut(bool) -> bool,
    ) -> Result<()> {
        if !matches!(self.state, State::Running | State::Bypass) || self.pending() {
            return Err(Invalid::State.into());
        }
        // Prevent all access once the clock request can reach hardware.
        // A cancelled transition must resume before using the registers.
        let previous = self.state;
        enter(h, &mut self.state, State::Suspended);
        if let Err(e) = self.vote(clock, false).await {
            enter(h, &mut self.state, previous);
            return Err(e);
        }
        Ok(())
    }
    /// Restore access before unmasking or polling a wake interrupt.
    pub async fn resume(
        &mut self,
        h: &(impl Diag + ?Sized),
        clock: &mut impl AsyncFnMut(bool) -> bool,
    ) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.vote(clock, true).await?;
        let next = if self.saved.is_some() {
            State::Running
        } else {
            State::Bypass
        };
        enter(h, &mut self.state, next);
        Ok(())
    }
    fn detach(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Running | State::Releasing) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Releasing);
        self.route = None;
        self.recovery = Recovery::Idle;
        set(&self.mmio, self.mask(), r::events(), 0)?;
        set(&self.mmio, r::CSR_EUD_EN, 1, 0)?;
        h.fence(Fence::Full);
        Ok(())
    }
    fn released(&mut self, h: &(impl Diag + ?Sized)) {
        self.saved = None;
        self.next_epoch();
        self.route = Some(Route::Usb);
        enter(h, &mut self.state, State::Bypass);
    }
    /// Transfer ownership to the normal USB block. Disable local routing
    /// before withdrawing the protected vote. A failed or interrupted
    /// transfer remains [`State::Releasing`] until both words agree.
    /// Retry this call while holding the PHY rails.
    pub async fn release(
        &mut self,
        h: &(impl Hal + ?Sized),
        s: &mut (impl Scm + ?Sized),
    ) -> Result<()> {
        self.detach(h)?;
        if let Some(manager) = self.cfg.manager {
            if load(s, h, manager).await? & 1 != 0 {
                io::write32(s, h, manager, 0).await.map_err(secure_error)?;
            }
            if load(s, h, manager).await? & 1 != 0 {
                return Err(Fault::Manager.into());
            }
        }
        self.released(h);
        Ok(())
    }
    /// Local variant for controllers without a protected mode manager.
    pub fn release_local(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.cfg.manager.is_some() {
            return Err(Invalid::Config.into());
        }
        self.detach(h)?;
        self.released(h);
        Ok(())
    }
    /// Disarm the listener and release the clock. Without an explicit
    /// [`Self::release`], firmware retains the active route and the host
    /// must continue to reserve the PHY. A failed operation is retryable.
    pub async fn stop(
        &mut self,
        h: &(impl Hal + ?Sized),
        clock: &mut impl AsyncFnMut(bool) -> bool,
    ) -> Result<()> {
        if self.state == State::Releasing {
            return Err(Invalid::State.into());
        }
        if self.state == State::Suspended {
            self.resume(h, clock).await?;
        }
        if self.pending() {
            self.service(h).await?;
        }
        enter(h, &mut self.state, State::Stopping);
        if let Some(saved) = self.saved {
            set(&self.mmio, self.mask(), r::events(), saved)?;
            self.saved = None;
        }
        self.end(h, clock).await
    }
    /// Withdraw only the local clock vote after external isolation has
    /// made the registers inaccessible. Never infers USB ownership.
    pub async fn after_isolation(
        &mut self,
        h: &(impl Diag + ?Sized),
        clock: &mut impl AsyncFnMut(bool) -> bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        self.saved = None;
        self.route = None;
        self.recovery = Recovery::Idle;
        self.end(h, clock).await
    }
    async fn end(
        &mut self,
        h: &(impl Diag + ?Sized),
        clock: &mut impl AsyncFnMut(bool) -> bool,
    ) -> Result<()> {
        self.vote(clock, false).await?;
        self.route = None;
        self.next_epoch();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
