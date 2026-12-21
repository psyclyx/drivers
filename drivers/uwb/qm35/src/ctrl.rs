//! Regulator votes, reset and retention.
//!
//! linux: qm35-spi.c qm35_regulators_set, qm35_reset_sync,
//! qm35_pm_suspend and qm35_pm_resume. qm35.h qm35_reset.
use crate::{Fault, Invalid, Irq, IrqHandle, Link, Offer, Pins, Result, gpio_error};
use core::time::Duration;
use hw::{
    Bound, Diag, Instant, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

hw::flags! {
    /// Optional regulator votes. Each callback receives one bit.
    pub struct Rails(u8){
        /// Supply 1.
        VDD1=0,"qm35-vdd1";
        /// Supply 2.
        VDD2=1,"qm35-vdd2";
        /// Supply 3.
        VDD3=2,"qm35-vdd3";
        /// Supply 4.
        VDD4=3,"qm35-vdd4";
    }
}
/// Power and runtime timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Rail settling time.
    pub supply: Duration,
    /// Minimum reset assertion.
    pub reset: Duration,
    /// Application startup.
    pub boot: Duration,
    /// Per-attempt SS_READY bound.
    pub ready: Bound,
    /// Delay before resampling a newly high SS_READY.
    pub stable: Duration,
    /// Minimum interval after CS release in level-polling mode.
    pub guard: Duration,
    /// Command reply bound.
    pub reply: Bound,
    /// Inter-packet deadline during a crash report.
    pub dump: Duration,
}
impl Timeouts {
    /// Linux hardware delays and timeouts. Polling cadence, guard,
    /// stability checks and command deadlines are host policy.
    pub const LINUX: Self = Self {
        supply: ms(1),
        reset: ms(2),
        boot: ms(450),
        ready: Bound::new(ms(250), us(50)),
        stable: us(1),
        guard: us(5),
        reply: Bound::new(ms(1000), us(100)),
        dump: ms(2000),
    };
}
/// Bounded attempts in the HSSPI service loop.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Extra attempts after a READY timeout or explicit asleep STC.
    pub ready: u8,
    /// Tolerated consecutive protocol errors before reset is required.
    pub errors: u8,
    /// Resets allowed without an intervening successful transaction.
    pub resets: u8,
}
impl Retries {
    /// linux: hsspi.c spi_xfer, MAX_SUCCESSIVE_ERRORS and CHIP_RESET_RETRY.
    pub const LINUX: Self = Self {
        ready: 4,
        errors: 5,
        resets: 3,
    };
}
/// Per-peripheral settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<P> {
    /// Host SPI selection, mode and maximum rate.
    pub spi: spi::Client,
    /// Platform-specific lines.
    pub pins: Pins<P>,
    /// Host-managed supplies.
    pub rails: Rails,
    /// Delays and deadlines.
    pub timeouts: Timeouts,
    /// Runtime failure policy.
    pub retries: Retries,
}
impl<P> Config<P> {
    /// Use Linux timing and explicitly select managed regulators.
    pub const fn new(spi: spi::Client, pins: Pins<P>, rails: Rails) -> Self {
        Self {
            spi,
            pins,
            rails,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
}
/// Current device ownership phase.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Validated.
    New,
    /// Acquiring regulators.
    Powering,
    /// Reset or boot delay.
    Booting,
    /// HSSPI application.
    Running,
    /// An exchange is in progress, or was cancelled.
    Busy,
    /// SS_IRQ remains a wake source.
    Suspended,
    /// ROM or authenticated updater owns SPI.
    Updating,
    /// Shutdown in progress.
    Stopping,
    /// No remaining supply votes.
    Stopped,
    /// Repair hardware and reset or stop before reuse.
    Failed,
}
hw::staged! {
    State{New=>Attached,Powering=>Handoff,Booting=>Handoff,Running=>Running,Busy=>Running,Suspended=>Configured,Updating=>Handoff,Stopping=>Handoff,Stopped=>Stopped,Failed=>Failed}
}
/// Single HSSPI owner. No I/O on drop.
#[must_use]
pub struct Controller<P> {
    pub(crate) config: Config<P>,
    pub(crate) state: State,
    rails: Rails,
    settle_until: Option<Instant>,
    powered: bool,
    pub(crate) output: bool,
    pub(crate) offer: Option<Offer>,
    pub(crate) busy: bool,
    pub(crate) epoch: Option<u64>,
    pub(crate) failures: u8,
    pub(crate) resets: u8,
    pub(crate) selected: bool,
}
impl<P: Copy + Eq> Controller<P> {
    /// Validate the wiring without I/O.
    pub fn new(config: Config<P>) -> Result<Self> {
        config.pins.validate()?;
        let t = config.timeouts;
        if config.spi.max_hz == 0 || !t.ready.is_paced() || !t.reply.is_paced() {
            return Err(Invalid::Timing.into());
        }
        if config.rails.0 & !15 != 0 {
            return Err(Invalid::Wiring.into());
        }
        Ok(Self {
            config,
            state: State::New,
            rails: Rails::NONE,
            settle_until: None,
            powered: false,
            output: false,
            offer: None,
            busy: false,
            epoch: None,
            failures: 0,
            resets: 0,
            selected: false,
        })
    }
}
impl<P: Copy> Controller<P> {
    /// Immutable host configuration.
    pub const fn config(&self) -> &Config<P> {
        &self.config
    }
    /// Current ownership phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Acquired or potentially acquired supply votes.
    pub const fn rails(&self) -> Rails {
        self.rails
    }
    /// Read previously announced by STC.
    pub const fn pending(&self) -> Option<Offer> {
        self.offer
    }
    /// Keep the SS_IRQ source masked until this returns false.
    pub const fn draining(&self) -> bool {
        self.output || self.offer.is_some()
    }
    /// Prepare pre-muxed GPIOs before power-on. Assert reset, release
    /// wake outputs and make the radio-driven lines inputs. Configure
    /// bias and drive in the pin controller first. Keep interrupts masked
    /// and synchronized while changing pin directions.
    pub fn configure<
        G: gpio::Direction<Pin = P, Error: hw::error::BusError> + gpio::Interrupt + ?Sized,
    >(
        &self,
        g: &mut G,
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.irq_handle().mask(g)?;
        let pins = self.config.pins;
        if let Some(p) = pins.reset {
            p.set_direction(g, Some(true)).map_err(gpio_error)?;
        }
        for p in [pins.wake_cs, pins.wake].into_iter().flatten() {
            p.set_direction(g, Some(false)).map_err(gpio_error)?;
        }
        for p in [Some(pins.ready), Some(pins.output), pins.exton]
            .into_iter()
            .flatten()
        {
            p.set_direction(g, None).map_err(gpio_error)?;
        }
        Ok(())
    }
    /// Independent snapshot helper for the GPIO IRQ handler.
    pub const fn irq_handle(&self) -> IrqHandle<P> {
        IrqHandle(self.config.pins)
    }
    /// Consume an IRQ captured by the host. Hardware level and the
    /// optional edge counter are rechecked before each message.
    pub fn on_irq(&mut self, source: Irq) {
        if !matches!(self.state, State::Running | State::Suspended) {
            return;
        }
        match source {
            Irq::Output => self.output = true,
            Irq::Sleep => self.busy = true,
            // A deferred READY may precede the last CS release. Only
            // the live epoch or guard in wait_ready can retire it.
            Irq::Ready => {}
        }
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    pub(crate) fn finish<T>(
        &mut self,
        h: &(impl Diag + ?Sized),
        ok: State,
        r: Result<T>,
    ) -> Result<T> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() { ok } else { State::Failed },
        );
        r
    }
    pub(crate) fn clear(&mut self) {
        self.output = false;
        self.offer = None;
        self.busy = false;
        self.epoch = None;
        self.failures = 0;
    }
    async fn settle<H: Sleep + ?Sized>(&mut self, h: &H) {
        if let Some(at) = self.settle_until {
            wait::delay(h, at - h.now()).await;
            self.settle_until = None;
        }
    }
    async fn supplies<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        on: bool,
        vote: &mut impl crate::power::Vote,
    ) -> Result<()> {
        self.settle(h).await;
        for &(rail, _, _) in Rails::ALL {
            if !self.config.rails.contains(rail) || self.rails.contains(rail) == on {
                continue;
            }
            // Votes are idempotent. Mark possible acquisition before
            // awaiting the host so cancellation still permits shutdown.
            self.rails |= rail;
            let accepted = vote.request(h, rail, on).await.map_err(|kind| match kind {
                hw::Kind::Gone => crate::Error::Gone,
                e => Fault::Regulator(e).into(),
            })?;
            // Failed acquisition or successful release.
            if accepted != on {
                self.rails = self.rails.without(rail);
            }
            if !accepted {
                return Err(Fault::Supply(rail.0).into());
            }
            self.settle_until = Some(h.now() + self.config.timeouts.supply);
        }
        self.settle(h).await;
        Ok(())
    }
    pub(crate) async fn boot<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
    ) -> Result<()> {
        let pins = self.config.pins;
        enter(h, &mut self.state, State::Booting);
        pins.wake(l, false)?;
        pins.reset(l, true)?;
        self.clear();
        if pins.reset.is_some() {
            wait::delay(h, self.config.timeouts.reset).await;
            pins.reset(l, false)?;
        }
        wait::delay(h, self.config.timeouts.boot).await;
        self.output = pins.output.read(l).map_err(gpio_error)?;
        Ok(())
    }
    /// Assert reset, request configured supplies in VDD order and boot.
    /// The host callback sets one vote and must be bounded, idempotent
    /// and leave that vote unchanged on a negative result.
    pub async fn start<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        vote: &mut impl AsyncFnMut(Rails, bool) -> bool,
    ) -> Result<()> {
        self.power_on(l, h, &mut crate::power::Callback(vote)).await
    }
    pub(crate) async fn power_on<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        vote: &mut impl crate::power::Vote,
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Powering);
        self.resets = 0;
        let result = async {
            self.config.pins.reset(l, true)?;
            self.supplies(h, true, vote).await?;
            self.powered = true;
            self.boot(l, h).await
        }
        .await;
        self.finish(h, State::Running, result)
    }
    /// Hard reset the application. Outstanding replies and sessions
    /// expire. Recover the SPI adapter first after transfer cancellation.
    pub async fn reset<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Running
                | State::Busy
                | State::Failed
                | State::Suspended
                | State::Booting
                | State::Updating
        ) || self.selected
            || !self.powered
            || self.rails != self.config.rails
        {
            return Err(Invalid::State.into());
        }
        if self.config.pins.reset.is_none() {
            return Err(Invalid::Wiring.into());
        }
        let r = self.boot(l, h).await;
        self.finish(h, State::Running, r)
    }
    /// Run a bounded recovery reset after communication failures.
    /// A successful application exchange restores the reset allowance.
    pub async fn recover<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Failed || self.resets >= self.config.retries.resets {
            return Err(Invalid::State.into());
        }
        self.resets += 1;
        self.reset(l, h).await
    }
    /// Pause application transfers while retaining power.
    pub fn suspend(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.running()?;
        if self.draining() {
            return Err(Invalid::Pending.into());
        }
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Arm SS_IRQ as a wake source before calling. Sample the live
    /// level to avoid sleeping with unreported data and leave any work
    /// latched for the worker. See [`Self::resume`] for the wake path.
    pub fn suspend_on<L: Link<Pin = P> + ?Sized>(
        &mut self,
        l: &L,
        h: &(impl Diag + ?Sized),
    ) -> Result<()> {
        self.running()?;
        self.output |= self.config.pins.output.read(l).map_err(gpio_error)?;
        self.suspend(h)
    }
    /// Resume and resample the level IRQ. Return whether service is due.
    pub fn resume<L: Link<Pin = P> + ?Sized>(
        &mut self,
        l: &L,
        h: &(impl Diag + ?Sized),
    ) -> Result<bool> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.output |= self.config.pins.output.read(l).map_err(gpio_error)?;
        enter(h, &mut self.state, State::Running);
        Ok(self.output)
    }
    /// Deassert wake, hold reset and release votes in Linux order. May
    /// be retried after transport or resource recovery.
    pub async fn stop<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        vote: &mut impl AsyncFnMut(Rails, bool) -> bool,
    ) -> Result<()> {
        self.power_off(l, h, &mut crate::power::Callback(vote))
            .await
    }
    pub(crate) async fn power_off<L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut L,
        h: &H,
        vote: &mut impl crate::power::Vote,
    ) -> Result<()> {
        if self.selected {
            return Err(Invalid::Pending.into());
        }
        if self.state == State::Stopped {
            return Ok(());
        }
        let resume = self.state == State::Stopping;
        self.powered = false;
        enter(h, &mut self.state, State::Stopping);
        let r = async {
            // A cancelled stop can only suspend in supplies. Do not
            // redrive an already isolated radio if the rails are off.
            if !resume {
                self.config.pins.wake(l, false)?;
                self.config.pins.reset(l, true)?;
                self.clear();
            }
            self.supplies(h, false, vote).await
        }
        .await;
        self.finish(h, State::Stopped, r)
    }
}
