//! Clock handoff, PHY negotiation and link ownership.
use crate::{
    AudioState, Capabilities, Cipher, Drive, Error, Fault, Invalid, Link, Pin, Rate, Result,
    Training, Wait, regs as r, wire,
};
use core::time::Duration;
use hw::{
    Bound, Diag, Instant, Mmio, Reg, Sleep,
    bits::Register,
    lifecycle::{Votes, enter},
    mmio::Access,
    time::{ms, us},
    wait,
};

/// External ownership tracked across a cancelled provider callback.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resource {
    /// Power domain, link clock and oscillator.
    Power,
    /// Display reservation in the shared Type-C PHY.
    Lanes,
}

/// Request to the integration owner. The callback completes one operation
/// or returns false without changing external ownership. The Type-C owner
/// keeps orientation and PHY boost policy stable through the reservation.
/// Power and lane requests are absolute. Releasing either must tolerate
/// a previous interrupted acquire or release, including interruption
/// before the operation took effect. Releasing the lanes also undoes
/// any incomplete PHY configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request {
    /// Acquire or release power, the link clock and the oscillator.
    Power(bool),
    /// Acquire or release shared ownership of the selected Type-C lanes.
    /// On release the PHY owner first disables DP and restores USB.
    Reserve(Pin, bool),
    /// Change the shared PHY's link settings while LINK uses its oscillator.
    Configure(Link),
    /// Apply TX power and DCC after PLL lock and before data enable.
    Activate,
    /// Set main-link levels in logical lane order.
    Drive([Drive; 4]),
}

/// Timings for the local controller and sink transactions.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Hold software reset.
    pub pulse: Duration,
    /// Wait after reset release.
    pub reset: Bound,
    /// Wait for PLL lock after configuring the PHY.
    pub lock: Bound,
    /// Wait for the long-hop power island.
    pub longhop: Bound,
    /// Wait for one AUX request.
    pub aux: Bound,
    /// Attempts per native request or I²C transaction, including the first.
    pub attempts: u8,
    /// Hardware timeout supplement for DP CTS 4.2.1.1.
    pub reply: Duration,
    /// Delay after all other AUX errors.
    pub retry: Duration,
    /// Settle after sink power changes.
    pub power: Duration,
    /// Minimum time from video disable to the next enable.
    pub mode: Duration,
    /// Audio pipeline drain time.
    pub audio: Duration,
    /// Stream idle time before a compliance pattern.
    pub test: Duration,
}
impl Timeouts {
    /// linux: `cal_9865/dp_reg.c` and `exynos_drm_dp.c`.
    pub const LINUX: Self = Self {
        pulse: us(1),
        reset: Bound::new(ms(2), us(10)),
        lock: Bound::new(us(200), us(10)),
        longhop: Bound::new(us(200), us(10)),
        aux: Bound::new(ms(50), us(10)),
        attempts: 3,
        reply: us(1400),
        retry: us(400),
        power: ms(1),
        mode: ms(20),
        audio: ms(1),
        test: ms(120),
    };
    fn valid(self) -> bool {
        self.attempts != 0
            && [self.reset, self.lock, self.longhop, self.aux]
                .into_iter()
                .all(Bound::is_paced)
    }
}

/// Per-port capabilities and connector allocation.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Reference oscillator frequency, in whole MHz.
    pub osc_mhz: u16,
    /// Pin assignment negotiated by the Type-C owner.
    pub pin: Pin,
    /// Local rate, active lane limit and optional main-link features.
    pub source: Link,
    /// Reverse AUX polarity. Leave clear when the mux handles orientation.
    pub invert_aux: bool,
    /// Explicit timing and retry policy.
    pub timeouts: Timeouts,
}
impl Config {
    /// Linux LINK oscillator and timing defaults for a negotiated connector.
    /// Set the source features to the intersection of policy and PHY support.
    #[must_use]
    pub const fn new(pin: Pin, source: Link) -> Self {
        Self {
            osc_mhz: 40,
            pin,
            source,
            invert_aux: false,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Owner lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Validated without I/O.
    Attached,
    /// Power or reset in progress.
    Reset,
    /// AUX available, link training needed.
    Aux,
    /// Sink powered down or awaiting confirmation of a power change.
    Standby,
    /// PHY, PCS and receiver training in progress.
    Training,
    /// Main link ready for stream configuration.
    Trained,
    /// Video start or stop in progress.
    Configuring,
    /// Enabled video stream.
    Running,
    /// Resource teardown in progress.
    Stopping,
    /// Resources released.
    Stopped,
    /// Shutdown required.
    Failed,
}
hw::staged! {State{
    Attached=>Attached, Reset=>Reset, Aux=>Configured, Standby=>Stopped, Training=>Configured,
    Trained=>Configured,Configuring=>Configured,Running=>Running,Stopping=>Stopped,
    Stopped=>Stopped,Failed=>Failed,
}}

/// Exclusive LINK register owner. Mapping begins at SYSTEM_DEVICE_VERSION.
pub struct Controller<M> {
    pub(crate) m: M,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    version: Option<u32>,
    votes: Votes,
    pub(crate) generation: u64,
    initialized: bool,
    reset_until: Option<Instant>,
    pub(crate) pending: bool,
    pub(crate) mot: Option<(u32, bool)>,
    pub(crate) sink: Option<Capabilities>,
    pub(crate) trained: Option<Training>,
    pub(crate) disabled: Option<Instant>,
    pub(crate) audio: AudioState,
    pub(crate) cipher: Option<Cipher>,
    pub(crate) testing: bool,
}

#[inline]
pub(crate) fn read<T: Access + Register<Raw = u32>>(m: &impl Mmio, reg: Reg<T>) -> Result<T> {
    let v = m.read(reg);
    if v.is_all_ones() {
        Err(Error::Gone)
    } else {
        Ok(v)
    }
}

// A data dword can be all ones. Sample an independent read-only register
// before accepting it.
#[inline]
pub(crate) fn data(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    let v = m.read(reg);
    if v == u32::MAX {
        read(m, r::VERSION)?;
    }
    Ok(v)
}
#[inline]
pub(crate) fn change<T: Access + Register<Raw = u32>>(
    m: &impl Mmio,
    reg: Reg<T>,
    f: impl FnOnce(T) -> T,
) -> Result<()> {
    m.write(reg, f(read(m, reg)?));
    Ok(())
}
#[inline]
pub(crate) fn verify<T: Access + Register<Raw = u32>>(
    m: &impl Mmio,
    reg: Reg<T>,
    mask: u32,
    wanted: u32,
) -> Result<()> {
    let got = read(m, reg)?.raw();
    if (got ^ wanted) & mask != 0 {
        return Err(Fault::Readback {
            offset: reg.offset,
            wanted,
            got,
        }
        .into());
    }
    Ok(())
}
pub(crate) async fn apply(
    op: &mut impl AsyncFnMut(Request) -> bool,
    request: Request,
) -> Result<()> {
    if op(request).await {
        Ok(())
    } else {
        Err(Fault::Provider(request).into())
    }
}

impl<M: Mmio> Controller<M> {
    /// Check the complete configuration without touching registers.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        if !cfg.timeouts.valid() {
            return Err(Invalid::Poll.into());
        }
        if wire::divisors(cfg.osc_mhz).is_none() {
            return Err(Invalid::Clock.into());
        }
        if cfg.source.lanes > cfg.pin.lanes() {
            return Err(Invalid::Link.into());
        }
        Ok(Self {
            m,
            cfg,
            state: State::Attached,
            version: None,
            votes: Votes::new(),
            generation: 0,
            initialized: false,
            reset_until: None,
            pending: false,
            mot: None,
            sink: None,
            trained: None,
            disabled: None,
            audio: AudioState::Idle,
            cipher: None,
            testing: false,
        })
    }
    /// Last confirmed state, or `None` for an interrupted callback.
    pub const fn vote_status(&self, resource: Resource) -> Option<bool> {
        self.votes.status(resource as u8)
    }

    async fn vote(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        resource: Resource,
        on: bool,
    ) -> Result<()> {
        let req = match resource {
            Resource::Power => Request::Power(on),
            Resource::Lanes => Request::Reserve(self.cfg.pin, on),
        };
        if self
            .votes
            .set(resource as u8, on, async || op(req).await)
            .await
        {
            Ok(())
        } else {
            Err(Fault::Provider(req).into())
        }
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last hardware version observed.
    pub const fn version(&self) -> Option<u32> {
        self.version
    }
    /// Current receiver, when probed.
    pub const fn sink(&self) -> Option<Capabilities> {
        self.sink
    }
    /// Last successful training outcome for this connection.
    pub const fn trained(&self) -> Option<Training> {
        self.trained
    }
    /// Consume the owner after shutdown.
    pub fn into_inner(self) -> M {
        self.m
    }
    pub(crate) fn check_aux(&self) -> Result<()> {
        if matches!(
            self.state,
            State::Aux | State::Standby | State::Training | State::Trained | State::Running
        ) {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }

    // linux: dp_reg_set_txclk_osc and dp_reg_set_txclk_txclk. Drain
    // posted writes before handing the physical PLL to another owner.
    fn clock(&self, tx: bool) -> Result<()> {
        let select = if tx { 3 } else { 0 };
        change(&self.m, r::CLOCK, |v| v.with(r::Clock::SELECT, select))?;
        verify(&self.m, r::CLOCK, 0x30, select << 4)
    }
    // linux: dp_hw_init, dp_hw_reinit and dp_reg_set_data_path.
    // All physically allocated transmitters get clocks even when the
    // negotiated link trains a smaller logical subset.
    pub(crate) async fn configure(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        link: Link,
    ) -> Result<()> {
        let m = &self.m;
        change(m, r::PCS_DATAPATH, |v| v.without(r::Path::DATA))?;
        self.clock(false)?;
        apply(op, Request::Configure(link)).await?;
        wait::bit(
            h,
            Wait::Lock,
            m,
            r::PLL,
            r::Pll::LOCK,
            true,
            self.cfg.timeouts.lock,
        )
        .await?;
        self.clock(true)?;
        let mask = u32::from(self.cfg.pin.lanes().mask());
        for field in [r::Path::READY, r::Path::CLOCK] {
            change(m, r::PCS_DATAPATH, |v| v.with(field, mask))?;
        }
        apply(op, Request::Activate).await?;
        change(m, r::PCS_DATAPATH, |v| v.with(r::Path::DATA, mask))?;
        change(m, r::MAIN_LANES, |v| {
            v.with(r::Count::LANES, link.lanes as u32)
        })?;
        change(m, r::AUX_CONTROL, |v| {
            v.with(r::Auxiliary::INVERT, u32::from(self.cfg.invert_aux))
                .with(r::Auxiliary::TIMER, 3)
                .without(r::Auxiliary::RETRY)
                .without(r::Auxiliary::POWER_DOWN)
        })?;
        change(m, r::PCS_LANES, |v| {
            v.with(r::Map::L0, 0)
                .with(r::Map::L1, 1)
                .with(r::Map::L2, 2)
                .with(r::Map::L3, 3)
        })?;
        verify(m, r::MAIN_LANES, 7, link.lanes as u32)
    }
    /// LINK owes the reset hold interval or its release handshake.
    /// Finish an interrupted pulse with [`Self::stop`] before restarting.
    #[must_use]
    pub const fn reset_pending(&self) -> bool {
        self.reset_until.is_some()
    }

    // linux: dp_reg_set_swreset. The host releases SW_RESET after the
    // minimum pulse. Flush the posted assertion before starting the clock.
    fn assert_reset(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        change(&self.m, r::RESET, |v| v.with(r::Reset::SW_RESET, 1))?;
        verify(&self.m, r::RESET, 1, 1)?;
        self.reset_until = Some(h.now() + self.cfg.timeouts.pulse);
        Ok(())
    }

    async fn finish_reset(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let Some(until) = self.reset_until else {
            return Ok(());
        };
        wait::delay(h, until - h.now()).await;
        change(&self.m, r::RESET, |v| v.without(r::Reset::SW_RESET))?;
        wait::bit(
            h,
            Wait::Reset,
            &self.m,
            r::RESET,
            r::Reset::SW_RESET,
            false,
            self.cfg.timeouts.reset,
        )
        .await?;
        // The reset also terminates any stuck AUX request. Its previous
        // address-only STOP cannot be replayed on a reset engine.
        self.reset_until = None;
        self.pending = false;
        self.mot = None;
        Ok(())
    }

    async fn start_inner(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        let div = wire::divisors(self.cfg.osc_mhz).ok_or(Invalid::Clock)?;
        self.vote(op, Resource::Power, true).await?;
        let m = &self.m;
        self.version = Some(read(m, r::VERSION)?);
        self.assert_reset(h)?;
        self.finish_reset(h).await?;
        self.initialized = true;
        let m = &self.m;
        change(m, r::OSC_QCH, |v| v.with(r::Gate::ENABLE, 1))?;
        for (reg, val) in [
            r::DIV_HPD,
            r::DIV_HDCP,
            r::DIV_GTC,
            r::DIV_AUX,
            r::DIV_AUX_MAN,
            r::DIV_AUX_10,
        ]
        .into_iter()
        .zip(div)
        {
            m.write(reg, val);
        }
        self.clock(false)?;
        self.vote(op, Resource::Lanes, true).await?;
        let m = &self.m;
        self.configure(h, op, Link::new(Rate::Rbr, self.cfg.source.lanes))
            .await?;
        change(m, r::COMMON_FUNCTION, |v| {
            v.without(r::Common::HDCP22)
                .without(r::Common::HDCP13)
                .without(r::Common::GTC)
                .with(r::Common::PCS, 1)
                .with(r::Common::AUX, 1)
        })?;
        change(m, r::SW_ENABLE, |v| v.with(r::Software::ENABLE, 1))?;
        // HPD comes from the Type-C owner and AUX is polled.
        m.write(r::IRQ_MASK, 0);
        verify(m, r::SW_ENABLE, 1, 1)
    }
    /// Start the source and its AUX channel. On failure try to release
    /// every acquired resource and preserve the first error.
    pub async fn start(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Reset);
        if let Err(e) = self.start_inner(h, op).await {
            // linux: dp_hw_deinit after failed dp_hw_init.
            let cleanup = self.shutdown(h, op, e == Error::Gone).await;
            hw::ignore(h, Wait::Release, cleanup);
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.generation = self.generation.wrapping_add(1);
        enter(h, &mut self.state, State::Aux);
        Ok(())
    }

    // linux: dp_hw_stop, dp_hw_deinit. First isolate the serializers,
    // then return to the oscillator before giving up the shared PHY.
    fn quiesce(&self) -> Result<()> {
        let m = &self.m;
        m.write(r::IRQ_MASK, 0);
        m.write(r::AUDIO_MASK, 0);
        m.write(r::VIDEO_MASK, 0);
        m.write(r::VIDEO_ENABLE, 0);
        change(m, r::FUNCTION, |v| {
            v.without(r::Function::LH_POWER).without(r::Function::VIDEO)
        })?;
        change(m, r::SW_ENABLE, |v| v.without(r::Software::ENABLE))?;
        self.clock(false)?;
        change(m, r::OSC_QCH, |v| v.without(r::Gate::ENABLE))?;
        verify(m, r::OSC_QCH, 1, 0)
    }
    async fn shutdown(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        removed: bool,
    ) -> Result<()> {
        let mut release = Ok(());
        if self.initialized && !removed {
            // A cancelled AUX recovery must release SW_RESET before
            // reading the AUX or video register files.
            self.finish_reset(h).await?;
            if self.pending || self.mot.is_some() {
                // linux: dp_reg_set_swreset. A permanently busy engine
                // cannot finish a STOP. Reset it before losing its clock.
                if let Err(e) = self.finish_aux(h).await {
                    if e == Error::Gone {
                        return Err(e);
                    }
                    hw::ignore(h, Wait::Release, Err::<(), _>(e));
                    self.assert_reset(h)?;
                    self.finish_reset(h).await?;
                }
            }
            self.quiesce()?;
        } else if !removed {
            // Cancelled during initial reset. No lanes or stream have
            // been configured yet. Honor the pulse and return power even
            // if the reset bit remains stuck.
            release = self.finish_reset(h).await;
        }
        self.reset_until = None;
        self.initialized = false;
        self.vote(op, Resource::Lanes, false).await?;
        self.vote(op, Resource::Power, false).await?;
        self.sink = None;
        self.trained = None;
        self.pending = false;
        self.mot = None;
        self.cipher = None;
        self.audio = AudioState::Idle;
        self.testing = false;
        release
    }
    async fn close(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        removed: bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        let result = self.shutdown(h, op, removed).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        result
    }
    /// Release all votes. Stop audio and disable content protection
    /// first. To send D3 to a still-connected receiver, call
    /// [`Self::sink_power`] after stopping video and before stopping LINK.
    pub async fn stop(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        if self.audio != AudioState::Idle || self.cipher.is_some() {
            return Err(Invalid::State.into());
        }
        self.close(h, op, false).await
    }
    /// Release votes without touching LINK after the caller has
    /// externally isolated the source, DMA engine and all interrupts.
    pub async fn release_removed(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        self.close(h, op, true).await
    }
}
