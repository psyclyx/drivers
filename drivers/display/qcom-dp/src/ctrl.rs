//! Resources, reset, hotplug detector and lifecycle.
use crate::{
    Capabilities, Error, Fault, Invalid, Levels, Link, Pin, Rate, Result, Training, Video, Wait,
    aux::EVENTS,
    phy,
    regs::{
        DP_AUX_CTRL, DP_AUX_LIMITS, DP_DP_HPD_CTRL, DP_DP_HPD_EVENT_TIME_0, DP_DP_HPD_EVENT_TIME_1,
        DP_DP_HPD_INT_ACK, DP_DP_HPD_INT_MASK, DP_DP_HPD_INT_STATUS, DP_DP_HPD_REFTIMER,
        DP_HW_VERSION, DP_INTR_STATUS, DP_INTR_STATUS2, DP_INTR_STATUS3, DP_INTR_STATUS5,
        DP_INTR_STATUS6, DP_PHY_CTRL, DP_TIMEOUT_COUNT,
    },
};
use core::time::Duration;
use hw::{
    Bound, Diag, Mmio, Reg, Sleep,
    lifecycle::{Votes, enter},
    time::{ms, us},
    wait,
};

/// A clock, supply or mux change that the caller performs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    /// MDSS power domain, PHY supplies, register and AUX clocks, and the
    /// AUX switch for the plug orientation. The power domain, reference
    /// and pipe clock of the combo PHY are shared with USB: hold votes of
    /// their own here, so that a USB suspend or stop keeps them on.
    /// linux: `dp_power_phy_gdsc`, `core_usb_pipe_clk`.
    Power(bool),
    /// All four lane pairs belong to the display. Run
    /// [`crate::exclusive`] on the common block of the PHY. Refuse while
    /// USB still uses the PHY, because this resets it.
    Exclusive,
    /// Raise the memory supply rail for 8.1 Gbit/s.
    Rail(bool),
    /// Link clock from the PHY at this rate of 10-bit symbols.
    Link(Rate, bool),
    /// Pixel clock in kHz at the interface, half the raster clock with a
    /// wide bus. Its source is [`crate::vco_div_khz`].
    Pixel(u32, bool),
}
#[derive(Clone, Copy)]
#[repr(u8)]
pub(crate) enum Vote {
    Power,
    Rail,
    Link,
    Pixel,
}

/// Hardware intervals and retry counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Hold time of the controller, PHY and AUX resets.
    pub reset: Duration,
    /// Each step of the PLL start.
    pub pll: Bound,
    /// Lane start pulse.
    pub lanes: Duration,
    /// One AUX transaction.
    pub aux: Bound,
    /// Pause before a refused transaction is repeated.
    pub retry: Duration,
    /// Attempts per DPCD transaction.
    pub attempts: u8,
    /// Attempts per EDID transaction.
    pub ddc: u8,
    /// Sink wake-up.
    pub power: Duration,
    /// Training pattern on the wire.
    pub pattern: Bound,
    /// Pause between training trials.
    pub trial: Duration,
    /// Training trials before giving up.
    pub trials: u8,
    /// Controller accepts video.
    pub video: Bound,
    /// Main link carries video.
    pub link: Bound,
    /// Idle pattern sent.
    pub idle: Bound,
    /// Sink reports error correction.
    pub fec: Duration,
}
impl Timeouts {
    /// linux: dp_catalog.c, dp_ctrl.c, dp_pll_3nm.c and drm_dp_helper.c.
    /// Linux waits for AUX, video and idle interrupts. This driver polls.
    pub const LINUX: Self = Self {
        reset: ms(1),
        pll: Bound::new(ms(10), us(500)),
        lanes: ms(2),
        aux: Bound::new(ms(500), us(50)),
        retry: us(500),
        attempts: 32,
        ddc: 7,
        power: ms(1),
        pattern: Bound::new(us(10), us(1)),
        trial: ms(20),
        trials: 100,
        video: Bound::new(ms(500), us(100)),
        link: Bound::new(ms(9), ms(1)),
        idle: Bound::new(ms(100), us(100)),
        fec: ms(1),
    };
    fn valid(&self) -> bool {
        self.attempts != 0
            && self.ddc != 0
            && self.trials != 0
            && [
                self.pll,
                self.aux,
                self.pattern,
                self.video,
                self.link,
                self.idle,
            ]
            .into_iter()
            .all(Bound::is_paced)
    }
}

/// Connector state and board data.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Pin assignment negotiated by the Type-C owner.
    pub pin: Pin,
    /// The plug is inserted with CC2.
    pub flipped: bool,
    /// Limits of the source: rate, lanes, framing and error correction.
    /// Spread spectrum has no register values here and stays off.
    pub source: Link,
    /// The display engine sends two pixels per clock.
    pub wide: bool,
    /// Analog AUX settings. linux: qcom,aux-cfg0-settings and following.
    pub aux: [u8; 10],
    /// Drive codes at 1.62 and 2.7 Gbit/s.
    pub low: Levels,
    /// Drive codes at 5.4 and 8.1 Gbit/s.
    pub high: Levels,
    /// Timing policy.
    pub timeouts: Timeouts,
}
impl Config {
    /// Settings of the canoe platform and its device tree. Lanes are
    /// limited to the pin assignment.
    #[must_use]
    pub const fn canoe(pin: Pin, flipped: bool) -> Self {
        Self {
            pin,
            flipped,
            source: Link {
                rate: Rate::Hbr3,
                lanes: pin.lanes(),
                enhanced: true,
                spread: false,
                fec: true,
            },
            wide: true,
            aux: [0x00, 0x13, 0xa4, 0x00, 0x0a, 0x26, 0x0a, 0x03, 0xb7, 0x03],
            low: Levels::CANOE_LOW,
            high: Levels::CANOE_HIGH,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Configuration checked, no access yet.
    Attached,
    /// Power and reset in progress.
    Reset,
    /// AUX works, no main link.
    Aux,
    /// Main link training in progress.
    Training,
    /// Main link ready for a stream.
    Trained,
    /// Stream change in progress.
    Configuring,
    /// The link accepts the raster of the display engine.
    Running,
    /// The link sends the idle pattern and the pixel clock still runs.
    Idle,
    /// Shutdown in progress.
    Stopping,
    /// All resources returned.
    Stopped,
    /// Only [`Controller::stop`] is left.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Reset => Reset,
        Aux => Configured,
        Training => Configured,
        Trained => Configured,
        Configuring => Configured,
        Running => Running,
        Idle => Configured,
        Stopping => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// Hotplug events of the detector pin.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Hotplug {
    /// The line went low.
    pub unplug: bool,
    /// The sink wants attention.
    pub attention: bool,
}
/// Stream errors since the last call.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Trouble {
    /// The display engine did not deliver pixels in time.
    pub underflow: bool,
    /// The link FIFO pushed back.
    pub backpressure: bool,
    /// A blanking start came late.
    pub late: bool,
}

/// Enabled events of DP_INTR_STATUS2: ready for video, idle sent, frame
/// end, checksum and underflow. linux: DP_INTERRUPT_STATUS2.
const EVENTS2: u32 = 1 | 1 << 3 | 1 << 6 | 1 << 9 | UNDERFLOW;
const UNDERFLOW: u32 = 1 << 28;
/// linux: DP_INTERRUPT_STATUS3_PROD.
const EVENTS3: u32 = 1 << 21 | 1 << 24 | 1 << 27;
/// linux: DP_INTERRUPT_STATUS5.
const EVENTS5: u32 = 1 | 1 << 3;
/// linux: DP_INTERRUPT_STATUS6.
const EVENTS6: u32 = LATE | PRESSURE;
const LATE: u32 = 1 << 8;
const PRESSURE: u32 = 0x33;
pub(crate) const VIDEO_READY: u32 = 0;
pub(crate) const IDLE_SENT: u32 = 3;

#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
#[inline]
pub(crate) fn change(m: &impl Mmio, r: Reg<u32>, mask: u32, bits: u32) -> Result<()> {
    let old = read(m, r)?;
    m.write(r, old & !mask | bits);
    Ok(())
}

/// Owner of the controller window `M` ([`DP`](crate::regs::DP)) and the PHY window `P`
/// ([`PHY`](crate::regs::PHY)).
pub struct Controller<M, P> {
    pub(crate) m: M,
    pub(crate) p: P,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) votes: Votes,
    pub(crate) version: u32,
    pub(crate) rate: Rate,
    pub(crate) pixel: u32,
    pub(crate) busy: bool,
    pub(crate) sink: Option<Capabilities>,
    pub(crate) trained: Option<Training>,
    pub(crate) video: Option<Video>,
    /// The stream ended, only its clock is left.
    pub(crate) idle: bool,
}

impl<M: Mmio, P: Mmio> Controller<M, P> {
    /// Check the configuration without register access.
    pub fn new(m: M, p: P, cfg: Config) -> Result<Self> {
        if !cfg.timeouts.valid() {
            return Err(Invalid::Timeouts.into());
        }
        if cfg.source.lanes > cfg.pin.lanes() || cfg.source.spread {
            return Err(Invalid::Link.into());
        }
        Ok(Self {
            m,
            p,
            cfg,
            state: State::Attached,
            votes: Votes::new(),
            version: 0,
            rate: Rate::Rbr,
            pixel: 0,
            busy: false,
            sink: None,
            trained: None,
            video: None,
            idle: false,
        })
    }
    /// Current stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Controller revision, zero before the first start.
    pub const fn version(&self) -> u32 {
        self.version
    }
    /// Receiver found by the last [`Self::probe`].
    pub const fn sink(&self) -> Option<Capabilities> {
        self.sink
    }
    /// Current main link.
    pub const fn trained(&self) -> Option<Training> {
        self.trained
    }
    /// Whether every clock and supply is known to be returned.
    pub const fn released(&self) -> bool {
        self.votes.is_clear()
    }
    /// Return the windows.
    pub fn into_inner(self) -> (M, P) {
        (self.m, self.p)
    }
    pub(crate) fn check_aux(&self) -> Result<()> {
        match self.state {
            State::Aux
            | State::Training
            | State::Trained
            | State::Configuring
            | State::Running
            | State::Idle => Ok(()),
            _ => Err(Invalid::State.into()),
        }
    }
    pub(crate) async fn vote(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        vote: Vote,
        on: bool,
    ) -> Result<()> {
        let request = match vote {
            Vote::Power => Request::Power(on),
            Vote::Rail => Request::Rail(on),
            Vote::Link => Request::Link(self.rate, on),
            Vote::Pixel => Request::Pixel(self.pixel, on),
        };
        if self
            .votes
            .set(vote as u8, on, async || op(request).await)
            .await
        {
            Ok(())
        } else {
            Err(Fault::Provider(request).into())
        }
    }

    // linux: dp_catalog_hpd_config_hpd.
    fn hotplug_enable(&self) -> Result<()> {
        let m = &self.m;
        let timer = read(m, DP_DP_HPD_REFTIMER)?;
        m.write(DP_DP_HPD_INT_ACK, 0xf);
        m.write(DP_DP_HPD_INT_MASK, 0xa);
        m.write(DP_DP_HPD_REFTIMER, timer | 1 << 16);
        m.write(DP_DP_HPD_EVENT_TIME_0, 0x03e8_00fa);
        m.write(DP_DP_HPD_EVENT_TIME_1, 0x01f4_07d0);
        m.write(DP_DP_HPD_CTRL, 1);
        Ok(())
    }
    // linux: dp_catalog_ctrl_enable_irq.
    fn events(&self, on: bool) {
        for (r, events) in [
            (DP_INTR_STATUS, EVENTS),
            (DP_INTR_STATUS2, EVENTS2),
            (DP_INTR_STATUS3, EVENTS3),
            (DP_INTR_STATUS5, EVENTS5),
            (DP_INTR_STATUS6, EVENTS6),
        ] {
            if !on {
                self.m.write(r, 0);
            }
            self.m.write(r, events << if on { 2 } else { 1 });
        }
    }
    /// Read and acknowledge the events in `mask`. Linux keeps the enable
    /// bits in the same write.
    pub(crate) fn take(m: &impl Mmio, r: Reg<u32>, events: u32) -> Result<u32> {
        let v = read(m, r)? & events;
        m.write(r, v << 1 | events << 2);
        Ok(v)
    }
    pub(crate) fn take_link(m: &impl Mmio) -> Result<u32> {
        Self::take(m, DP_INTR_STATUS2, EVENTS2)
    }
    // linux: dp_display_host_init, dp_ctrl_host_init and dp_aux_init.
    async fn start_inner(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        self.vote(op, Vote::Power, true).await?;
        self.version = read(&self.m, DP_HW_VERSION)?;
        self.hotplug_enable()?;
        if matches!(self.cfg.pin, Pin::C | Pin::E) {
            if !op(Request::Exclusive).await {
                return Err(Fault::Provider(Request::Exclusive).into());
            }
            // linux: dp_catalog_ctrl_phy_reset.
            self.m.write(DP_PHY_CTRL, 5);
            read(&self.m, DP_PHY_CTRL)?;
            wait::delay(h, self.cfg.timeouts.reset).await;
            self.m.write(DP_PHY_CTRL, 0);
            read(&self.m, DP_PHY_CTRL)?;
        }
        phy::revision(&self.p)?;
        self.events(true);
        phy::aux(&self.p, &self.cfg);
        self.aux_reset(h).await?;
        // linux: dp_catalog_aux_enable.
        change(&self.m, DP_AUX_CTRL, 1, 1)?;
        self.m.write(DP_TIMEOUT_COUNT, 0xffff);
        self.m.write(DP_AUX_LIMITS, 0xffff);
        read(&self.m, DP_AUX_CTRL)?;
        Ok(())
    }
    /// Power the controller and its AUX channel for a connected sink. On
    /// failure all resources are returned if possible.
    pub async fn start(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Reset);
        let r = self.start_inner(h, op).await;
        if r.is_err() {
            let cleanup = self.shutdown(h, op, r == Err(Error::Gone)).await;
            hw::ignore(h, Wait::Release, cleanup);
        }
        let next = if r.is_ok() { State::Aux } else { State::Failed };
        enter(h, &mut self.state, next);
        r
    }
    /// Events of the hotplug pin. A Type-C port gets them by USB Power
    /// Delivery instead.
    pub fn hotplug(&self) -> Result<Hotplug> {
        self.check_aux()?;
        // linux: dp_catalog_hpd_get_interrupt.
        let v = read(&self.m, DP_DP_HPD_INT_STATUS)?;
        self.m.write(DP_DP_HPD_INT_ACK, v & 0xf);
        Ok(Hotplug {
            unplug: v & 8 != 0,
            attention: v & 2 != 0,
        })
    }
    /// Collect stream errors.
    pub fn trouble(&self) -> Result<Trouble> {
        self.check_aux()?;
        let link = Self::take_link(&self.m)?;
        let fifo = Self::take(&self.m, DP_INTR_STATUS6, EVENTS6)?;
        Ok(Trouble {
            underflow: link & UNDERFLOW != 0,
            backpressure: fifo & PRESSURE != 0,
            late: fifo & LATE != 0,
        })
    }
    async fn shutdown(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        removed: bool,
    ) -> Result<()> {
        if !removed && self.votes.status(Vote::Power as u8) != Some(false) {
            self.end_stream(h).await?;
        }
        self.vote(op, Vote::Pixel, false).await?;
        self.close_link(op, removed).await?;
        if !removed && self.votes.status(Vote::Power as u8) != Some(false) {
            // linux: dp_aux_deinit, dp_ctrl_host_deinit, dp_hpd_host_deinit.
            change(&self.m, DP_AUX_CTRL, 1, 0)?;
            self.events(false);
            self.m.write(DP_DP_HPD_CTRL, 0);
            read(&self.m, DP_DP_HPD_CTRL)?;
        }
        self.vote(op, Vote::Power, false).await?;
        self.sink = None;
        self.busy = false;
        Ok(())
    }
    /// Turn everything off and return all resources. Also the way out of
    /// [`State::Failed`] and of a dropped operation. Call it again after an
    /// error.
    pub async fn stop(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        self.finish(h, op, false).await
    }
    /// Return all resources without register access, after the caller has
    /// isolated the controller.
    pub async fn release_removed(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        self.finish(h, op, true).await
    }
    async fn finish(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        removed: bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        let r = self.shutdown(h, op, removed).await;
        let next = if r.is_ok() {
            State::Stopped
        } else {
            State::Failed
        };
        enter(h, &mut self.state, next);
        r
    }
}
