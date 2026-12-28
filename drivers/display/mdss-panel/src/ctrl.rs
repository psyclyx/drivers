//! Panel power state, page switching and health checks.
use crate::{Error, Fault, Invalid, Result, Set, Unsupported, error::bus};
use core::time::Duration;
use dsi::{Client, Dsi};
use gpio::{Gpio, Line};
use hw::{Diag, Sleep, lifecycle::enter, time::ms, wait::delay};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Description checked.
    Attached,
    /// Executing a reset sequence.
    Reset,
    /// Panel powered and reset.
    Prepared,
    /// Sending initial commands.
    Starting,
    /// Waiting for video to start.
    Enabled,
    /// Display enabled.
    Running,
    /// Executing a command set.
    Busy,
    /// Pre-off set sent. The video source may now be stopped.
    PreDisabled,
    /// In sleep mode or held in reset after shutdown.
    Stopped,
    /// Requires reset after a partial sequence.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Reset => Reset,
        Prepared => Configured,
        Starting => Handoff,
        Enabled => Configured,
        Running => Running,
        Busy => Running,
        PreDisabled => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// One logical reset level and hold.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step {
    /// Logical reset asserted.
    pub asserted: bool,
    /// Minimum hold in milliseconds.
    pub hold_ms: u16,
}

/// Content-adaptive backlight mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Cabc {
    /// No modulation.
    Off,
    /// User interface.
    Ui,
    /// Still image.
    Still,
    /// Moving image.
    Video,
}

/// One register read for ESD monitoring.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Check<'a> {
    /// One MDSS read packet.
    pub request: Set<'a>,
    /// One to 64 response bytes.
    pub expected: &'a [u8],
    /// Bits to compare, empty compares all bits.
    pub mask: &'a [u8],
}

/// Borrowed panel command programs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a> {
    /// Logical reset sequence after regulators are stable.
    pub reset: &'a [Step],
    /// Before initial commands.
    pub before: Set<'a>,
    /// Wake and initialize.
    pub on: Set<'a>,
    /// After video starts.
    pub post: Set<'a>,
    /// Before display off.
    pub pre_off: Set<'a>,
    /// Disable display and enter sleep.
    pub off: Set<'a>,
    /// Final commands before removing power.
    pub after: Set<'a>,
    /// Programs indexed by CABC mode.
    pub cabc: [Set<'a>; 4],
    /// Select the readable command page.
    pub read_on: Set<'a>,
    /// Restore normal operation after reads.
    pub read_off: Set<'a>,
    /// ESD monitors.
    pub checks: &'a [Check<'a>],
    /// DCS client and maximum level, absent with an external backlight.
    pub dcs_light: Option<(Client, u16)>,
    /// Delay before the first nonzero backlight setting.
    pub light_delay: Duration,
    /// Wait after sending a DSC PPS and before starting video.
    pub pps_delay: Duration,
    /// Settling interval before transmitting the off set.
    pub off_delay: Duration,
}

impl<'a> Config<'a> {
    /// Minimal externally reset, externally lit panel.
    pub const fn new(on: Set<'a>, off: Set<'a>) -> Self {
        Self {
            on,
            off,
            reset: &[],
            before: Set::EMPTY,
            post: Set::EMPTY,
            pre_off: Set::EMPTY,
            after: Set::EMPTY,
            cabc: [Set::EMPTY; 4],
            checks: &[],
            read_on: Set::EMPTY,
            read_off: Set::EMPTY,
            dcs_light: None,
            light_delay: Duration::ZERO,
            pps_delay: Duration::ZERO,
            off_delay: Duration::ZERO,
        }
    }
    fn validate(&self) -> Result<()> {
        if self.on.bytes.is_empty() || self.off.bytes.is_empty() {
            return Err(Error::Invalid(Invalid::Empty));
        }
        for set in [
            self.before,
            self.on,
            self.post,
            self.pre_off,
            self.off,
            self.after,
            self.read_on,
            self.read_off,
        ]
        .into_iter()
        .chain(self.cabc)
        {
            set.validate()?;
        }
        if self.reset.last().is_some_and(|s| s.asserted) {
            return Err(Error::Invalid(Invalid::State));
        }
        for check in self.checks {
            check.request.reader()?;
            let n = check.expected.len();
            if !(1..=64).contains(&n) || !check.mask.is_empty() && check.mask.len() != n {
                return Err(Error::Invalid(Invalid::Check));
            }
        }
        if let Some((_, 0)) = self.dcs_light {
            return Err(Error::Invalid(Invalid::Level));
        }
        Ok(())
    }
}
/// Runtime state and an immutable command description.
pub struct Controller<'a> {
    pub(crate) cfg: &'a Config<'a>,
    state: State,
    first: bool,
    mode: Option<Cabc>,
    dwell: dsi::Dwell,
}
impl<'a> Controller<'a> {
    /// Validate every sequence before changing power or reset.
    pub fn new(cfg: &'a Config<'a>) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            cfg,
            state: State::Attached,
            first: true,
            mode: None,
            dwell: dsi::Dwell::default(),
        })
    }
    /// Last observed lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last explicitly selected CABC mode.
    pub const fn mode(&self) -> Option<Cabc> {
        self.mode
    }
    /// After cancelling a panel operation, quiesce the host and GPIO
    /// transport and finish any pending reset or command delay before
    /// unpreparing or removing supplies. Both reset paths do this before
    /// the first level change.
    pub async fn settle_power(&mut self, h: &(impl Sleep + ?Sized)) {
        self.dwell.settle(h).await;
    }
    pub(crate) fn power_down(&mut self, h: &(impl Diag + ?Sized), complete: bool) {
        self.mode = None;
        enter(
            h,
            &mut self.state,
            if complete {
                State::Stopped
            } else {
                State::Reset
            },
        );
    }
    /// Execute the caller's reset sequence after stabilizing power.
    /// Use an empty sequence where reset is shared and already complete.
    pub async fn reset<G: Gpio + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        line: Line<G::Pin>,
        h: &H,
    ) -> Result<()> {
        self.reset_inner(&mut gpio::output::Local(g), line, &mut (), h, |_| {
            Error::Device(Fault::Gpio)
        })
        .await
    }

    /// Execute a reset over a configured bus-backed GPIO. A nonempty
    /// sequence ending with deassertion is required for a managed line.
    pub async fn reset_output<B: ?Sized, G: gpio::Output<B> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        line: Line<G::Pin>,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G::Error: hw::error::BusError,
    {
        if self.cfg.reset.is_empty() {
            return Err(Error::Invalid(Invalid::Empty));
        }
        self.reset_inner(g, line, b, h, crate::error::gpio).await
    }

    async fn reset_inner<B: ?Sized, G: gpio::Output<B> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        line: Line<G::Pin>,
        b: &mut B,
        h: &H,
        map: impl Fn(G::Error) -> Error,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Reset);
        self.settle_power(h).await;
        for step in self.cfg.reset {
            let hold = ms(u64::from(step.hold_ms));
            if let Err(e) = self
                .dwell
                .run(h, hold, async || line.drive(g, b, h, step.asserted).await)
                .await
            {
                enter(h, &mut self.state, State::Failed);
                return Err(map(e));
            }
        }
        self.prepared(h);
        Ok(())
    }
    /// Adopt an externally reset panel with no commands outstanding.
    pub fn prepared(&mut self, h: &(impl Diag + ?Sized)) {
        self.mode = None;
        self.first = true;
        enter(h, &mut self.state, State::Prepared);
    }
    /// Adopt a powered, initialized panel with video already running.
    pub fn handoff(&mut self, h: &(impl Diag + ?Sized)) {
        self.mode = None;
        self.first = false;
        enter(h, &mut self.state, State::Running);
    }
    fn finish(&mut self, h: &(impl Diag + ?Sized), r: Result<()>, ok: State) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() { ok } else { State::Failed },
        );
        r
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }
    /// Before starting video, wake the panel.
    pub async fn enable<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Prepared {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        let r = async {
            self.cfg.before.send_with(b, h, &mut self.dwell).await?;
            self.cfg.on.send_with(b, h, &mut self.dwell).await
        }
        .await;
        self.finish(h, r, State::Enabled)
    }
    /// Run [Self::enable] and upload an optional 128-byte DSC PPS in
    /// low-power mode. Preflight the link before sending the first packet.
    /// linux: dsi_display_enable and dsi_panel_update_pps.
    pub async fn enable_link<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        link: &dsi::Link,
    ) -> Result<()> {
        link.validate().map_err(|_| Error::Invalid(Invalid::Link))?;
        let pps = link
            .compression
            .map(dsc::Config::pack)
            .transpose()
            .map_err(|_| Error::Invalid(Invalid::Link))?;
        self.enable(b, h).await?;
        if let Some(data) = pps {
            enter(h, &mut self.state, State::Starting);
            let client = Client {
                channel: link.channel,
                flags: dsi::Flags::LP,
            };
            let result = self
                .dwell
                .run(h, self.cfg.pps_delay, async || {
                    client.pps(b, h, &data).await
                })
                .await
                .map_err(bus);
            self.finish(h, result, State::Enabled)?;
        }
        Ok(())
    }

    /// Finish initialization after the video source is stable.
    pub async fn post_enable<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Enabled {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        let r = self.cfg.post.send_with(b, h, &mut self.dwell).await;
        self.finish(h, r, State::Running)
    }
    /// Wait before enabling an external WLED or the DCS brightness path.
    /// Repeat only after the next reset.
    pub async fn prepare_light(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        self.running()?;
        if self.first {
            delay(h, self.cfg.light_delay).await;
            self.first = false;
        }
        Ok(())
    }
    /// DCS brightness on panels with an internal backlight controller.
    pub async fn brightness<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
    ) -> Result<()> {
        self.running()?;
        let (client, max) = self
            .cfg
            .dcs_light
            .ok_or(Error::Unsupported(Unsupported::External))?;
        if level > max {
            return Err(Error::Invalid(Invalid::Level));
        }
        if level != 0 {
            self.prepare_light(h).await?;
        }
        enter(h, &mut self.state, State::Busy);
        let r = client.brightness(b, h, level).await.map_err(bus);
        self.finish(h, r, State::Running)
    }
    /// Apply a content-adaptive brightness program.
    pub async fn cabc<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: Cabc,
    ) -> Result<()> {
        self.running()?;
        let set = self.cfg.cabc[mode as usize];
        if set.bytes.is_empty() {
            return Err(Error::Unsupported(Unsupported::Cabc));
        }
        enter(h, &mut self.state, State::Busy);
        let r = set.send_with(b, h, &mut self.dwell).await;
        self.finish(h, r, State::Running)?;
        self.mode = Some(mode);
        Ok(())
    }
    /// Send another program of the panel description while it runs, such as
    /// a refresh rate change, high brightness or the always-on mode. Send a
    /// refresh rate program and change the source timing in the same gap
    /// between two frames. linux: dsi_panel_switch, dsi_panel_post_switch.
    pub async fn apply<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        set: Set<'_>,
    ) -> Result<()> {
        self.running()?;
        if set.validate()? == 0 {
            return Err(Error::Invalid(Invalid::Empty));
        }
        enter(h, &mut self.state, State::Busy);
        let r = set.send_with(b, h, &mut self.dwell).await;
        self.finish(h, r, State::Running)
    }
    async fn monitor<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let mut data = [0; 64];
        for check in self.cfg.checks {
            let rx = &mut data[..check.expected.len()];
            check
                .request
                .reader()?
                .execute_with(b, h, rx, &mut self.dwell)
                .await?;
            for (i, (&got, &expected)) in rx.iter().zip(check.expected).enumerate() {
                if !matches(got, expected, check.mask.get(i).copied().unwrap_or(255)) {
                    return Err(Error::Device(Fault::Status(got)));
                }
            }
        }
        Ok(())
    }
    /// Select a status page, verify response sizes and masked data and
    /// restore the page even on a failed check. Skip I/O after removal.
    pub async fn check<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.running()?;
        if self.cfg.checks.is_empty() {
            return Err(Error::Unsupported(Unsupported::Status));
        }
        enter(h, &mut self.state, State::Busy);
        let mut r = async {
            self.cfg.read_on.send_with(b, h, &mut self.dwell).await?;
            self.monitor(b, h).await
        }
        .await;
        if r != Err(Error::Gone) {
            let restore = self.cfg.read_off.send_with(b, h, &mut self.dwell).await;
            if r.is_ok() || restore == Err(Error::Gone) {
                r = restore;
            }
        }
        self.finish(h, r, State::Running)
    }
    /// Send the pre-off set while video and the DSI host are still active.
    /// After video stops use [Self::disable] for the remaining commands.
    pub async fn pre_disable<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::Running | State::Enabled | State::Failed) {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Busy);
        self.settle_power(h).await;
        let result = self.cfg.pre_off.send_with(b, h, &mut self.dwell).await;
        self.finish(h, result, State::PreDisabled)
    }

    /// Send the off program after turning off the backlight and before
    /// disabling the DSI transport.
    pub async fn disable<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::PreDisabled {
            self.pre_disable(b, h).await?;
        }
        enter(h, &mut self.state, State::Busy);
        let r = async {
            self.dwell.hold(h, self.cfg.off_delay).await;
            self.cfg.off.send_with(b, h, &mut self.dwell).await?;
            self.cfg.after.send_with(b, h, &mut self.dwell).await
        }
        .await;
        self.finish(h, r, State::Stopped)
    }
}
pub(crate) const fn matches(got: u8, expected: u8, mask: u8) -> bool {
    (got ^ expected) & mask == 0
}
