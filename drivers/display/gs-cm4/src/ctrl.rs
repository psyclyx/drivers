//! CM4 OLED power, refresh control and runtime settings.
mod temperature;
mod timing;
use crate::{
    Acl, Error, Fault, Insertion, Invalid, LaneRate, Rate, Resolution, Result, Revision, Settings,
    command::{Group, ffc},
    link::Link,
    mode::{dbi, opr},
};
use core::time::Duration;
use dsi::{Channel, Dsi, dcs};
use gpio::{Gpio, Line};
use hw::{
    Bound, Diag, Instant, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::delay,
};
pub use temperature::{ThermalEvent, ThermalOutcome};

const BAD: Error = Error::Invalid(Invalid::State);
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Hardware state unknown.
    Attached,
    /// Hardware reset in progress.
    Reset,
    /// Panel powered and reset.
    Prepared,
    /// Register group in progress.
    Changing,
    /// Active scan.
    Running,
    /// Low-power display.
    Ambient,
    /// FFC disabled for host clock change.
    Frequency,
    /// Backlight command issued. A newer TE is still required.
    Settling,
    /// Display off, all supplies retained, DDIC awake.
    Blank,
    /// Sleep mode or powered off.
    Stopped,
    /// Communication or reset failure.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Reset => Reset,
        Prepared => Configured,
        Changing => Handoff,
        Running => Running,
        Ambient => Running,
        Frequency => Configured,
        Settling => Handoff,
        Blank => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Minimum panel delays.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Deasserted, asserted and settling reset times.
    pub reset: [Duration; 3],
    /// Exit sleep.
    pub wake: Duration,
    /// Display off.
    pub off: Duration,
    /// Enter sleep.
    pub sleep: Duration,
    /// Wait before disabling AOD.
    pub aod: Duration,
    /// Frame boundary guard.
    pub margin: Duration,
    /// Expected DCS transmission overhead for presentation alignment.
    pub command: Duration,
    /// Maximum time to observe a usable TE or the next frame boundary.
    pub te: Bound,
    /// Interval between normal-mode temperature requests.
    pub normal_work: Duration,
}

impl Timeouts {
    /// linux: gs_cm4 reset_timing_ms, cm4_enable, cm4_disable and
    /// gs_panel_wait_for_vsync_done.
    pub const LINUX: Self = Self {
        reset: [ms(1), ms(1), ms(5)],
        wake: ms(120),
        off: ms(20),
        sleep: ms(100),
        aod: ms(5),
        margin: ms(1),
        command: ms(2),
        // Allow a full 30 Hz frame and additional scheduling latency.
        te: Bound::new(ms(50), us(100)),
        // linux: panel-gs-cm4.c normal_mode_work_delay_ms.
        normal_work: ms(30_000),
    };
}
/// Panel identity and signaling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// DSI virtual channel.
    pub channel: Channel,
    /// DDIC revision.
    pub revision: Revision,
    /// Send commands in low-power mode.
    pub lp: bool,
    /// TE2 rising edge.
    pub rise: u16,
    /// TE2 falling edge.
    pub fall: u16,
    /// Delay configuration.
    pub timeouts: Timeouts,
}

impl Config {
    /// Set up standard high-speed DCS and the nominal TE2 pulse.
    pub const fn new(channel: Channel, revision: Revision) -> Self {
        Self {
            channel,
            revision,
            lp: false,
            rise: 0x20,
            fall: 0x57,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Extension and manufacturing bytes from the display, in wire order.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Identity {
    /// DA, DB, DC and A1 read individually before unlocking.
    pub extension: [u8; 4],
    /// Five bytes from the protected SLSI ID register D6.
    pub serial: [u8; 5],
}
impl Identity {
    /// linux: gs_panel_first_enable_helper, cm4_get_panel_rev.
    pub const fn revision(self) -> Revision {
        Revision::from_id(u32::from_le_bytes(self.extension))
    }
}
/// Runtime state for a single panel.
pub struct Controller {
    cfg: Config,
    state: State,
    current: Option<Settings>,
    clock: LaneRate,
    acl: Acl,
    temperature: temperature::Work,
    frame: u8,
    last_rate: Option<Rate>,
    partial: bool,
    last_light: Instant,
    dwell: dsi::Dwell,
}
impl Controller {
    /// Attach without bus access.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.rise >= cfg.fall
            || cfg.fall > 4095
            || !cfg.timeouts.te.is_paced()
            || cfg.timeouts.normal_work.is_zero()
        {
            return Err(Error::Invalid(Invalid::Timing));
        }
        Ok(Self {
            cfg,
            state: State::Attached,
            current: None,
            clock: LaneRate::Standard,
            acl: Acl::Off,
            temperature: temperature::Work::default(),
            frame: 0,
            last_rate: None,
            partial: false,
            last_light: Instant::ZERO,
            dwell: dsi::Dwell::default(),
        })
    }
    /// Lifecycle state, including pending clock changes.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last committed settings.
    pub const fn settings(&self) -> Option<Settings> {
        self.current
    }
    /// Compensation profile.
    pub const fn lane_rate(&self) -> LaneRate {
        self.clock
    }
    /// Applied adaptive current limit.
    pub const fn current_limit(&self) -> Acl {
        self.acl
    }
    fn active(&self) -> Result<Settings> {
        match self.state {
            State::Running | State::Ambient => self.current.ok_or(BAD),
            State::Frequency | State::Settling => Err(Error::Invalid(Invalid::Pending)),
            _ => Err(BAD),
        }
    }
    fn clear(&mut self) {
        self.current = None;
        self.partial = false;
        self.acl = Acl::Off;
        self.temperature = temperature::Work::default();
        self.clock = LaneRate::Standard;
        self.frame = 0;
        self.last_rate = None;
    }
    /// Complete a pending reset, ambient, display-off or sleep transition delay.
    /// Quiesce any interrupted host or GPIO transfer first. Call before
    /// an external reset or power cut. Managed reset and shutdown do
    /// this automatically.
    pub async fn settle_power(&mut self, h: &(impl Sleep + ?Sized)) {
        self.dwell.settle(h).await;
    }
    /// Signal external reset completion.
    pub fn prepared(&mut self, h: &(impl Diag + ?Sized)) {
        self.clear();
        enter(h, &mut self.state, State::Prepared);
    }
    /// Execute the panel's deassert/assert/release reset sequence.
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

    /// Execute reset through a configured bus-backed output.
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
        self.reset_inner(g, line, b, h, crate::power::gpio).await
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
        self.clear();
        for (level, pause) in [false, true, false]
            .into_iter()
            .zip(self.cfg.timeouts.reset)
        {
            if let Err(e) = self
                .dwell
                .run(h, pause, async || line.drive(g, b, h, level).await)
                .await
            {
                enter(h, &mut self.state, State::Failed);
                return Err(map(e));
            }
        }
        self.prepared(h);
        Ok(())
    }

    pub(crate) fn power_down(&mut self, h: &(impl Diag + ?Sized), complete: bool) {
        self.clear();
        enter(
            h,
            &mut self.state,
            if complete {
                State::Stopped
            } else {
                State::Changing
            },
        );
    }

    /// Revision in use for command generation, compensation and brightness limits.
    pub const fn revision(&self) -> Revision {
        self.cfg.revision
    }

    /// Probe the build and serial after reset or on an inherited link,
    /// before enabling or adopting the display. A failed operation leaves
    /// the previous revision untouched and requires a fresh reset.
    pub async fn identify<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Identity> {
        let old = self.state;
        if !matches!(old, State::Attached | State::Prepared) {
            return Err(BAD);
        }
        enter(h, &mut self.state, State::Changing);
        let result = Link::new(b, h, self.cfg).identify().await;
        if let Ok(id) = result {
            self.cfg.revision = id.revision();
            enter(h, &mut self.state, old);
        } else {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }

    fn commit_state(
        &mut self,
        h: &(impl Diag + hw::Clock + ?Sized),
        settings: Settings,
        result: Result<()>,
    ) -> Result<()> {
        if result.is_err() || settings.mode.low_power() {
            self.temperature = temperature::Work::default();
        } else {
            self.temperature.arm(h.now(), self.cfg.timeouts.normal_work);
        }
        if result.is_err() {
            self.current = None;
            enter(h, &mut self.state, State::Failed);
        } else {
            self.current = Some(settings);
            enter(
                h,
                &mut self.state,
                if settings.mode.low_power() {
                    State::Ambient
                } else {
                    State::Running
                },
            );
        }
        result
    }
    /// Read the five-byte SLSI manufacturing ID while the panel is awake.
    pub async fn id<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<[u8; 5]> {
        let s = self.active()?;
        enter(h, &mut self.state, State::Changing);
        let mut id = [0; 5];
        let result = Link::new(b, h, self.cfg)
            .protected_read(0xd6, None, &mut id)
            .await;
        self.commit_state(h, s, result)?;
        Ok(id)
    }
    /// Read DCS power mode and verify the panel is awake and displaying.
    pub async fn check<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        let value = Link::new(b, h, self.cfg).status().await?;
        if value & 0x1c != 0x1c {
            return Err(Error::Device(Fault::Status(value)));
        }
        Ok(value)
    }
    /// Adopt known firmware settings after checking the display power
    /// mode. The host supplies settings it cannot query via DCS.
    pub async fn adopt<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        s: Settings,
        clock: LaneRate,
    ) -> Result<()> {
        if self.state != State::Attached {
            return Err(BAD);
        }
        s.validate()?;
        self.check(b, h).await?;
        self.clock = clock;
        self.acl = s.features.acl;
        self.commit_state(h, s, Ok(()))
    }
    fn frame_delay(&self, rate: Rate) -> Duration {
        // linux: gs_panel_wait_for_vsync_done fallback without a CRTC.
        us(1_000_000u64.div_ceil(u64::from(rate as u8))).saturating_add(self.cfg.timeouts.margin)
    }
    async fn begin_change<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        prev: Settings,
        next: Settings,
    ) {
        if prev.mode.low_power() && !next.mode.low_power() {
            // linux: cm4_set_nolp_mode waits for VSYNC before manual
            // 30 Hz. Cancellation here leaves the panel untouched.
            delay(h, self.frame_delay(Rate::Hz30)).await;
        }
        enter(h, &mut self.state, State::Changing);
    }
    async fn cold<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        link: &mut Link<'_, B, H>,
        s: Settings,
    ) -> Result<()> {
        link.compression(s.mode.resolution).await?;
        self.dwell
            .run(link.h, self.cfg.timeouts.wake, async || {
                link.write(&[dcs::SLEEP_OUT]).await
            })
            .await?;
        link.write(&[dcs::TE_ON]).await?;
        link.full(Resolution::Wqhd).await?;
        link.group(&Group::init()?).await?;
        link.group(&Group::te2(s.features.te2, self.cfg.rise, self.cfg.fall)?)
            .await?;
        link.group(&Group::scaler(s.mode.resolution)?).await?;
        self.drive(link, None, s).await?;
        link.write(&[dcs::DISPLAY_ON]).await
    }
    /// Cold start after reset with a configured host and matching PPS.
    pub async fn enable<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        s: Settings,
    ) -> Result<()> {
        if self.state != State::Prepared {
            return Err(BAD);
        }
        s.validate()?;
        enter(h, &mut self.state, State::Changing);
        let result = self.cold(&mut Link::new(b, h, self.cfg), s).await;
        self.commit_state(h, s, result)
    }
    async fn peak<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut Link<'_, B, H>,
        s: Settings,
        hold: Duration,
    ) -> Result<()> {
        self.dwell
            .run(l.h, hold, async || {
                l.group(&Group::peak(s.mode, s.features.operation)?).await
            })
            .await
    }
    async fn leave_lp<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut Link<'_, B, H>,
        s: Settings,
    ) -> Result<()> {
        let frame = self.frame_delay(Rate::Hz30);
        self.peak(l, s, frame.saturating_add(self.cfg.timeouts.aod))
            .await?;
        self.dwell
            .run(l.h, frame, async || l.group(&Group::aod(false)?).await)
            .await
    }
    async fn enter_lp<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut Link<'_, B, H>,
        old: Settings,
    ) -> Result<()> {
        self.peak(l, old, self.frame_delay(old.mode.rate())).await?;
        l.group(&Group::aod(true)?).await
    }
    async fn dbi<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        l: &mut Link<'_, B, H>,
        value: u8,
    ) -> Result<()> {
        let mut g = Group::empty();
        g.at(0x67, &[0x69, value])?;
        l.group(&g).await
    }
    async fn light<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        l: &mut Link<'_, B, H>,
        old: Option<Settings>,
        s: Settings,
    ) -> Result<()> {
        let was_off = old.is_some_and(|o| !o.mode.low_power() && o.brightness == 0);
        if was_off && (s.brightness != 0 || s.mode.low_power()) {
            l.write(&[dcs::NORMAL]).await?;
        }
        if let Some(level) = s.dbv(self.cfg.revision) {
            l.brightness(level).await?;
        } else if !was_off {
            l.write(&[0x22]).await?;
        }
        Ok(())
    }
    async fn limit<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut Link<'_, B, H>,
        s: Settings,
    ) -> Result<()> {
        let mut target = Acl::Off;
        if !s.mode.low_power() && s.brightness >= 3726 && s.features.acl != Acl::Off {
            let mut b = [0; 2];
            l.protected_read(0x91, Some(0xe7), &mut b).await?;
            if opr(u16::from_be_bytes(b)).ok_or(Error::Device(Fault::Range))? > 85 {
                target = s.features.acl;
            }
        }
        if self.acl != target {
            l.write(&[0x55, target as u8]).await?;
            self.acl = target;
        }
        Ok(())
    }

    async fn restore<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut Link<'_, B, H>,
        res: Resolution,
    ) -> Result<()> {
        if self.partial {
            l.full(res).await?;
            self.partial = false;
        }
        Ok(())
    }

    async fn drive<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut Link<'_, B, H>,
        old: Option<Settings>,
        s: Settings,
    ) -> Result<()> {
        let was_lp = old.is_some_and(|o| o.mode.low_power());
        let lp = s.mode.low_power();
        let changed = old.is_some_and(|o| o.mode.resolution != s.mode.resolution);
        let f = s.features;
        if let Some(prev) = old {
            // Linux bridge_mode_set_enter_lp_mode disables HBM while
            // normal scan is still running. Restore IRC before AOD.
            if !was_lp && lp {
                if prev.features.hbm != crate::Hbm::Off {
                    let mut normal = prev;
                    normal.features.hbm = crate::Hbm::Off;
                    l.write(&[dcs::CONTROL, normal.features.control()]).await?;
                    l.group(&Group::features(normal, self.cfg.revision, Some(prev))?)
                        .await?;
                }
                self.limit(l, s).await?;
            }
            if was_lp && !lp {
                self.leave_lp(l, prev).await?;
            }
            if changed {
                delay(l.h, self.frame_delay(prev.mode.rate())).await;
                l.compression(s.mode.resolution).await?;
                l.group(&Group::scaler(s.mode.resolution)?).await?;
            }
            if prev.mode != s.mode {
                self.restore(l, s.mode.resolution).await?;
            }
            if f.te2 != prev.features.te2 || was_lp && !lp {
                l.group(&Group::te2(f.te2, self.cfg.rise, self.cfg.fall)?)
                    .await?;
            }
        }
        let full = old.is_none() || changed || lp != was_lp;
        if lp {
            if !was_lp {
                self.enter_lp(l, old.unwrap_or(s)).await?;
            }
            if full || old.is_some_and(|o| o.features.insertion != f.insertion) {
                l.group(&Group::low_power(f.insertion)?).await?;
                self.dbi(l, 60).await?;
            }
        } else {
            let before = old.map(|o| o.features);
            let control = full || before.is_some_and(|p| p.control() != f.control());
            let lowering =
                !full && f.hbm == crate::Hbm::Off && before.is_some_and(|p| p.hbm != f.hbm);
            if lowering {
                l.write(&[dcs::CONTROL, f.control()]).await?;
            }
            if full
                || old.is_some_and(|o| {
                    o.mode != s.mode
                        || o.features.hbm != f.hbm
                        || o.features.operation != f.operation
                        || o.features.insertion != f.insertion
                        || o.features.changeable_te != f.changeable_te
                        || o.features.early_exit != f.early_exit
                })
            {
                let group = Group::features(s, self.cfg.revision, if full { None } else { old })?;
                l.group(&group).await?;
            }
            if control && !lowering {
                l.write(&[dcs::CONTROL, f.control()]).await?;
            }
        }
        if full || old.is_some_and(|o| o.brightness != s.brightness) {
            self.light(l, old, s).await?;
        }
        if full || old.is_some_and(|o| o.features.insertion != s.features.insertion) {
            self.frame = 0;
            self.last_rate = None;
        }
        self.limit(l, s).await?;
        if lp && !was_lp {
            delay(l.h, self.frame_delay(Rate::Hz30)).await;
        }
        Ok(())
    }
    /// Reconcile resolution, refresh, self-refresh, HBM, dimming, TE2
    /// and brightness. The caller synchronizes any host mode change.
    pub async fn update<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        s: Settings,
    ) -> Result<()> {
        s.validate()?;
        let old = self.active()?;
        if old == s {
            return Ok(());
        }
        self.begin_change(h, old, s).await;
        let result = self
            .drive(&mut Link::new(b, h, self.cfg), Some(old), s)
            .await;
        self.commit_state(h, s, result)
    }
    /// Change brightness without reprogramming panel timing.
    pub async fn brightness<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
    ) -> Result<()> {
        let mut s = self.active()?;
        s.brightness = level;
        self.update(b, h, s).await
    }
    /// Switch automatic self-refresh on at the requested floor. Pass
    /// None to resume fixed or variable scan without frame insertion.
    pub async fn idle<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        minimum: Option<crate::Idle>,
    ) -> Result<()> {
        let mut s = self.active()?;
        s.features.insertion = minimum.map_or(Insertion::Off, Insertion::Auto);
        self.update(b, h, s).await
    }
    /// Explicit frame insertion for a variable refresh scan.
    pub async fn insert_frame<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let s = self.active()?;
        if !matches!(s.features.insertion, Insertion::Manual(_)) {
            return Err(BAD);
        }
        let mut g = Group::empty();
        g.add(&[0xf7, 2])?;
        enter(h, &mut self.state, State::Changing);
        let result = Link::new(b, h, self.cfg).group(&g).await;
        self.commit_state(h, s, result)
    }
    fn check_rate(&self, rate: Rate) -> Result<Settings> {
        let settings = self.active()?;
        if !settings.mode.low_power() && rate as u8 > settings.mode.rate() as u8 {
            return Err(Error::Invalid(Invalid::Mode));
        }
        Ok(settings)
    }

    /// Refresh DBI reference, on-pixel ratio and optional temperature
    /// compensation at a frame boundary. Pass the actual frame rate.
    pub async fn commit<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rate: Rate,
        milli_c: Option<i32>,
    ) -> Result<()> {
        let s = self.check_rate(rate)?;
        if s.mode.low_power() {
            return Ok(());
        }
        enter(h, &mut self.state, State::Changing);
        let mut link = Link::new(b, h, self.cfg);
        let result = async {
            if !matches!(
                s.features.insertion,
                Insertion::Auto(_) | Insertion::Floor(Rate::Hz120) | Insertion::Manual(Rate::Hz120)
            ) && (self.last_rate != Some(rate) || matches!(rate, Rate::Hz80 | Rate::Hz120))
            {
                self.dbi(&mut link, dbi(rate, self.frame)).await?;
                if matches!(rate, Rate::Hz80 | Rate::Hz120) {
                    self.frame = self.frame.wrapping_add(1);
                }
                self.last_rate = Some(rate);
            }
            self.limit(&mut link, s).await?;
            if let Some(t) = milli_c {
                self.compensate(&mut link, t).await?;
            }
            Ok(())
        }
        .await;
        self.commit_state(h, s, result)
    }
    /// Disable frequency compensation immediately before a host rate change.
    pub async fn pre_ffc<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.active()?;
        let mut g = Group::empty();
        g.at(0x36, &[0xc5, 0x10])?;
        enter(h, &mut self.state, State::Changing);
        let result = Link::new(b, h, self.cfg).group(&g).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Frequency
            } else {
                State::Failed
            },
        );
        result
    }
    /// Re-enable FFC with the matching four-lane correction. To abort a
    /// rate change, keep the old clock and pass its previous profile.
    pub async fn post_ffc<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        clock: LaneRate,
    ) -> Result<()> {
        if self.state != State::Frequency {
            return Err(BAD);
        }
        let s = self.current.ok_or(BAD)?;
        let mut g = Group::empty();
        if clock != self.clock {
            g.at(0x37, &ffc(clock))?;
        }
        g.at(0x36, &[0xc5, 0x11])?;
        enter(h, &mut self.state, State::Changing);
        let result = Link::new(b, h, self.cfg).group(&g).await;
        self.commit_state(h, s, result)?;
        self.clock = clock;
        Ok(())
    }
    /// Set a full-width, slice-aligned command window before an update.
    /// Derive it with [Resolution::damage] and configure the host, mixer
    /// and source crop to match. Pass [Resolution::bounds] to restore.
    /// A mode change automatically restores a shortened address window.
    pub async fn window<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        r: fb::Rect,
    ) -> Result<()> {
        let s = self.active()?;
        if s.mode.resolution.damage(r)? != r {
            return Err(Error::Invalid(Invalid::Region));
        }
        let range = s
            .mode
            .link(self.cfg.channel)
            .window(r)
            .map_err(|_| Error::Invalid(Invalid::Region))?;
        enter(h, &mut self.state, State::Changing);
        let result = Link::new(b, h, self.cfg).window(range).await;
        self.commit_state(h, s, result)?;
        self.partial = r != s.mode.resolution.bounds();
        Ok(())
    }

    /// Force peak manual scan and turn the display off without entering
    /// sleep. Keep all supplies, pins and host clock settings unchanged.
    /// linux: cm4_disable in GPANEL_STATE_BLANK.
    pub async fn blank<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let s = self.active()?;
        let mut l = Link::new(b, h, self.cfg);
        self.temperature = temperature::Work::default();
        enter(h, &mut self.state, State::Changing);
        let result = async {
            self.peak(&mut l, s, Duration::ZERO).await?;
            self.dwell
                .run(h, self.cfg.timeouts.off, async || {
                    l.write(&[dcs::DISPLAY_OFF]).await
                })
                .await
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Blank
            } else {
                State::Failed
            },
        );
        result
    }

    async fn resume<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        l: &mut Link<'_, B, H>,
        prev: Settings,
        s: Settings,
    ) -> Result<()> {
        // Reprogram compression and timing as on a mode switch. The DDIC
        // retains both the AOD state and the independent pixel-off latch.
        if prev.mode.low_power() && !s.mode.low_power() {
            self.leave_lp(l, prev).await?;
        }
        if !prev.mode.low_power() && prev.brightness == 0 {
            l.write(&[dcs::NORMAL]).await?;
        }
        l.compression(s.mode.resolution).await?;
        l.group(&Group::scaler(s.mode.resolution)?).await?;
        self.restore(l, s.mode.resolution).await?;
        l.group(&Group::te2(s.features.te2, self.cfg.rise, self.cfg.fall)?)
            .await?;
        self.drive(l, None, s).await?;
        l.write(&[dcs::DISPLAY_ON]).await
    }

    /// Resume after [Self::blank] without a panel reset, sleep-out delay
    /// or FFC reset. Prepare the matching link before issuing commands.
    pub async fn unblank<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        s: Settings,
    ) -> Result<()> {
        if self.state != State::Blank {
            return Err(BAD);
        }
        let prev = self.current.ok_or(BAD)?;
        s.validate()?;
        self.begin_change(h, prev, s).await;
        let result = self.resume(&mut Link::new(b, h, self.cfg), prev, s).await;
        self.commit_state(h, s, result)
    }

    /// Blank if needed, then put the display to sleep before power removal.
    pub async fn disable<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Blank {
            self.blank(b, h).await?;
        }
        enter(h, &mut self.state, State::Changing);
        let mut link = Link::new(b, h, self.cfg);
        let result = self
            .dwell
            .run(h, self.cfg.timeouts.sleep, async || {
                link.write(&[dcs::SLEEP_IN]).await
            })
            .await;
        self.clear();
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
}
