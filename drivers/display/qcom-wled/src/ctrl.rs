//! PM6150L and PM8150L WLED control and string calibration.
use crate::{
    Config, Error, Fault, Invalid, Light, Modulator, Result, Source, Status,
    error::bus,
    regs::{
        BRIGHT, CLEAR, CURRENT, ENABLE, FEEDBACK, FLASH_CTL, FLASH_SINKS, HOLD, ILIM, MOD_A, MOD_B,
        MOD_SYNC, OVP, OVP_TIMER, PBUS_SYNC, REV, RT, SELECT, SINKS, SOURCE, STATUS, SWITCH, SYNC,
        TEST4, TIMER, WIDTH,
    },
    wire,
};
use core::time::Duration;
use hw::{Diag, Sleep, lifecycle::enter, time::ms, wait::delay};
use spmi::{Peripheral, Spmi};

/// Fixed WLED5 settling intervals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Minimum delay after converter enable.
    pub soft_start: Duration,
    /// Additional delay before sampling at low current.
    pub hold: Duration,
}
impl Timeouts {
    /// linux: wled_module_enable and wled5_sample_hold_control.
    pub const LINUX: Self = Self {
        soft_start: ms(10),
        hold: ms(5),
    };
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Description validated.
    Attached,
    /// Reading existing state or applying limits.
    Handoff,
    /// Ready to set brightness.
    Running,
    /// Programming output or flash.
    Busy,
    /// Characterizing strings.
    Testing,
    /// Converter and flash disabled.
    Stopped,
    /// Stop before reconfiguring.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Handoff => Handoff,
        Running => Running,
        Busy => Running,
        Testing => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// One WLED5 controller and its sinks.
pub struct Controller {
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) good: u8,
    pub(crate) light: Option<Light>,
    level: u16,
    rev: u8,
    calibrated: bool,
    ovps: u8,
    hold_pending: bool,
}
struct Boot {
    revision: u8,
    strings: u8,
    level: u16,
    light: Option<Light>,
}
// Verify only stable configuration bits, never sync strobes or status.
pub(crate) async fn field<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
    page: Peripheral,
    b: &mut B,
    h: &H,
    reg: u8,
    mask: u8,
    value: u8,
) -> Result<()> {
    if !page
        .update_checked(b, h, reg, mask, value)
        .await
        .map_err(bus)?
    {
        return Err(Error::Device(Fault::Latch(reg)));
    }
    Ok(())
}
pub(crate) async fn latch<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
    p: Peripheral,
    b: &mut B,
    h: &H,
    r: u8,
    value: u8,
) -> Result<()> {
    p.write(b, h, r, &[0]).await.map_err(bus)?;
    p.write(b, h, r, &[value]).await.map_err(bus)
}
impl Controller {
    /// Preflight all limits without accessing the PMIC.
    pub fn new(cfg: Config) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            cfg,
            state: State::Attached,
            good: cfg.strings,
            light: None,
            level: 0,
            rev: 0,
            calibrated: false,
            ovps: 0,
            hold_pending: false,
        })
    }
    /// Lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last applied brightness. Zero means off.
    pub const fn level(&self) -> u16 {
        self.level
    }
    /// Usable string mask, including calibration results.
    pub const fn strings(&self) -> u8 {
        self.good
    }
    /// Revision used for sample-and-hold selection.
    pub const fn revision(&self) -> u8 {
        self.rev
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }
    fn bank(&self) -> u8 {
        (self.cfg.path as u8) * 16
    }
    /// Read live converter faults and interrupt status.
    pub async fn status<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        let control = self.cfg.control;
        let rt = control.byte(b, h, RT).await.map_err(bus)?;
        let mut data = [0; 2];
        control.read(b, h, STATUS, &mut data).await.map_err(bus)?;
        Ok(Status {
            power: data[0],
            fault: data[1],
            rt,
        })
    }
    /// Adopt a matching firmware configuration without changing it. After
    /// a mismatch, keep the supply on through [`Self::stop`] and reconfigure.
    pub async fn handoff<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Attached {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Handoff);
        match self.inspect(b, h).await {
            Ok(boot) => {
                self.rev = boot.revision;
                self.good = boot.strings;
                self.level = boot.level;
                self.light = boot.light;
                enter(h, &mut self.state, State::Running);
                Ok(())
            }
            Err(e) => {
                enter(h, &mut self.state, State::Failed);
                Err(e)
            }
        }
    }

    async fn inspect<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Boot> {
        let cfg = &self.cfg;
        let sink = cfg.sink;
        let control = cfg.control;
        let revision = control.byte(b, h, REV).await.map_err(bus)?;
        let on = control.byte(b, h, ENABLE).await.map_err(bus)? & 128 != 0;
        let strings = sink.byte(b, h, SINKS).await.map_err(bus)? >> 4;
        if strings == 0 || strings & !cfg.strings != 0 {
            return Err(Error::Device(Fault::Strings));
        }
        let mut limits = [0; 3];
        control.read(b, h, SWITCH, &mut limits).await.map_err(bus)?;
        if cfg
            .switch_khz
            .and_then(wire::frequency)
            .is_some_and(|k| k != limits[0] & 15)
            || cfg.ovp_mv != 38_500 - u16::from(limits[1] & 15) * 1500
            || cfg.boost_ma != 525 + u16::from(limits[2] & 7) * 175
        {
            return Err(Error::Invalid(Invalid::Limit));
        }
        for i in 0..4 {
            if strings & (1 << i) == 0 {
                continue;
            }
            let mut route = [0; 2];
            sink.read(b, h, CURRENT + 16 * i, &mut route)
                .await
                .map_err(bus)?;
            if u16::from(route[0] & 15) * 2500 != cfg.current_ua {
                return Err(Error::Invalid(Invalid::Limit));
            }
            if route[1] & 3 != cfg.path as u8 {
                return Err(Error::Invalid(Invalid::Config));
            }
        }
        let mut path = [0; 5];
        sink.read(b, h, MOD_A + self.bank(), &mut path)
            .await
            .map_err(bus)?;
        if path[0] & 128 == 0 || path[1] & 3 != cfg.source as u8 || path[2] & 1 != cfg.width as u8 {
            return Err(Error::Invalid(Invalid::Config));
        }
        let level = if on {
            let n = u16::from_le_bytes([path[3], path[4]]) & cfg.width.max_level();
            if n == 0 {
                return Err(Error::Invalid(Invalid::State));
            }
            n
        } else {
            0
        };
        let mut pulse = [0; 3];
        sink.read(b, h, FLASH_CTL, &mut pulse).await.map_err(bus)?;
        let light = match pulse[0] & 0xc0 {
            0 => None,
            64 => Some(Light::Torch),
            128 => Some(Light::Flash),
            _ => return Err(Error::Invalid(Invalid::State)),
        };
        if let Some(flash) = cfg.flash {
            if pulse[1] >> 4 != strings
                || sink.byte(b, h, TIMER).await.map_err(bus)? != flash.timers()?
            {
                return Err(Error::Invalid(Invalid::Config));
            }
            if light.is_some_and(|l| (pulse[2] & 15) * 5 > flash.profile(l).ma) {
                return Err(Error::Invalid(Invalid::Limit));
            }
        } else if light.is_some() {
            return Err(Error::Invalid(Invalid::State));
        }
        let status = self.status(b, h).await?;
        if status.tripped() || status.ovp() {
            return Err(Error::Device(Fault::Converter(status.fault)));
        }
        Ok(Boot {
            revision,
            strings,
            level,
            light,
        })
    }
    async fn drive<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        mask: u8,
        on: bool,
    ) -> Result<()> {
        field(self.cfg.control, b, h, reg, mask, if on { mask } else { 0 }).await
    }

    async fn power<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        let control = self.cfg.control;
        control
            .write(b, h, PBUS_SYNC, &[if on { 0 } else { 3 }])
            .await
            .map_err(bus)?;
        self.drive(b, h, ENABLE, 128, on).await?;
        if on {
            self.cfg.sink.write(b, h, CLEAR, &[0]).await.map_err(bus)?;
            delay(h, self.cfg.timeouts.soft_start).await;
        }
        Ok(())
    }
    async fn sinks<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mask: u8,
    ) -> Result<()> {
        let sink = self.cfg.sink;
        field(sink, b, h, SINKS, 0xf0, mask << 4).await?;
        field(
            sink,
            b,
            h,
            FLASH_SINKS,
            0xf0,
            if self.cfg.flash.is_some() {
                mask << 4
            } else {
                0
            },
        )
        .await?;
        sink.update(b, h, SYNC, 15, 0).await.map_err(bus)?;
        sink.update(b, h, SYNC, 15, 15).await.map_err(bus)
    }
    async fn setup<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let cfg = self.cfg;
        let control = cfg.control;
        let sink = cfg.sink;
        self.rev = control.byte(b, h, REV).await.map_err(bus)?;
        self.off(b, h).await?;
        self.setup_flash(b, h).await?;
        field(control, b, h, OVP, 15, ((38500 - cfg.ovp_mv) / 1500) as u8).await?;
        field(control, b, h, ILIM, 7, ((cfg.boost_ma - 525) / 175) as u8).await?;
        if let Some(v) = cfg.switch_khz.and_then(wire::frequency) {
            field(control, b, h, SWITCH, 15, v).await?;
        }
        for i in 0..4 {
            if cfg.strings & (1 << i) != 0 {
                field(
                    sink,
                    b,
                    h,
                    CURRENT + 16 * i,
                    15,
                    (cfg.current_ua / 2500) as u8,
                )
                .await?;
                field(sink, b, h, SELECT + 16 * i, 3, cfg.path as u8).await?;
            }
        }
        field(sink, b, h, SOURCE + self.bank(), 3, cfg.source as u8).await?;
        for (r, path) in [(MOD_A, Modulator::A), (MOD_B, Modulator::B)] {
            field(sink, b, h, r, 128, u8::from(cfg.path == path) << 7).await?;
        }
        field(sink, b, h, WIDTH + self.bank(), 1, cfg.width as u8).await?;
        field(control, b, h, FEEDBACK, 7, 0).await?;
        self.sinks(b, h, cfg.strings).await?;
        self.good = cfg.strings;
        self.calibrated = false;
        self.ovps = 0;
        let status = self.status(b, h).await?;
        if status.tripped() || status.ovp() && !cfg.auto_calibrate {
            return Err(Error::Device(Fault::Converter(status.fault)));
        }
        if status.ovp() {
            let d = self.debounce(b, h).await?;
            delay(h, ms(d)).await;
            let confirmed = self.status(b, h).await?;
            if confirmed.tripped() {
                return Err(Error::Device(Fault::Converter(confirmed.fault)));
            }
            if confirmed.ovp() {
                self.test(b, h).await?;
            }
        }
        Ok(())
    }
    /// Blank, program current, voltage, routing and safety timers, and
    /// test strings if an initial OVP indication persists.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Handoff);
        let r = self.setup(b, h).await;
        self.finish(b, h, r).await
    }
    async fn set<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        n: u16,
    ) -> Result<()> {
        let sink = self.cfg.sink;
        sink.write(b, h, BRIGHT + self.bank(), &n.to_le_bytes())
            .await
            .map_err(bus)?;
        sink.update(b, h, MOD_SYNC, 3, 0).await.map_err(bus)?;
        sink.update(b, h, MOD_SYNC, 3, 1 << (self.cfg.path as u8))
            .await
            .map_err(bus)
    }
    fn hold_field(&self) -> (u8, u8) {
        if self.rev >= 6 {
            (HOLD, 1)
        } else {
            (TEST4, 32)
        }
    }

    /// A cancelled SPMI update may have already reached the control page.
    async fn restore_hold<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.hold_pending {
            let (reg, mask) = self.hold_field();
            self.drive(b, h, reg, mask, true).await?;
            self.hold_pending = false;
        }
        Ok(())
    }
    async fn apply<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        n: u16,
    ) -> Result<()> {
        if n == 0 {
            return self.power(b, h, false).await;
        }
        self.set(b, h, n).await?;
        if self.level != 0 {
            return Ok(());
        }
        let hold = self.cfg.source == Source::None && n <= self.cfg.width.max_level().div_ceil(100);
        if hold {
            let (reg, mask) = self.hold_field();
            self.hold_pending = true;
            self.drive(b, h, reg, mask, false).await?;
        }
        self.power(b, h, true).await?;
        if hold {
            delay(h, self.cfg.timeouts.hold).await;
            self.restore_hold(b, h).await?;
        }
        Ok(())
    }
    /// Write and latch the level. Returns the actual nonzero floor or zero.
    pub async fn brightness<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        requested: u16,
    ) -> Result<u16> {
        self.running()?;
        if self.light.is_some() {
            return Err(Error::Invalid(Invalid::State));
        }
        let n = self
            .cfg
            .width
            .level(requested)
            .ok_or(Error::Invalid(Invalid::Level))?;
        if n == self.level {
            return Ok(n);
        }
        enter(h, &mut self.state, State::Busy);
        let r = self.apply(b, h, n).await;
        self.finish(b, h, r).await?;
        self.level = n;
        Ok(n)
    }
    async fn debounce<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u64> {
        Ok(wire::debounce(
            self.cfg.control.byte(b, h, OVP_TIMER).await.map_err(bus)?,
        ))
    }
    async fn test<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let control = self.cfg.control;
        let sink = self.cfg.sink;
        let t = ms(self.debounce(b, h).await?);
        self.drive(b, h, ENABLE, 128, false).await?;
        self.set(b, h, 512).await?;
        field(sink, b, h, SOURCE + self.bank(), 3, 0).await?;
        field(sink, b, h, SINKS, 0xf0, 0).await?;
        let mut good = 0;
        for i in 0..4 {
            if self.cfg.strings & (1 << i) == 0 {
                continue;
            }
            field(control, b, h, FEEDBACK, 7, i + 1).await?;
            field(sink, b, h, SINKS, 0xf0, 16 << i).await?;
            self.drive(b, h, ENABLE, 128, true).await?;
            delay(h, t).await;
            let status = self.status(b, h).await?;
            self.drive(b, h, ENABLE, 128, false).await?;
            if status.tripped() {
                return Err(Error::Device(Fault::Converter(status.fault)));
            }
            if !status.ovp() {
                good |= 1 << i;
            }
        }
        self.sinks(b, h, good).await?;
        field(sink, b, h, SOURCE + self.bank(), 3, self.cfg.source as u8).await?;
        field(control, b, h, FEEDBACK, 7, 0).await?;
        self.set(b, h, self.level).await?;
        self.good = good;
        if good == 0 {
            return Err(Error::Device(Fault::Strings));
        }
        if self.level != 0 {
            self.power(b, h, true).await?;
        }
        self.calibrated = true;
        self.ovps = 0;
        Ok(())
    }
    /// Test enabled strings individually and drop any with a persistent
    /// overvoltage indication. Use only with panel power available.
    pub async fn calibrate<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        self.running()?;
        if self.light.is_some() {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Testing);
        let result = self.test(b, h).await;
        self.finish(b, h, result).await?;
        Ok(self.good)
    }
    /// Handle a PMIC interrupt. Repeated OVP before calibration tests
    /// strings. A later OVP, overcurrent, short or failed status read
    /// turns everything off. Recover the bus and use [Self::stop] after
    /// cancelling the worker, even while sampling status.
    pub async fn on_irq<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        self.running()?;
        // The parent may have already acknowledged the PMIC interrupt.
        // Do not accept another brightness request until the fault and
        // timer status are accounted for.
        enter(h, &mut self.state, State::Busy);
        let r = self.status(b, h).await.and_then(|status| {
            if status.tripped()
                || status.ovp()
                    && (self.calibrated || !self.cfg.auto_calibrate || self.light.is_some())
            {
                Err(Error::Device(Fault::Converter(status.fault)))
            } else {
                Ok(status)
            }
        });
        let status = self.finish(b, h, r).await?;
        if status.ovp() {
            self.ovps = self.ovps.saturating_add(1);
            if self.ovps >= self.cfg.ovp_events {
                self.calibrate(b, h).await?;
            }
        }
        if self.light.is_some() && status.rt & 0x30 == 0 {
            self.flash_off(b, h).await?;
        }
        Ok(status)
    }
    async fn off<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let cleared = self.clear(b, h).await;
        if cleared == Err(Error::Gone) {
            return cleared;
        }
        self.power(b, h, false).await?;
        self.level = 0;
        self.restore_hold(b, h).await?;
        cleared
    }
    pub(crate) async fn finish<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized, T>(
        &mut self,
        b: &mut B,
        h: &H,
        r: Result<T>,
    ) -> Result<T> {
        if let Err(e) = r {
            enter(h, &mut self.state, State::Failed);
            if e != Error::Gone {
                self.off(b, h).await?;
            }
            return Err(e);
        }
        enter(h, &mut self.state, State::Running);
        r
    }
    /// Quiesce both paths, including after an interrupted operation.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Busy);
        let result = self.off(b, h).await;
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
