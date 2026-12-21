//! Chip discovery, mode application and streaming lifetime.
use super::control::Origin;
use super::{Applied, Chip, Controls, Exposure, Mode, Program, ResetTiming, Retries, byte};
use crate::{
    Buffers, Bus, Config, Controller, Fault, Invalid, Progress, Register, Result, State,
    Unsupported, Width, Write,
};
use core::time::Duration;
use hw::{Diag, Instant, Sleep, wait};
use i2c::Addr;

/// Sensor-specific polling bounds.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// Wait for frame counter 0xFF, including any initial delay.
    /// IMX858 also checks this before changing mode.
    pub standby: hw::Bound,
}
impl Timeouts {
    /// linux: s5kjn5_disable_streams, 20 samples at 5 ms.
    pub const LINUX: Self = Self {
        standby: hw::Bound::new(hw::time::ms(100), hw::time::ms(5)),
    };
}

/// A trusted register table and the properties it establishes. Tables
/// can program format, PLL, cropping, calibration and other mode data.
/// Keep streaming and exposure control under the owner. The driver
/// checks direct stream and hold writes. The caller also checks
/// indirect accesses, timing and chip-specific private registers.
#[derive(Clone, Copy, Debug)]
pub struct Setup<'a, C = Controls> {
    /// Expected capture timing and link.
    pub mode: Mode,
    /// Initial and mode-specific writes in device order. An empty slice
    /// adopts an already configured, stopped device.
    pub table: &'a [Write],
    /// Final settling time after the last table write.
    pub settle: Duration,
    /// Check output dimensions against the device after setup.
    pub verify: bool,
    /// Initial [Controls] or [Exposure] for the selected mode.
    pub controls: C,
}

/// I²C endpoint controlling one sensor and its bank selectors.
pub struct Sensor {
    pub(super) device: Controller<Addr>,
    pub(super) chip: Chip,
    pub(super) retries: Retries,
    timeouts: Timeouts,
    registers_at: Instant,
    stream_at: Instant,
    pub(super) origin: Option<Origin>,
    id: Option<u32>,
    pub(super) mode: Option<Mode>,
    pub(super) applied: Option<Applied>,
    pub(super) fast: bool,
}
impl Sensor {
    /// Construct an owner without electrical effects.
    pub fn new(address: Addr, chip: Chip) -> Result<Self> {
        Self::with_policy(address, chip, Timeouts::LINUX, Retries::LINUX)
    }
    /// Choose a standby bound and defect-read retry count.
    pub fn with_policy(
        address: Addr,
        chip: Chip,
        timeouts: Timeouts,
        retries: Retries,
    ) -> Result<Self> {
        if !timeouts.standby.is_paced() {
            return Err(Invalid::Interval.into());
        }
        chip.check()?;
        let cfg = Config::new(address, chip.address(), Width::U8);
        Ok(Self {
            device: Controller::new(cfg)?,
            chip,
            retries,
            timeouts,
            registers_at: Instant::ZERO,
            stream_at: Instant::ZERO,
            origin: None,
            id: None,
            mode: None,
            applied: None,
            fast: false,
        })
    }
    /// Record a cold-start or resume edge after reset release and
    /// master clock stabilization. Supply the later edge on the same
    /// monotonic clock used by [Self::start] and [Self::stream_on].
    /// Only register it on a new or stopped sensor. No I/O occurs.
    ///
    /// Each window extends any outstanding minimum. On cancellation the
    /// original deadlines survive, even through [Self::stop]. Re-arm on
    /// each reset. Omit this call only if the platform meets both limits.
    pub fn after_reset(&mut self, edge: Instant, timing: ResetTiming) -> Result<()> {
        match self.state() {
            State::Attached | State::Stopped => {}
            State::Gone => return Err(crate::Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        let (registers, stream) = timing.deadlines(edge)?;
        self.registers_at = self.registers_at.max(registers);
        self.stream_at = self.stream_at.max(stream);
        Ok(())
    }
    /// Earliest register access after reset. A scheduler may delay
    /// lending the adapter until this time.
    #[must_use]
    pub const fn registers_at(&self) -> Instant {
        self.registers_at
    }
    /// Earliest physical stream enable after reset.
    #[must_use]
    pub const fn stream_at(&self) -> Instant {
        self.stream_at
    }

    async fn settle<H: Sleep + ?Sized>(h: &H, at: Instant) {
        if at != Instant::ZERO {
            wait::delay(h, at.since(h.now())).await;
        }
    }

    /// Selected register layout.
    pub const fn chip(&self) -> Chip {
        self.chip
    }
    /// Verified identity after [Self::start].
    pub const fn detected(&self) -> Option<u32> {
        self.id
    }
    /// Last successfully installed mode.
    pub const fn mode(&self) -> Option<Mode> {
        self.mode
    }
    /// Last confirmed primary registers and requested gain. For shifted
    /// or staggered operation get the effective lines with [Self::applied].
    pub const fn controls(&self) -> Option<Controls> {
        match self.applied {
            Some(applied) => Some(applied.primary()),
            None => None,
        }
    }
    /// Last confirmed frame settings. Failed transfers may have partial
    /// hardware effects. Recover and reconfigure before reusing the device.
    pub const fn applied(&self) -> Option<Applied> {
        self.applied
    }
    /// Current owner stage.
    pub const fn state(&self) -> State {
        self.device.state()
    }
    /// Completed setup writes or control commands in the current operation.
    pub const fn progress(&self) -> Progress {
        self.device.progress()
    }
    /// Last confirmed streaming request ID.
    pub const fn last_frame(&self) -> Option<u64> {
        self.device.last_frame()
    }
    /// A group-hold release remains pending.
    pub const fn held(&self) -> bool {
        self.device.held()
    }
    fn clear(&mut self) {
        self.id = None;
        self.mode = None;
        self.applied = None;
        self.origin = None;
    }
    pub(super) fn idle(&self) -> Result<()> {
        if self.device.usable()? != State::Ready || self.id.is_none() {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    pub(super) async fn fetch<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: Register,
    ) -> Result<u32> {
        let target = self.device.cfg.target;
        if self.chip.address() == Width::U8 && reg.width == Width::U16 {
            // These paged sensors use two single-byte ID reads.
            let hi = self.device.sample(b, h, target, byte(reg.offset)).await?;
            let lo = self
                .device
                .sample(b, h, target, byte(reg.offset + 1))
                .await?;
            Ok(hi << 8 | lo)
        } else {
            self.device.sample(b, h, target, reg).await
        }
    }
    pub(super) async fn put<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        op: Write,
    ) -> Result<()> {
        self.device.put(b, h, self.device.cfg.target, op).await
    }
    async fn select<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if let Some(op) = self.chip.select() {
            self.put(b, h, op).await?;
        }
        Ok(())
    }
    /// Wait out any remaining [reset interval](Self::after_reset) and
    /// check chip identity. Handle pending control and stream releases
    /// before the identity transaction.
    pub async fn start<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u32> {
        if matches!(self.state(), State::Attached | State::Stopped) {
            Self::settle(h, self.registers_at).await;
        }
        if self.fast {
            self.stop(b, h).await?;
        }
        self.device.start(b, h).await?;
        self.clear();
        self.device.applying(h);
        let (reg, expected) = self.chip.identity();
        let result = async {
            // linux: s5kgnk_probe. Check the default bank before
            // permitting any writes, including the page selector.
            if self.chip != Chip::S5kgnk {
                self.select(b, h).await?;
            }
            let observed = self.fetch(b, h, reg).await?;
            if observed != expected {
                return Err(Fault::Identity { expected, observed }.into());
            }
            Ok(())
        }
        .await;
        self.device.finish(b, h, State::Ready, result).await?;
        self.id = Some(expected);
        Ok(expected)
    }
    fn validate(&self, setup: &Setup<'_, impl Into<Exposure> + Copy>) -> Result<Program> {
        self.idle()?;
        let cfg = &self.device.cfg;
        let plan = setup.controls.into().program(self.chip, setup.mode, None)?;
        cfg.requirements(plan.commands())?;
        if setup.verify && self.chip.geometry().is_none() {
            return Err(Unsupported::Control.into());
        }
        let selector = self.chip.select();
        let mut page = selector.map(|write| write.value);
        let (bank, gate) = self.chip.stream();
        let mut dol = None;
        for (i, &entry) in setup.table.iter().enumerate() {
            cfg.writable(entry)?;
            if (cfg.offset == Width::U8 && entry.reg.width != Width::U8)
                || entry.reg.offset > cfg.offset.mask() - (entry.reg.width as u32 - 1)
            {
                return Err(Invalid::Script(i).into());
            }
            if selector.is_some_and(|op| op.reg == entry.reg) {
                page = Some(entry.value);
                continue;
            }
            let bytes = entry.reg.width.pack(entry.value)?;
            for (j, &value) in bytes.bytes().iter().enumerate() {
                let addr = entry.reg.offset + j as u32;
                if selector.is_some_and(|op| {
                    addr >= op.reg.offset && addr < op.reg.offset + op.reg.width as u32
                }) {
                    return Err(Invalid::Script(i).into());
                }
                // Both IMX858 profiles share the same fast, hold and
                // exposure-bank registers. The V4L2 single-exposure
                // path never clears a shift or releases a group hold.
                let imx858 = matches!(self.chip, Chip::Imx858 | Chip::Imx858Linear);
                if self.chip == Chip::Imx858Linear
                    && (addr == 0x104 && value != 0 || addr == 0x3160 && value & 7 != 0)
                {
                    return Err(Invalid::Script(i).into());
                }
                if imx858 && addr == 0x3190 {
                    dol = Some(value & 1 != 0);
                }
                let gate_reg = gate.enable.reg;
                let stream = page == bank.map(|write| write.value)
                    && addr.wrapping_sub(gate_reg.offset) < gate_reg.width as u32;
                // A standby write to a word gate must cover both bytes.
                if stream && gate_reg.width == Width::U16 && entry.reg != gate_reg {
                    return Err(Invalid::Script(i).into());
                }
                let hold = page == selector.map(|write| write.value)
                    && self
                        .chip
                        .hold()
                        .is_some_and(|g| g.enable.reg.offset == addr);
                let fast = imx858 && matches!(addr, 0x3010 | 0x3056);
                if value != 0 && (stream || hold || fast) {
                    return Err(Invalid::Script(i).into());
                }
            }
        }
        if dol.is_some_and(|enabled| enabled != plan.applied().staggered()) {
            return Err(Invalid::Mode.into());
        }
        Ok(plan)
    }
    async fn geometry<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mode: Mode,
    ) -> Result<()> {
        let (selector, first) = self.chip.geometry().ok_or(Unsupported::Control)?;
        if let Some(op) = selector {
            self.put(b, h, op).await?;
        }
        let second = Register::new(first.offset + 2, Width::U16);
        let a = self.fetch(b, h, first).await? as u16;
        let z = self.fetch(b, h, second).await? as u16;
        self.select(b, h).await?;
        let (width, height) = if self.chip == Chip::Gc02m1b {
            (z, a)
        } else {
            (a, z)
        };
        if width != mode.width || height != mode.height {
            return Err(Fault::Geometry { width, height }.into());
        }
        Ok(())
    }
    fn standby(&self, delay: Duration) -> crate::Poll {
        let limit = self.timeouts.standby;
        crate::Poll {
            reg: byte(5),
            expected: 255,
            mask: 255,
            bound: hw::Bound::new(limit.limit.saturating_sub(delay), limit.poll),
        }
    }

    /// Preflight all direct writes, apply the supplied table and program
    /// the initial controls. Run only while stopped in [State::Ready].
    pub async fn configure<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        setup: Setup<'_, impl Into<Exposure> + Copy>,
    ) -> Result<()> {
        let plan = self.validate(&setup)?;
        self.mode = None;
        self.applied = None;
        self.origin = None;
        self.device.applying(h);
        let result = async {
            self.select(b, h).await?;
            // linux: IMX858 chk_s_off_sta, common_control and
            // check_stream_off. Probe alone cannot establish standby.
            if self.chip == Chip::Imx858 {
                self.device
                    .poll(b, h, self.device.cfg.target, self.standby(Duration::ZERO))
                    .await?;
            }
            for &entry in setup.table {
                self.put(b, h, entry).await?;
                self.device.progress.completed += 1;
            }
            if !setup.settle.is_zero() {
                wait::delay(h, setup.settle).await;
            }
            self.select(b, h).await?;
            if setup.verify {
                self.geometry(b, h, setup.mode).await?;
            }
            // A stopped device can be adopted with an empty table. Verify
            // the active register banks even in that case.
            if self.chip == Chip::Imx858 {
                self.check_register(
                    b,
                    h,
                    byte(0x3190).set(u32::from(plan.applied().staggered())),
                    1,
                )
                .await?;
            }
            self.origin = self.capture_origin(b, h).await?;
            self.device
                .run(b, h, plan.commands(), Buffers::empty())
                .await
        }
        .await;
        self.device.finish(b, h, State::Ready, result).await?;
        self.mode = Some(setup.mode);
        self.applied = Some(plan.applied());
        Ok(())
    }
    /// Enable transmission after configuration and the remaining part
    /// of any [reset interval](Self::after_reset).
    pub async fn stream_on<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.idle()?;
        self.mode.ok_or(Invalid::State)?;
        Self::settle(h, self.stream_at).await;
        let (select, mut gate) = self.chip.stream();
        // linux: s5kjn5_disable_streams waits before sampling.
        // IMX858 check_stream_off probes immediately.
        let standby = if self.chip.counter() {
            let limit = self.timeouts.standby;
            if matches!(self.chip, Chip::Isocell(_)) {
                gate.release.delay = limit.poll.min(limit.limit);
            }
            Some(self.standby(gate.release.delay))
        } else {
            None
        };
        self.device
            .stream_on_verified(b, h, select, gate, standby)
            .await
    }
    /// Queue-independent worker operation. IDs strictly increase while
    /// streaming. The worker must observe the device's blanking budget.
    pub async fn update<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: u64,
        settings: impl Into<Exposure>,
    ) -> Result<()> {
        let plan = self.update_plan(settings.into())?;
        self.device
            .apply_frame(b, h, plan.frame(id), Buffers::empty())
            .await?;
        self.applied = Some(plan.applied());
        Ok(())
    }
    fn update_plan(&self, settings: Exposure) -> Result<Program> {
        if self.device.usable()? != State::Streaming {
            return Err(Invalid::State.into());
        }
        let mode = self.mode.ok_or(Invalid::State)?;
        settings.program(self.chip, mode, self.applied)
    }

    /// Submit a write-only update, including group hold, in one hardware
    /// batch. Use `Some` to start on an adapter event or `None` for
    /// immediate execution. Call [`Self::update`] for profiles that need
    /// software read-modify-write, including IMX858. After interruption
    /// recover the adapter before [`Self::stop`]. Never replay the batch.
    pub async fn update_batch<B: i2c::batch::Sequencer + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: u64,
        settings: impl Into<Exposure>,
        trigger: Option<B::Trigger>,
    ) -> Result<()> {
        let plan = self.update_plan(settings.into())?;
        let mut storage = crate::frame::Storage::<{ super::plan::COMMANDS + 2 }>::new();
        self.device
            .apply_batch(b, h, plan.frame(id), trigger, &mut storage)
            .await?;
        self.applied = Some(plan.applied());
        Ok(())
    }

    /// Enter standby while retaining the selected mode.
    pub async fn stream_off<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.device.stream_off(b, h).await
    }
    /// Recover pending latch and stream releases before powering off.
    pub async fn stop<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.fast && self.device.state() != State::Gone {
            // linux: streaming_control clears FAST_MODETRANSIT_CTL after
            // stream-off and before any wait for the last frame to drain.
            self.device.applying(h);
            self.device.release_stream(b, h).await?;
            self.disable_fast(b, h)
                .await
                .map_err(|e| self.device.fail(h, e))?;
            self.device.confirm_standby(b, h).await?;
            hw::lifecycle::enter(h, &mut self.device.state, State::Stopped);
        } else {
            self.device.stop(b, h).await?;
        }
        self.clear();
        Ok(())
    }
}
