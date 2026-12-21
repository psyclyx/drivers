//! Reset, firmware lifecycle, PM and named DSP controls.
use crate::{
    Error, Fault, FirmwareInfo, Invalid, Limits, Part, Result, Revision, Unsupported, Wait,
    effects::{Calibration, Wave},
    error::image,
    power,
    regs::{
        DEVID, DSP_VIRTUAL1_MBOX_1, DSP1_CCM_CORE_CONTROL, IRQ1_MASK_1, PWRMGT_CTL, REFCLK_INPUT,
        REVID, TST_DAC_MSM_CONFIG,
    },
    wire::{
        self, Brownout, Gate, Pm, Rail, Trim, Watchdog,
        algorithm::{EVENT_HANDLER, MAILBOX, PM, VIBEGEN},
    },
};
use cirrus_dsp::{
    Algorithm, Coefficients, Directory, Firmware, Layout, Register, Space, Symbol, Transport,
    loader,
};
use core::time::Duration;
use gpio::{Gpio, Line};
use hw::{
    Bound, Diag, Instant, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::Paced,
};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No hardware access.
    Attached,
    /// Reset and post-release delay complete.
    Reset,
    /// Hardware transition in progress.
    Starting,
    /// ROM control port initialized.
    Rom,
    /// Firmware active and PM lock held.
    Ready,
    /// Command-port effect requested or active.
    Playing,
    /// Waiting for effect completion.
    Stopping,
    /// ASP data path enabled.
    Streaming,
    /// HALO calibration in progress.
    Calibrating,
    /// Firmware may hibernate.
    Sleeping,
    /// PM shutdown complete.
    Stopped,
    /// Reset and reinitialize before use.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Reset => Reset,
        Starting => Handoff,
        Rom => Handoff,
        Ready => Configured,
        Playing => Running,
        Stopping => Running,
        Streaming => Running,
        Calibrating => Running,
        Sleeping => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Fixed delays and bounded register waits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Minimum reset pulse.
    pub reset: Duration,
    /// Delay before accessing control port.
    pub release: Duration,
    /// Boost short test settling.
    pub boost: Duration,
    /// DSP command acknowledgement.
    pub mailbox: Bound,
    /// Transient NAK while waking.
    pub wake: Bound,
    /// PM prevention.
    pub lock: Bound,
    /// Wait before stopping the core.
    pub standby: Bound,
    /// HALO run indication.
    pub boot: Bound,
    /// Start I²S.
    pub asp: Bound,
    /// Optional minimum delay before sending STOP.
    pub stop_delay: Duration,
}

impl Timeouts {
    /// linux: cs40l26_probe, cs40l26_mailbox_write, cs40l26_pm_state_transition,
    /// cs40l26_dsp_pre_config, cs40l26_clk_en. Standby allows ten default
    /// active timeouts. HALO startup uses the control port readiness budget.
    pub const LINUX: Self = Self {
        reset: us(1500),
        release: ms(6),
        boost: ms(10),
        mailbox: Bound::new(ms(3), ms(1)),
        wake: Bound::new(ms(3), ms(1)),
        lock: Bound::new(ms(25), ms(5)),
        standby: Bound::new(ms(2500), ms(250)),
        boot: Bound::new(ms(6), ms(1)),
        asp: Bound::new(ms(50), ms(1)),
        stop_delay: Duration::ZERO,
    };
}
/// Load limits and optional controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Converter and load limits.
    pub limits: Limits,
    /// Host delays and waits.
    pub timeouts: Timeouts,
    /// PM standby timeout, 100 to 10,000 ms.
    pub standby_ms: u16,
    /// PM active timeout, 0 to 10,000 ms.
    pub active_ms: u16,
    /// VP brownout monitor.
    pub vp: Option<Brownout>,
    /// VBST brownout monitor.
    pub vbst: Option<Brownout>,
    /// DC watchdog.
    pub watchdog: Option<Watchdog>,
    /// Main gate.
    pub gate: Gate,
    /// Auxiliary gate.
    pub aux_gate: Gate,
    /// Calibration values.
    pub trim: Trim,
    /// Enable frequency compensation.
    pub compensate_f0: bool,
    /// Enable resistance compensation.
    pub compensate_redc: bool,
    /// Extend PWLE playback to a zero crossing.
    pub zero_cross: bool,
    /// Use GP1 for playback monitoring instead of event input.
    pub monitor_pin: bool,
    /// Enable dynamic boost control.
    pub dbc: bool,
    /// Initial gain percentage.
    pub gain: u8,
    /// Pre-B2 ASP gain scale in percent.
    pub asp_scale: u8,
}

impl Config {
    /// Construct with Linux timeouts, optional processing disabled and
    /// playback muted. Set gain before requesting output.
    pub const fn new(limits: Limits) -> Self {
        Self {
            limits,
            timeouts: Timeouts::LINUX,
            standby_ms: 100,
            active_ms: 250,
            vp: None,
            vbst: None,
            watchdog: None,
            gate: Gate::LINUX,
            aux_gate: Gate::LINUX,
            trim: Trim {
                f0: None,
                redc: None,
                q: None,
            },
            compensate_f0: false,
            compensate_redc: false,
            zero_cross: false,
            monitor_pin: false,
            dbc: false,
            gain: 0,
            asp_scale: 100,
        }
    }
    fn validate(self) -> Result<()> {
        if self.limits.codes().is_none() {
            return Err(Error::Invalid(Invalid::Limits));
        }
        if self.vp.is_some_and(|v| v.encode(Rail::Vp).is_none())
            || self.vbst.is_some_and(|v| v.encode(Rail::Vbst).is_none())
        {
            return Err(Error::Invalid(Invalid::Brownout));
        }
        if self.watchdog.is_some_and(|v| v.encode().is_none())
            || self.gate.encode(false).is_none()
            || self.aux_gate.encode(true).is_none()
            || !self.trim.valid()
            || wire::ticks(self.standby_ms, true).is_none()
            || wire::ticks(self.active_ms, false).is_none()
            || self.gain > 100
            || self.asp_scale > 100
        {
            return Err(Error::Invalid(Invalid::Options));
        }
        Ok(())
    }
}
/// Firmware deployment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Boot {
    /// Halt the core, download HALO RAM and restart.
    Patch,
    /// Interpret metadata for a matching resident ROM image.
    Rom,
}

/// Trusted firmware and tuning.
#[derive(Clone, Copy, Debug)]
pub struct Image<'a, 't> {
    /// Whether to download or bind resident firmware.
    pub boot: Boot,
    /// WMFW image and symbol metadata.
    pub firmware: Firmware<'a>,
    /// Ordered WMDR files.
    pub tuning: &'t [Coefficients<'t>],
}

/// Name of a HALO control in an algorithm.
#[derive(Clone, Copy, Debug)]
pub struct Control<'a> {
    /// Algorithm or firmware ID.
    pub algorithm: u32,
    /// HALO memory space.
    pub space: Space,
    /// Exact symbol name.
    pub name: &'a [u8],
}
#[derive(Clone, Copy)]
pub(crate) struct PmRegs {
    pub(crate) state: Register,
    pub(crate) lock: Register,
    pub(crate) timeouts: Register,
    pub(crate) halo: Register,
}
impl PmRegs {
    fn rom(part: Part) -> Self {
        let rom = part.rom();
        Self {
            state: rom.state,
            lock: rom.locks.at(2, 4),
            timeouts: rom.timeouts,
            halo: rom.halo,
        }
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Program<'a> {
    pub(crate) info: FirmwareInfo,
    pub(crate) dir: Directory<'a>,
    pub(crate) metadata: Firmware<'a>,
}
impl<'a> Program<'a> {
    pub(crate) fn symbol(self, algorithm: u32, name: &[u8]) -> Result<Symbol<'a>> {
        self.dir
            .symbol(self.metadata, algorithm, Space::X, name)
            .map_err(image)
    }
    pub(crate) fn reg(self, algorithm: u32, name: &[u8]) -> Result<Register> {
        Ok(self.symbol(algorithm, name)?.register)
    }
    pub(crate) fn word(self, algorithm: u32, name: &[u8], write: bool) -> Result<Register> {
        self.array(algorithm, name, 1, write)
    }
    /// Check permissions and span for a typed control. Array symbols
    /// may declare the initial word alone or the complete extent.
    pub(crate) fn array(
        self,
        algorithm: u32,
        name: &[u8],
        words: u32,
        write: bool,
    ) -> Result<Register> {
        let symbol = self.symbol(algorithm, name)?;
        let c = symbol.control;
        let bytes = c.len as usize;
        if words == 0
            || (c.len != 4 && c.len != words.checked_mul(4).ok_or(BAD_CONTROL)?)
            || !c.readable(bytes)
            || write && (!c.writable(bytes) || c.flags & 4 != 0)
        {
            return Err(BAD_CONTROL);
        }
        if c.len == 4 && words > 1 {
            return self.span(algorithm, name, 0, words);
        }
        Ok(symbol.register)
    }
    /// Some controls name the first word of an array. Bound any subsequent
    /// index against both the algorithm and the X RAM window.
    pub(crate) fn span(
        self,
        algorithm: u32,
        name: &[u8],
        offset: u32,
        words: u32,
    ) -> Result<Register> {
        let first = self.symbol(algorithm, name)?;
        let a = self.dir.algorithm(algorithm).map_err(image)?;
        let i = u32::from(first.control.offset)
            .checked_add(offset)
            .ok_or(BAD_CONTROL)?;
        if i >= a.x_words || words == 0 || words > a.x_words - i || words > 8192 {
            return Err(BAD_CONTROL);
        }
        let word = a.x.checked_add(i).ok_or(BAD_CONTROL)?;
        Layout::Cs40l26
            .register(Space::X, word, 0, words as usize * 4)
            .map_err(image)
    }
}
/// Cache addresses used in every playback or event.
#[derive(Clone, Copy)]
pub(crate) struct Runtime<'a> {
    pub(crate) program: Program<'a>,
    pub(crate) pm: PmRegs,
    pub(crate) queue: Register,
    pub(crate) status: Register,
    pub(crate) read: Register,
    pub(crate) events: Register,
    pub(crate) timeout: Register,
    pub(crate) invert: Register,
    pub(crate) gain: Register,
}
impl<'a> Runtime<'a> {
    fn bind(p: Program<'a>) -> Result<Self> {
        let info = p.info;
        Ok(Self {
            program: p,
            pm: PmRegs {
                state: p.reg(PM, b"PM_CUR_STATE")?,
                lock: p.span(PM, b"PM_STATE_LOCKS", 2, 1)?,
                timeouts: p.span(PM, b"PM_TIMER_TIMEOUT_TICKS", 0, 7)?,
                halo: p.reg(info.id, b"HALO_STATE")?,
            },
            queue: p.span(MAILBOX, b"QUEUE_BASE", 0, 4)?,
            status: p.reg(MAILBOX, b"STATUS")?,
            read: p.reg(MAILBOX, b"QUEUE_RD")?,
            events: p.span(EVENT_HANDLER, b"ENT_MAP_TABLE_EVENT_DATA_PACKED", 0, 2)?,
            timeout: p.reg(VIBEGEN, b"TIMEOUT_MS")?,
            invert: p.reg(info.extension(), b"SOURCE_INVERT")?,
            gain: p.reg(info.extension(), b"SOURCE_ATTENUATION")?,
        })
    }
}
/// One haptic device, borrowing the loaded firmware and directory.
pub struct Controller<'a> {
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) part: Option<Part>,
    pub(crate) runtime: Option<Runtime<'a>>,
    pub(crate) gain: u8,
    pub(crate) gain_pending: bool,
    pub(crate) playing: Option<Wave>,
    pub(crate) gpio_playing: bool,
    pub(crate) gpio: [Option<Wave>; 2],
    pub(crate) buzz: u8,
    pub(crate) calibration: Option<Calibration>,
    pub(crate) forced_svc: u32,
    pub(crate) a2h: bool,
    pub(crate) pending: bool,
    asleep: Instant,
}
pub(crate) const BAD_STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BAD_CONTROL: Error = Error::Invalid(Invalid::Control);
pub(crate) fn live(v: u32) -> Result<u32> {
    if v == u32::MAX {
        Err(Error::Gone)
    } else {
        Ok(v)
    }
}
/// Write a stable register and verify the result before proceeding.
pub(crate) async fn set<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    reg: Register,
    value: u32,
) -> Result<()> {
    io.write(h, reg, value).await?;
    let sample = io.read(h, reg).await?;
    if sample != value {
        live(sample)?;
        return Err(Error::Device(Fault::Readback(reg.offset)));
    }
    Ok(())
}
const PREVENT: u32 = 0x0200_0003;
const ALLOW: u32 = 0x0200_0004;
const SHUTDOWN: u32 = 0x0200_0005;

/// Wait until HALO consumes a mailbox command. Writes are not repeated
/// after an ambiguous I/O failure.
pub(crate) async fn mailbox<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    cmd: u32,
    bound: Bound,
) -> Result<()> {
    io.write(h, DSP_VIRTUAL1_MBOX_1, cmd).await?;
    let mut p = Paced::start(h, Wait::Mailbox, bound);
    loop {
        let value = live(io.read(h, DSP_VIRTUAL1_MBOX_1).await?)?;
        if value == 0 {
            return p.ready(Ok(()));
        }
        p.not_yet(value).await?;
    }
}
async fn pm<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    regs: PmRegs,
) -> Result<Pm> {
    let raw = live(io.read(h, regs.state).await?)?;
    Pm::decode(raw).ok_or(Error::Device(Fault::State(raw)))
}
async fn prevent<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    regs: PmRegs,
    t: Timeouts,
) -> Result<()> {
    let mut pace = Paced::start(h, Wait::Lock, t.lock);
    loop {
        mailbox(io, h, PREVENT, t.mailbox).await?;
        let current = pm(io, h, regs).await?;
        if current == Pm::Active
            || (current == Pm::Standby && live(io.read(h, regs.lock).await?)? & 2 != 0)
        {
            return pace.ready(Ok(()));
        }
        pace.not_yet(u32::from(current as u8)).await?;
    }
}
async fn wait_run<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    regs: PmRegs,
    t: Timeouts,
) -> Result<()> {
    let mut pace = Paced::start(h, Wait::Boot, t.boot);
    loop {
        let halo = live(io.read(h, regs.halo).await?)?;
        if halo == 2 {
            return pace.ready(Ok(()));
        }
        pace.not_yet(halo).await?;
    }
}
async fn pause<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    regs: PmRegs,
    t: Timeouts,
) -> Result<()> {
    prevent(io, h, regs, t).await?;
    wait_run(io, h, regs, t).await?;
    let ticks = live(io.read(h, regs.timeouts.at(6, 4)).await?)?;
    let interval = ms((u64::from(ticks) * 1000).div_ceil(32_768).clamp(1, 10_000));
    let mut pace = Paced::start(h, Wait::Standby, t.standby);
    loop {
        let state = pm(io, h, regs).await?;
        if matches!(state, Pm::Standby | Pm::Shutdown) {
            pace.ready(());
            break;
        }
        pace.not_yet_in(interval, u32::from(state as u8)).await?;
    }
    io.write(h, DSP1_CCM_CORE_CONTROL, 0x80).await
}

impl<'a> Controller<'a> {
    /// Validate settings without accessing hardware.
    pub fn new(cfg: Config) -> Result<Self> {
        cfg.validate()?;
        Ok(Self::fresh(&cfg, State::Attached))
    }
    fn fresh(cfg: &Config, state: State) -> Self {
        Self {
            cfg: *cfg,
            state,
            part: None,
            runtime: None,
            gain: cfg.gain,
            gain_pending: false,
            playing: None,
            gpio_playing: false,
            gpio: [None; 2],
            buzz: 0,
            calibration: None,
            forced_svc: 0,
            a2h: false,
            pending: false,
            asleep: Instant::ZERO,
        }
    }
    fn begin<H: Diag + ?Sized>(&mut self, h: &H) {
        *self = Self::fresh(&self.cfg, self.state);
        enter(h, &mut self.state, State::Starting);
    }
    /// Last lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Silicon resolved by `start`.
    pub const fn part(&self) -> Option<Part> {
        self.part
    }
    /// Resident image identity after successful boot.
    pub fn firmware(&self) -> Option<FirmwareInfo> {
        self.runtime.map(|r| r.program.info)
    }
    pub(crate) fn ready(&self) -> Result<Runtime<'a>> {
        if self.gain_pending {
            return Err(BAD_STATE);
        }
        self.idle()
    }
    fn idle(&self) -> Result<Runtime<'a>> {
        if self.state != State::Ready || self.gpio_playing {
            return Err(BAD_STATE);
        }
        self.runtime.ok_or(BAD_STATE)
    }
    pub(crate) fn active(&self) -> Result<Runtime<'a>> {
        if !matches!(
            self.state,
            State::Ready | State::Playing | State::Stopping | State::Streaming | State::Calibrating
        ) {
            return Err(BAD_STATE);
        }
        self.runtime.ok_or(BAD_STATE)
    }
    pub(crate) fn finish<H: Diag + ?Sized, V>(
        &mut self,
        h: &H,
        next: State,
        r: Result<V>,
    ) -> Result<V> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() { next } else { State::Failed },
        );
        r
    }
    /// Invalidate all cached state after an externally driven reset. For
    /// a shared line, quiesce all users, pulse the line once, then call
    /// this on each affected controller after both delays have elapsed.
    pub fn after_reset<H: Diag + ?Sized>(&mut self, h: &H) {
        *self = Self::fresh(&self.cfg, self.state);
        enter(h, &mut self.state, State::Reset);
    }
    /// Pulse a logical reset line without reading it back. Keep supplies
    /// stable. Complete a fresh reset after failure or cancellation.
    pub async fn reset<G: Gpio + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        pin: Line<G::Pin>,
    ) -> Result<()> {
        self.begin(h);
        let t = self.cfg.timeouts;
        let r = pin
            .pulse(g, h, t.reset, t.release)
            .await
            .map_err(|_| Error::Device(Fault::Gpio));
        self.finish(h, State::Reset, r)
    }
    /// Like [`Self::reset`] for push-pull outputs with reliable immediate
    /// readback. Confirm both edges before starting the respective delay.
    pub async fn reset_checked<G: Gpio + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        pin: Line<G::Pin>,
    ) -> Result<()>
    where
        G::Error: hw::error::BusError,
    {
        self.begin(h);
        let t = self.cfg.timeouts;
        let r = pin
            .pulse_checked(g, h, t.reset, t.release)
            .await
            .map_err(|e| match e {
                hw::Kind::Gone => Error::Gone,
                _ => Error::Device(Fault::Gpio),
            });
        self.finish(h, State::Reset, r)
    }
    /// Cold probe after platform or driver reset. Clear both edge
    /// mappings in ROM and place the output in high impedance.
    pub async fn start<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<Part> {
        if !matches!(self.state, State::Attached | State::Reset | State::Stopped) {
            return Err(BAD_STATE);
        }
        self.begin(h);
        let r = async {
            let id = live(io.read(h, DEVID).await?)?;
            let rev = live(io.read(h, REVID).await?)?;
            let part = Part::decode(id, rev)?;
            if self.cfg.trim.q.is_some() && part.revision == Revision::B2 {
                return Err(Error::Unsupported(Unsupported::Feature));
            }
            io.update(h, REFCLK_INPUT, 1 << 11, 1 << 11).await?;
            for i in 0..2 {
                set(io, h, part.rom().events.at(i, 4), 0x1ff).await?;
            }
            io.update(h, TST_DAC_MSM_CONFIG, 1 << 28, 1 << 28).await?;
            wait_run(io, h, PmRegs::rom(part), self.cfg.timeouts).await?;
            Ok(part)
        }
        .await;
        self.part = r.as_ref().ok().copied();
        self.finish(h, State::Rom, r)
    }
    /// Bind firmware, apply tuning and program the active and power-on
    /// write sequences. `storage` must hold the root and all algorithms.
    /// `workspace` must fit the larger of the two sequence controls.
    pub async fn boot<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        image_data: Image<'a, '_>,
        storage: &'a mut [Algorithm],
        workspace: &mut [u8],
    ) -> Result<FirmwareInfo> {
        if self.state != State::Rom {
            return Err(BAD_STATE);
        }
        let part = self.part.ok_or(BAD_STATE)?;
        loader::validate(Layout::Cs40l26, image_data.firmware).map_err(image)?;
        if storage.is_empty() || workspace.len() < 4 {
            return Err(Error::Invalid(Invalid::Space));
        }
        enter(h, &mut self.state, State::Starting);
        let r = self.load(io, h, part, image_data, storage, workspace).await;
        if let Ok(runtime) = r {
            self.runtime = Some(runtime);
        }
        self.finish(h, State::Ready, r.map(|rt| rt.program.info))
    }
    async fn load<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
        part: Part,
        input: Image<'a, '_>,
        storage: &'a mut [Algorithm],
        workspace: &mut [u8],
    ) -> Result<Runtime<'a>> {
        let patch = input.boot == Boot::Patch;
        let t = self.cfg.timeouts;
        if patch {
            pause(io, h, PmRegs::rom(part), t).await?;
            loader::download(io, h, Layout::Cs40l26, input.firmware).await?;
        }
        let dir = loader::discover(io, h, Layout::Cs40l26, storage).await?;
        let root = dir.firmware();
        let info = FirmwareInfo::decode(root.id, root.version)?;
        let p = Program {
            info,
            dir,
            metadata: input.firmware,
        };
        let rt = Runtime::bind(p)?;
        for file in input.tuning {
            dir.validate(*file).map_err(image)?;
        }
        for file in input.tuning {
            dir.apply(io, h, *file).await?;
        }
        if patch {
            io.update(h, PWRMGT_CTL, 2, 2).await?;
            io.write(h, p.reg(info.id, b"CALL_RAM_INIT")?, 1).await?;
        }
        power::prepare(io, h, &self.cfg, part, p, workspace).await?;
        if patch {
            io.write(h, DSP1_CCM_CORE_CONTROL, 0x281).await?;
        }
        prevent(io, h, rt.pm, t).await?;
        wait_run(io, h, rt.pm, t).await?;
        self.pm_timers(io, h, rt.pm).await?;
        power::configure(io, h, &self.cfg, part, rt, workspace).await?;
        if part.revision == Revision::B2 {
            mailbox(io, h, 0x0300_0009, t.mailbox).await?;
        }
        Ok(rt)
    }
    async fn pm_timers<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
        regs: PmRegs,
    ) -> Result<()> {
        for (i, ms) in [(4, self.cfg.standby_ms), (6, self.cfg.active_ms)] {
            let ticks = wire::ticks(ms, i == 4).ok_or(Error::Invalid(Invalid::Options))?;
            io.write(h, regs.timeouts.at(i, 4), ticks).await?;
        }
        Ok(())
    }
    /// Read a named firmware control in register byte order.
    pub async fn read_control<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
        c: Control<'_>,
        bytes: &mut [u8],
    ) -> Result<()> {
        let p = self.active()?.program;
        let s = p
            .dir
            .symbol(p.metadata, c.algorithm, c.space, c.name)
            .map_err(image)?;
        if !s.control.readable(bytes.len()) {
            return Err(BAD_CONTROL);
        }
        io.read_block(h, s.register, bytes).await
    }
    /// Write an ordinary writable control with the chip idle. The caller
    /// supplies trusted calibration or tuning in register byte order.
    /// Managed controls require the corresponding typed API. Reset after
    /// failure or cancellation during a write.
    pub async fn write_control<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        c: Control<'_>,
        bytes: &[u8],
    ) -> Result<()> {
        let p = self.ready()?.program;
        let s = p
            .dir
            .symbol(p.metadata, c.algorithm, c.space, c.name)
            .map_err(image)?;
        // linux: cs40l26-sysfs.c rejects ordinary writes to volatile
        // controls, including measurements and firmware-owned state.
        let field = s.control;
        let id = field.id & Layout::Cs40l26.id_mask();
        let managed = |owner| id == owner & Layout::Cs40l26.id_mask();
        if !field.writable(bytes.len())
            || field.flags & 4 != 0
            || bytes.is_empty()
            || bytes.len() & 3 != 0
            || [PM, MAILBOX, EVENT_HANDLER, wire::algorithm::BUZZGEN]
                .into_iter()
                .any(managed)
            || managed(VIBEGEN)
                && (field.name.starts_with(b"OWT_") || field.name == b"WAVE_XM_TABLE")
            || managed(p.info.extension()) && field.name == b"SOURCE_ATTENUATION"
        {
            return Err(BAD_CONTROL);
        }
        enter(h, &mut self.state, State::Starting);
        let result = async {
            io.write_block(h, s.register, bytes).await?;
            if field.stable()
                && let Some(reg) = io.mismatch(h, s.register, field.space, bytes).await?
            {
                return Err(Error::Device(Fault::Readback(reg.offset)));
            }
            Ok(())
        }
        .await;
        self.finish(h, State::Ready, result)
    }
    /// Replace an idle wavetable. Clear GP1 mappings and release
    /// open-table entries before calling. On failure, cold reset to
    /// discard any partially updated RAM. linux: cs40l26_wt_swap.
    pub async fn replace_table<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        file: Coefficients<'_>,
    ) -> Result<()> {
        let rt = self.ready()?;
        if self.gpio != [None; 2] || self.counts(io, h).await?.1 != 0 {
            return Err(BAD_STATE);
        }
        let p = rt.program;
        p.dir.validate(file).map_err(image)?;
        let t = self.cfg.timeouts;
        enter(h, &mut self.state, State::Starting);
        let r = async {
            io.write(h, rt.pm.timeouts.at(6, 4), 0).await?;
            io.write(
                h,
                rt.pm.timeouts.at(4, 4),
                wire::ticks(100, true).ok_or(BAD_CONTROL)?,
            )
            .await?;
            for cmd in [crate::effects::STOP, 0x0300_0003, SHUTDOWN] {
                mailbox(io, h, cmd, t.mailbox).await?;
            }
            let mut pace = Paced::start(h, Wait::Standby, t.standby);
            loop {
                let value = pm(io, h, rt.pm).await?;
                if value == Pm::Shutdown {
                    pace.ready(());
                    break;
                }
                pace.not_yet_in(ms(100), u32::from(value as u8)).await?;
            }
            p.dir.apply(io, h, file).await?;
            mailbox(io, h, 0x0200_0002, t.mailbox).await?;
            prevent(io, h, rt.pm, t).await?;
            self.pm_timers(io, h, rt.pm).await?;
            self.buzz = 0;
            Ok(())
        }
        .await;
        self.finish(h, State::Ready, r)
    }
    /// Query HALO power state while the control port is awake.
    pub async fn power_state<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<Pm> {
        let regs = if self.state == State::Rom {
            PmRegs::rom(self.part.ok_or(BAD_STATE)?)
        } else {
            self.active()?.pm
        };
        pm(io, h, regs).await
    }
    // Acknowledging a queue IRQ may leave more messages without a level
    // to wake us. Resolve those before surrendering the PM lock.
    fn drained(&self) -> Result<()> {
        if self.pending {
            return Err(Error::Invalid(Invalid::Pending));
        }
        Ok(())
    }
    /// Allow hibernate. Drain [Self::pending_events] before suspend.
    /// Firmware can switch power states immediately
    /// after the write, so there is no mailbox readback.
    pub async fn suspend<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        self.ready()?;
        self.drained()?;
        enter(h, &mut self.state, State::Starting);
        let r = io.write(h, DSP_VIRTUAL1_MBOX_1, ALLOW).await;
        self.asleep = h.now();
        self.finish(h, State::Sleeping, r)
    }
    /// Reacquire the PM lock and report elapsed time. An I²C address
    /// NAK while waking is transient. Never replay a partial transfer.
    pub async fn resume<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Sleeping {
            return Err(BAD_STATE);
        }
        let rt = self.runtime.ok_or(BAD_STATE)?;
        let t = self.cfg.timeouts;
        enter(h, &mut self.state, State::Starting);
        let r = async {
            let mut pace = Paced::start(h, Wait::Wake, t.wake);
            loop {
                match io.read(h, DEVID).await {
                    Ok(v) => {
                        if live(v)? & 0x00ff_ffff != self.part.ok_or(BAD_STATE)?.device {
                            return Err(Error::Gone);
                        }
                        pace.ready(());
                        break;
                    }
                    Err(Error::Device(Fault::Bus(i2c::ErrorKind::NoAck))) => {
                        pace.not_yet_unread().await?;
                    }
                    Err(e) => return Err(e),
                }
            }
            prevent(io, h, rt.pm, t).await?;
            let delta = h.now().since(self.asleep).as_millis();
            mailbox(io, h, wire::elapsed(delta), t.mailbox).await
        }
        .await;
        self.finish(h, State::Ready, r)
    }
    /// Shut down an idle chip before the host gates power. Resolve any
    /// [Self::pending_events], playback or calibration with the event
    /// worker first.
    pub async fn shutdown<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        if self.state == State::Sleeping {
            self.resume(io, h).await?;
        }
        let rt = self.idle()?;
        self.drained()?;
        enter(h, &mut self.state, State::Starting);
        let r = async {
            for i in 0..2 {
                set(io, h, rt.events.at(i, 4), 0x1ff).await?;
                set(io, h, IRQ1_MASK_1.at(i, 4), u32::MAX).await?;
            }
            io.update(h, TST_DAC_MSM_CONFIG, 1 << 28, 1 << 28).await?;
            mailbox(io, h, SHUTDOWN, self.cfg.timeouts.mailbox).await
        }
        .await;
        self.runtime = None;
        self.finish(h, State::Stopped, r)
    }
}
