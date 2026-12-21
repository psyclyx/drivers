//! Pablo command ownership and common register programming.
use crate::{
    Error, Fault, Invalid, Program, Result, Unsupported, Wait,
    program::{self, Loader},
    regs as r,
    wire::{self, Addressing, Command, Layout},
};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Field, Hal, Mmio, Reg, Sleep,
    dma::HostDma,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// Common IP interrupt masks in register order.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Masks {
    /// Pipeline boundaries and faults, INT0.
    pub pipeline: u32,
    /// IP-specific INT1 causes.
    pub auxiliary: u32,
    /// Queue status and overflows, CMDQ_INT.
    pub command: u8,
}
impl Masks {
    /// All banks empty.
    #[inline]
    #[must_use]
    pub const fn empty(self) -> bool {
        self.pipeline == 0 && self.auxiliary == 0 && self.command == 0
    }
    /// Causes present in both snapshots.
    #[inline]
    #[must_use]
    pub const fn intersection(self, m: Self) -> Self {
        Self {
            pipeline: self.pipeline & m.pipeline,
            auxiliary: self.auxiliary & m.auxiliary,
            command: self.command & m.command,
        }
    }
    #[inline]
    pub(crate) fn insert(&mut self, m: Self) {
        self.pipeline |= m.pipeline;
        self.auxiliary |= m.auxiliary;
        self.command |= m.command;
    }
    pub(crate) const fn banks(self) -> [u32; 3] {
        [self.pipeline, self.auxiliary, self.command as u32]
    }
}

/// Poll budgets and cadences.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Queue lock and reset budget per transition.
    pub reset: Bound,
    /// Caller-adjustable polling watchdog for delivery.
    pub frame: Bound,
}
impl Timeouts {
    /// Linux `PCC_TRY_COUNT` at one microsecond per poll and a
    /// one-second default frame watchdog.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(20), us(1)),
        frame: Bound::new(ms(1000), us(100)),
    };
}

/// Capabilities selected by the IP client. The queue only operates
/// on an exact identity match.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Expected `IP_VERSION`.
    pub version: u32,
    /// Source enables for the selected revision.
    pub enabled: Masks,
    /// Enabled causes requiring a reset before image reuse.
    pub fatal: Masks,
    /// Command interrupt group mask for a single frame.
    pub groups: u8,
    /// Maximum fast readout count supported by the data channels.
    pub max_frames: u8,
    /// Loader address encoding, if the revision supports image DMA.
    pub addressing: Option<Addressing>,
    /// Additional RDMA enable register for the loader where present.
    pub loader_gate: Option<Reg<u32>>,
    /// Stall on queue stop and run through vertical blanking.
    pub vertical_blank: bool,
    /// Hand the processing clock back after each submission.
    pub auto_clock: bool,
    /// Control and polling bounds.
    pub timeouts: Timeouts,
}
impl Config {
    fn validate(self) -> Result<Self> {
        let masks = self.enabled;
        if self.version == 0
            || self.version == u32::MAX
            || masks.pipeline & r::FRAME_END == 0
            || self.fatal.intersection(masks) != self.fatal
            || self.fatal.pipeline & r::FRAME_END != 0
            || self.groups & 2 == 0
            || self.max_frames == 0
            || self.max_frames > wire::MAX_FRAMES
            || self.timeouts.frame.poll.is_zero()
            || self.timeouts.reset.poll.is_zero()
        {
            return Err(Invalid::Config.into());
        }
        if let Some(reg) = self.loader_gate {
            wire::region(reg.offset, 1)?;
        }
        Ok(self)
    }
}

/// On-the-fly input, output and trigger selection.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Paths {
    /// Two input path enables.
    pub input: [bool; 2],
    /// Two output path enables.
    pub output: [bool; 2],
    /// Use the input FIFO frame indication instead of immediate start.
    pub synchronize: bool,
}
impl Paths {
    /// `IP_USE_OTF_PATH`, one enable per byte.
    #[inline]
    #[must_use]
    pub const fn encode(self) -> u32 {
        (self.input[0] as u32)
            | ((self.input[1] as u32) << 8)
            | ((self.output[0] as u32) << 16)
            | ((self.output[1] as u32) << 24)
    }
}

/// One image or fast readout burst sharing a single register image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    /// Frame sequence written to each queue entry and DMA header.
    pub id: u16,
    /// Number of queue entries with distinct FRO indices.
    pub count: u8,
    /// On-the-fly handshakes.
    pub paths: Paths,
}
impl Frame {
    /// A single memory-to-memory frame.
    #[must_use]
    pub const fn single(id: u16) -> Self {
        Self {
            id,
            count: 1,
            paths: Paths {
                input: [false; 2],
                output: [false; 2],
                synchronize: false,
            },
        }
    }
}

/// Phase shared by programmed I/O and C-loader mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No register accesses.
    Attached,
    /// Queue lock or software reset in progress.
    Resetting,
    /// Ready or executing one image.
    Running,
    /// Reset complete with no active DMA.
    Stopped,
    /// A confirmed reset is required.
    Failed,
    /// MMIO inaccessible.
    Gone,
}
hw::staged! {State{Attached=>Attached,Resetting=>Reset,Running=>Running,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,}}

/// Common control settings reapplied after each successful reset.
///
/// linux: `rgbp_hw_s_common`, `yuvp_hw_s_init`, `_yuvp_hw_s_common`
/// and `mcfp_hw_s_init` from Samsung's 1.1 and 10.1 camera APIs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Startup {
    /// Preserve the hardware defaults. Suitable for GDC and MCSC.
    #[default]
    Reset,
    /// RGBP 1.1 interrupt policy.
    IgnoreInterrupt,
    /// YUVP 1.1 interrupt and PREADY policy with debug clocks.
    IgnorePready,
    /// MCFP 10.1 hardware completion with automatic ignore disabled.
    HardwareFinish,
}

/// Command and image owner. In direct mode the default zero-length
/// storage type is never instantiated.
pub struct Controller<M, D = HostDma<[u8; 0]>> {
    pub(crate) regs: M,
    loader: Option<Loader<D>>,
    pub(crate) cfg: Config,
    startup: Startup,
    state: State,
    pub(crate) pending: Option<Frame>,
    pub(crate) events: Masks,
}

#[inline]
pub(crate) fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

impl<M: Mmio> Controller<M> {
    /// Direct APB mode, without hardware access.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        Self::attach(regs, None, cfg)
    }
}
impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach a controller with either direct register writes or a
    /// C-loader buffer and the IP register address seen by its DMA.
    /// This keeps the enclosing processor's type independent of transport.
    pub fn mapped(regs: M, loader: Option<(D, u32)>, cfg: Config) -> Result<Self> {
        match loader {
            Some((buf, base)) => Self::with_loader(regs, buf, base, cfg),
            None => Self::attach(regs, None, cfg),
        }
    }
    /// Choose the common startup behavior at attachment. The selected
    /// IP must implement these control fields. All register windows and
    /// operations have the same ownership as [Self::mapped].
    pub fn with_startup(
        regs: M,
        loader: Option<(D, u32)>,
        cfg: Config,
        startup: Startup,
    ) -> Result<Self> {
        let mut control = Self::mapped(regs, loader, cfg)?;
        control.startup = startup;
        Ok(control)
    }

    /// Selected common control policy.
    pub const fn startup(&self) -> Startup {
        self.startup
    }

    /// Direct DMA image loading. `register_base` is the physical
    /// register address seen by the C-loader. No hardware access.
    pub fn with_loader(regs: M, buf: D, register_base: u32, cfg: Config) -> Result<Self> {
        let addressing = cfg.addressing.ok_or(Invalid::Config)?;
        Self::attach(
            regs,
            Some(Loader::new(buf, addressing, register_base)?),
            cfg,
        )
    }
    fn attach(regs: M, loader: Option<Loader<D>>, cfg: Config) -> Result<Self> {
        Ok(Self {
            regs,
            cfg: cfg.validate()?,
            startup: Startup::Reset,
            loader,
            state: State::Attached,
            pending: None,
            events: Masks::default(),
        })
    }
    /// Recover the loader buffer after stop or a confirmed external reset.
    pub fn into_buffer(self) -> Option<D> {
        self.loader.map(|x| x.buf)
    }
    /// Active register transport layout. Direct mode has no DMA storage.
    pub fn layout(&self) -> Option<Layout> {
        self.loader.as_ref().map(|x| x.layout)
    }
    /// Current phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Immutable IP profile.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Frame whose data and command mappings are still leased.
    pub const fn pending(&self) -> Option<Frame> {
        self.pending
    }
    /// All observed event bits for the last submission.
    pub const fn events(&self) -> Masks {
        self.events
    }
    #[inline]
    pub(crate) fn running(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        enter(
            h,
            &mut self.state,
            if e == Error::Gone {
                State::Gone
            } else {
                State::Failed
            },
        );
        e
    }
    fn version(&self) -> Result<()> {
        let v = read(&self.regs, r::IP_VERSION)?;
        if v != self.cfg.version {
            return Err(Unsupported::Version(v).into());
        }
        Ok(())
    }
    fn write_checked(&self, reg: Reg<u32>, value: u32) -> Result<()> {
        self.regs.write(reg, value);
        if self.regs.read(reg) != value {
            self.version()?;
            return Err(Fault::Readback(reg.offset).into());
        }
        Ok(())
    }
    /// Linux `_cmdq_lock`, `_sw_reset`. Lock pop and reload first to
    /// avoid resetting between a pop and the corresponding register load.
    async fn reset<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.version()?;
        enter(h, &mut self.state, State::Resetting);
        self.write_checked(r::CMDQ_LOCK, r::LOCK)?;
        wait::field(
            h,
            Wait::Locked,
            &self.regs,
            r::CMDQ_DEBUG_STATUS,
            Field::new(0, 2),
            0,
            self.cfg.timeouts.reset,
        )
        .await?;
        self.regs.write(r::SW_RESET, 1);
        wait::bit(
            h,
            Wait::Reset,
            &self.regs,
            r::SW_RESET,
            Field::bit(0),
            false,
            self.cfg.timeouts.reset,
        )
        .await?;
        self.write_checked(r::CMDQ_LOCK, 0)?;
        self.write_checked(r::CMDQ_ENABLE, 0)?;
        self.idle()?;
        Ok(())
    }
    fn idle(&self) -> Result<()> {
        let n = (read(&self.regs, r::CMDQ_QUEUE_0_INFO)? & 31) as u8;
        if n != 0 {
            return Err(Fault::Occupancy(n).into());
        }
        Ok(())
    }
    /// Install masks while the dispatch gate is closed.
    fn apply_startup(&self) -> Result<()> {
        match self.startup {
            Startup::Reset => Ok(()),
            Startup::IgnoreInterrupt => self.write_checked(r::AUTO_IGNORE_INTERRUPT_ENABLE, 1),
            Startup::IgnorePready => {
                self.write_checked(r::AUTO_IGNORE_INTERRUPT_ENABLE, 1)?;
                self.write_checked(r::AUTO_IGNORE_PREADY_ENABLE, 1)?;
                self.write_checked(r::DEBUG_CLOCK_ENABLE, 1)
            }
            Startup::HardwareFinish => {
                for reg in [
                    r::AUTO_IGNORE_INTERRUPT_ENABLE,
                    r::AUTO_IGNORE_PREADY_ENABLE,
                    r::IP_USE_SW_FINISH_COND,
                    r::SW_FINISH_COND_ENABLE,
                    r::IP_CORRUPTED_COND_ENABLE,
                ] {
                    self.write_checked(reg, 0)?;
                }
                Ok(())
            }
        }
    }
    fn configure(&self, run: bool) -> Result<()> {
        let banks = self.cfg.enabled.banks();
        for (i, bank) in crate::irq::BANKS.iter().enumerate() {
            self.regs.write(bank.clear, banks[i]);
            self.write_checked(bank.enable, if run { banks[i] } else { 0 })?;
        }
        self.write_checked(r::IP_PROCESSING, u32::from(run))?;
        if run {
            self.apply_startup()?;
            let load = u32::from(self.loader.is_some());
            self.write_checked(r::C_LOADER_ENABLE, load)?;
            if let Some(reg) = self.cfg.loader_gate {
                self.write_checked(reg, load)?;
            }
            if self.cfg.vertical_blank {
                self.write_checked(r::CMDQ_VHD_CONTROL, (1 << 24) | 1)?;
            }
        }
        self.version()
    }
    async fn restart<H: Sleep + Diag + ?Sized>(&mut self, h: &H, run: bool) -> Result<()> {
        if let Err(e) = self.reset(h).await {
            if matches!(e, Error::Unsupported(_))
                && matches!(self.state, State::Attached | State::Stopped)
            {
                return Err(e);
            }
            return Err(self.fail(h, e));
        }
        if let Err(e) = self.configure(run) {
            return Err(self.fail(h, e));
        }
        self.pending = None;
        self.events = Masks::default();
        enter(
            h,
            &mut self.state,
            if run { State::Running } else { State::Stopped },
        );
        Ok(())
    }
    /// Verify the selected IP, reset and configure.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => self.restart(h, true).await,
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    /// Abort any active frame and reinitialize. Quiesce external stream
    /// sources first. On failure keep every mapping pinned.
    pub async fn recover<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        self.restart(h, true).await?;
        h.fence(Fence::DmaRead);
        Ok(())
    }
    /// Reset, mask all owned sources and release DMA ownership.
    pub async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Gone => Err(Error::Gone),
            State::Stopped | State::Attached => {
                enter(h, &mut self.state, State::Stopped);
                Ok(())
            }
            _ => {
                self.restart(h, false).await?;
                h.fence(Fence::DmaRead);
                Ok(())
            }
        }
    }
    #[inline]
    fn publish<P: Program + ?Sized>(
        &self,
        frame: Frame,
        p: &P,
        address: u32,
        headers: u16,
    ) -> Result<()> {
        let m = &self.regs;
        self.idle()?;
        self.write_checked(r::IP_PROCESSING, 1)?;
        if frame.count > 1 {
            self.write_checked(r::CMDQ_ENABLE, 0)?;
        }
        m.write(r::IP_USE_OTF_PATH, frame.paths.encode());
        m.write(
            r::IP_USE_CINFIFO_NEW_FRAME_IN,
            u32::from(frame.paths.synchronize),
        );
        if self.loader.is_none() {
            p.emit(&mut program::Direct(m))?;
        }
        self.version()?;
        // A single GDC command starts at ADD_TO_QUEUE. FRO starts on
        // ENABLE after every indexed command is resident.
        if frame.count == 1 {
            self.write_checked(r::CMDQ_ENABLE, 1)?;
        }
        // linux: is_scaler_start. A burst shares one image, advancing
        // only the DMA index and the enabled command interrupt groups.
        for index in 0..frame.count {
            let groups = wire::groups(self.cfg.groups, index, frame.count)?;
            let [hi, mid, lo] = Command {
                address,
                headers,
                frame: frame.id,
                groups,
                index,
            }
            .encode()?;
            m.write(r::CMDQ_QUE_CMD_H, hi);
            m.write(r::CMDQ_QUE_CMD_M, mid);
            m.write(r::CMDQ_QUE_CMD_L, lo);
            m.write(r::CMDQ_ADD_TO_QUEUE_0, 1);
        }
        if frame.count > 1 {
            self.write_checked(r::CMDQ_ENABLE, 1)?;
        }
        if self.cfg.auto_clock {
            m.write(r::IP_PROCESSING, 0);
        }
        self.version()
    }
    /// Validate a complete image and publish it. All referenced client
    /// buffers must be mapped, initialized and synchronized for device
    /// access by the IP driver. A publication fault retains the lease.
    #[inline]
    pub fn submit<H: Barrier + Diag + ?Sized, P: Program + ?Sized>(
        &mut self,
        h: &H,
        frame: Frame,
        p: &P,
    ) -> Result<()> {
        self.running()?;
        if self.pending.is_some() {
            return Err(Invalid::Busy.into());
        }
        if frame.count == 0 || frame.count > self.cfg.max_frames {
            return Err(Invalid::Count.into());
        }
        if frame.paths.synchronize && frame.paths.input == [false; 2] {
            return Err(Invalid::Config.into());
        }
        let count = program::plan(p, self.cfg.loader_gate)?;
        let (address, headers) = if let Some(x) = &mut self.loader {
            if count > x.layout.capacity() {
                return Err(Invalid::Space.into());
            }
            x.prepare(frame.id, p)?
        } else {
            (0, 0)
        };
        self.pending = Some(frame);
        self.events = Masks::default();
        h.fence(Fence::DmaWrite);
        self.publish(frame, p, address, headers)
            .map_err(|e| self.fail(h, e))
    }
}
