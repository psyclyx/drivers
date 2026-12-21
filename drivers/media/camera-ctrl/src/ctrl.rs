//! Controller state, list validation, identity and pending releases.
//! Linux `cam_sensor_match_id`, `cam_sensor_apply_settings` and the
//! transaction loops in `lwis_i2c.c` and `lwis_spi.c`.
use crate::{
    Addressing, Bus, Command, Error, Fault, Gate, Identity, Invalid, Need, Poll, Register, Result,
    Target, Unsupported, Width, Write,
};
use hw::{Diag, Sleep, lifecycle::enter};

/// Device-specific protocol choices, without any bus borrow.
#[derive(Debug, Clone, Copy)]
pub struct Config<T> {
    /// I²C address or SPI chip select and mode.
    pub target: T,
    /// Width of every register address.
    pub offset: Width,
    /// Default width of scalar registers.
    pub value: Width,
    /// Optional masked identity check at start.
    pub identity: Option<Identity>,
    /// Reject all changes including temporary page enables.
    pub read_only: bool,
    /// Data bytes per read transaction.
    pub read_limit: u16,
    /// Data bytes per write transaction, excluding the address.
    pub write_limit: u16,
}
impl<T: Target> Config<T> {
    /// Set the initial payload limits to fit a 16-bit message length.
    #[must_use]
    pub const fn new(target: T, offset: Width, value: Width) -> Self {
        Self {
            target,
            offset,
            value,
            identity: None,
            read_only: false,
            read_limit: u16::MAX,
            write_limit: u16::MAX - offset as u16,
        }
    }
    /// Native-width register at this offset.
    #[must_use]
    pub const fn reg(&self, offset: u32) -> Register {
        Register::new(offset, self.value)
    }

    pub(crate) fn access(
        &self,
        offset: u32,
        len: usize,
        mode: Addressing,
        write: bool,
    ) -> Result<()> {
        if write && self.read_only {
            return Err(Unsupported::ReadOnly.into());
        }
        let limit = if write {
            self.write_limit
        } else {
            self.read_limit
        };
        mode.check(offset, len, self.offset.last(T::SPI), limit)
    }
    pub(crate) fn readable(&self, reg: Register) -> Result<()> {
        self.access(reg.offset, reg.width.bytes(), Addressing::Single, false)
    }
    pub(crate) fn writable(&self, op: Write) -> Result<()> {
        self.access(
            op.reg.offset,
            op.reg.width.bytes(),
            Addressing::Single,
            true,
        )?;
        op.reg.width.pack(op.value)?;
        Ok(())
    }
    pub(crate) fn gate(&self, gate: Gate) -> Result<()> {
        self.writable(gate.enable)?;
        self.writable(gate.release)
    }
    pub(crate) fn poll(&self, poll: Poll) -> Result<()> {
        self.readable(poll.reg)?;
        if !poll.bound.limit.is_zero() && poll.bound.poll.is_zero() {
            return Err(Invalid::Interval.into());
        }
        if poll.mask == 0 || poll.mask > poll.reg.width.mask() {
            return Err(Invalid::Value(poll.mask).into());
        }
        if poll.expected & !poll.mask != 0 {
            return Err(Invalid::Value(poll.expected).into());
        }
        Ok(())
    }
    pub(crate) fn validate(&self) -> Result<()> {
        self.target.validate(self.offset)?;
        if self.read_limit == 0 {
            return Err(Invalid::Length(0).into());
        }
        if self.write_limit == 0 || self.write_limit > u16::MAX - self.offset as u16 {
            return Err(Invalid::Length(usize::from(self.write_limit)).into());
        }
        if let Some(id) = self.identity {
            self.readable(id.reg)?;
            if id.mask > id.reg.width.mask() || id.expected & !id.extract(u32::MAX) != 0 {
                return Err(Invalid::Value(id.expected).into());
            }
        }
        Ok(())
    }

    /// Check a complete command list and calculate its storage footprint.
    /// Both lengths are exact for this configuration.
    pub fn requirements(&self, list: &[Command<'_>]) -> Result<Need> {
        self.validate()?;
        let mut need = Need::default();
        for &op in list {
            let mut output = 0;
            match op {
                Command::Read(reg) => {
                    self.readable(reg)?;
                    output = reg.width.bytes();
                }
                Command::Write(write) => self.writable(write)?,
                Command::Modify { reg, mask, value } => {
                    self.readable(reg)?;
                    self.writable(reg.set(value))?;
                    if mask == 0 || mask > reg.width.mask() {
                        return Err(Invalid::Value(mask).into());
                    }
                }
                Command::Poll(poll) => self.poll(poll)?,
                Command::ReadBatch {
                    offset,
                    len,
                    addressing,
                } => {
                    self.access(offset, len, addressing, false)?;
                    output = len;
                }
                Command::WriteBatch {
                    offset,
                    bytes,
                    addressing,
                } => {
                    self.access(offset, bytes.len(), addressing, true)?;
                    let n = bytes.len().min(usize::from(self.write_limit));
                    need.scratch = need.scratch.max(self.offset.bytes() + n);
                }
                Command::Timestamp(at) => self.access(at, 8, Addressing::Single, true)?,
                Command::Delay(_) => {}
            }
            need.output = need
                .output
                .checked_add(output)
                .ok_or(Invalid::Length(output))?;
        }
        Ok(need)
    }
}

/// Caller storage for one program.
#[derive(Debug)]
pub struct Buffers<'a> {
    /// Packed results in command order.
    pub output: &'a mut [u8],
    /// Staging space for the largest prefixed batch write.
    pub scratch: &'a mut [u8],
}
impl Buffers<'_> {
    /// No batch writes or returned data.
    #[must_use]
    pub fn empty() -> Self {
        Self {
            output: &mut [],
            scratch: &mut [],
        }
    }
    pub(crate) fn check(&self, need: Need) -> Result<()> {
        if self.output.len() < need.output || self.scratch.len() < need.scratch {
            return Err(Invalid::Buffers {
                output: need.output,
                scratch: need.scratch,
            }
            .into());
        }
        Ok(())
    }
}

/// Completed work in the last started command list or calibration read.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Progress {
    /// Whole commands or pages completed.
    pub completed: usize,
    /// Confirmed result bytes, including complete chunks of a partial read.
    pub output: usize,
    /// Data bytes in completed messages of the current batch.
    pub batch: usize,
}

/// Control and streaming lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Software only.
    Attached,
    /// Identity check or a control program in progress.
    Applying,
    /// Identified and available for commands.
    Ready,
    /// A persistent stream gate is open.
    Streaming,
    /// Holds and stream released.
    Stopped,
    /// Recover or stop before further use.
    Failed,
    /// Adapter disappeared.
    Gone,
}
hw::staged! {
    State{
        Attached=>Attached,Applying=>Handoff,Ready=>Configured,Streaming=>Running,
        Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
    }
}

/// One camera peripheral and its outstanding gate releases.
pub struct Controller<T> {
    pub(crate) cfg: Config<T>,
    pub(crate) state: State,
    pub(crate) progress: Progress,
    id: Option<u32>,
    pub(crate) hold: Option<(T, Write)>,
    pub(crate) stream: Option<crate::frame::Stream>,
    pub(crate) last_frame: Option<u64>,
}
impl<T: Target> Controller<T> {
    /// Validate the target and widths without bus I/O.
    pub fn new(cfg: Config<T>) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            cfg,
            state: State::Attached,
            progress: Progress::default(),
            id: None,
            hold: None,
            stream: None,
            last_frame: None,
        })
    }
    /// Address and format choices made on attach.
    #[must_use]
    pub const fn config(&self) -> &Config<T> {
        &self.cfg
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Raw identity word, if this target has an ID register.
    #[must_use]
    pub const fn detected(&self) -> Option<u32> {
        self.id
    }
    /// Progress of the most recently started command list.
    #[must_use]
    pub const fn progress(&self) -> Progress {
        self.progress
    }
    /// Did a temporary gate remain open across an interruption?
    #[must_use]
    pub const fn held(&self) -> bool {
        self.hold.is_some()
    }

    pub(crate) fn usable(&self) -> Result<State> {
        match self.state {
            State::Ready | State::Streaming => Ok(self.state),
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
    pub(crate) fn applying<H: Diag + ?Sized>(&mut self, h: &H) {
        self.progress = Progress::default();
        enter(h, &mut self.state, State::Applying);
    }

    /// Probe an optional identity. On recovery first close any interrupted
    /// hold and stream. No command list is implicitly replayed.
    pub async fn start<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state == State::Streaming {
            return Err(Invalid::State.into());
        }
        self.applying(h);
        self.cleanup(b, h).await?;
        self.id = None;
        if let Some(id) = self.cfg.identity {
            let raw = self
                .sample(b, h, self.cfg.target, id.reg)
                .await
                .map_err(|e| self.fail(h, e))?;
            let observed = id.extract(raw);
            if observed != id.expected {
                return Err(self.fail(
                    h,
                    Fault::Identity {
                        expected: id.expected,
                        observed,
                    }
                    .into(),
                ));
            }
            self.id = Some(raw);
        }
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }

    /// Execute an entire prevalidated list, returning the number of
    /// bytes appended to `buffers.output`.
    pub async fn execute<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        list: &[Command<'_>],
        buffers: Buffers<'_>,
    ) -> Result<usize> {
        let prior = self.usable()?;
        buffers.check(self.cfg.requirements(list)?)?;
        self.applying(h);
        let r = self.run(b, h, list, buffers).await;
        self.finish(b, h, prior, r).await?;
        Ok(self.progress.output)
    }
    /// Read one register as a host integer.
    pub async fn read<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        reg: Register,
    ) -> Result<u32> {
        self.usable()?;
        self.cfg.readable(reg)?;
        self.sample(b, h, self.cfg.target, reg)
            .await
            .map_err(|e| self.fail(h, e))
    }
    /// Write one register and wait for its requested delay.
    pub async fn write<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        write: Write,
    ) -> Result<()> {
        let prior = self.usable()?;
        self.cfg.writable(write)?;
        self.applying(h);
        self.put(b, h, self.cfg.target, write)
            .await
            .map_err(|e| self.fail(h, e))?;
        self.progress.completed = 1;
        enter(h, &mut self.state, prior);
        Ok(())
    }

    /// Close temporary gates and stop the stream before releasing the
    /// bus and external power. A failed release remains pending.
    pub async fn stop<B: Bus<T> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        enter(h, &mut self.state, State::Applying);
        self.cleanup(b, h).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
