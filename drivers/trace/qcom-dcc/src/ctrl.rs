//! DCC v2 snapshot ownership and quiescence.
use crate::{
    Error, Fault, Invalid, List, MAX_WORDS, Result, Size, Unsupported, Wait,
    regs::{self, Registers, SRAM, STRIDE, extended},
};
use hw::{
    Barrier, Bound, Diag, Fence, Field, Hal, Mmio, Reg, Sleep, lifecycle::enter, time::us, wait,
};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Waiting for identification.
    Attached,
    /// Acquiring the requested lists.
    Starting,
    /// Ready for capture.
    Armed,
    /// External triggers masked.
    Sampling,
    /// Waiting for in-flight bus reads.
    Stopping,
    /// Configuration retained by the caller.
    Suspended,
    /// No list locks held.
    Stopped,
    /// Retry stop after restoring access.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Armed => Running,
        Sampling => Configured,
        Stopping => Handoff,
        Suspended => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// Trigger connected to the list. The software strobe is always available.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trigger {
    /// Only explicit host sampling.
    Software,
    /// Platform trigger.
    Hardware,
    /// Cross-trigger input.
    Cti,
}
impl Trigger {
    const fn bits(self) -> u32 {
        match self {
            Self::Software => 0,
            Self::Hardware => regs::TRIGGER,
            Self::Cti => regs::TRIGGER | regs::CTI,
        }
    }
}

/// Deadline for the shared capture engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Current bus transaction and list completion.
    pub idle: Bound,
}
impl Timeouts {
    /// linux: dcc_ready.
    pub const LINUX: Self = Self {
        idle: Bound::new(us(100), us(1)),
    };
}

/// Host-owned SRAM partition and capture settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Offset in bytes of the supplied mapping in DCC SRAM.
    pub ram_offset: u32,
    /// Size of this exclusively reserved mapping in bytes.
    pub ram_bytes: u32,
    /// Additional hardware trigger, if any.
    pub trigger: Trigger,
    /// Bus timer. Zero preserves the hardware default.
    pub transaction_timeout: u8,
    /// Host polling limits.
    pub timeouts: Timeouts,
}
impl Config {
    /// Linux default settings for a supplied SRAM partition.
    pub const fn linux(ram_offset: u32, ram_bytes: u32) -> Self {
        Self {
            ram_offset,
            ram_bytes,
            trigger: Trigger::Hardware,
            transaction_timeout: 0x3f,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Capabilities reported by the engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Hardware revision word.
    pub version: u32,
    /// Extended register layout.
    pub extended: bool,
    /// Number of lists.
    pub lists: u8,
    /// Per-transaction watchdog is implemented.
    pub timer: bool,
}
impl Detected {
    fn registers(self) -> Registers {
        if self.extended {
            Registers::EXTENDED
        } else {
            Registers::COMPACT
        }
    }
}

fn measure(lists: &[List<'_>], cfg: Config) -> Result<Size> {
    if (cfg.ram_offset | cfg.ram_bytes) & 3 != 0
        || cfg.ram_bytes == 0
        || cfg.ram_offset / 4 > MAX_WORDS
        || cfg.ram_bytes / 4 > MAX_WORDS - cfg.ram_offset / 4
    {
        return Err(Invalid::Sram.into());
    }
    if cfg.transaction_timeout > 0x3f {
        return Err(Invalid::Timeout.into());
    }
    let mut mask = 0u32;
    let mut total = Size {
        values: 0,
        descriptors: 0,
    };
    if lists.is_empty() {
        return Err(Invalid::List.into());
    }
    for list in lists {
        let bit = 1 << list.slot();
        if mask & bit != 0 {
            return Err(Invalid::List.into());
        }
        mask |= bit;
        let size = list.size();
        total.descriptors += size.descriptors;
        total.values += size.values;
        if total.descriptors + total.values > cfg.ram_bytes / 4 {
            return Err(Invalid::Capacity.into());
        }
    }
    Ok(total)
}

#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

fn checked(m: &impl Mmio, r: Reg<u32>, v: u32) -> Result<()> {
    m.write(r, v);
    if read(m, r)? != v {
        return Err(Fault::Write(r.offset).into());
    }
    Ok(())
}

fn place(lists: &[List<'_>]) -> impl Iterator<Item = (usize, u32, Size)> {
    let mut word = 0;
    lists.iter().map(move |l| {
        let at = word;
        let n = l.size();
        word += n.descriptors + n.values;
        (usize::from(l.slot()), at, n)
    })
}

/// Exclusive control of the selected hardware lists and one SRAM
/// partition. Keep all source registers powered while armed.
pub struct Controller<'a, M, S> {
    m: M,
    ram: S,
    cfg: Config,
    lists: &'a [List<'a>],
    size: Size,
    state: State,
    held: u32,
    layout: Registers,
    written: bool,
}

impl<'a, M: Mmio, S: Mmio> Controller<'a, M, S> {
    /// Validate the entire request before any register access. The second
    /// mapping begins at the start of the host's partition.
    pub fn new(m: M, ram: S, lists: &'a [List<'a>], cfg: Config) -> Result<Self> {
        let size = measure(lists, cfg)?;
        Ok(Self {
            m,
            ram,
            cfg,
            lists,
            size,
            state: State::Attached,
            held: 0,
            layout: Registers::COMPACT,
            written: false,
        })
    }

    /// Current state, including interrupted control operations.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Owned slot mask. Keep power and source votes while nonzero.
    pub const fn held(&self) -> u32 {
        self.held
    }
    /// Total descriptor and result word counts.
    pub const fn size(&self) -> Size {
        self.size
    }
    /// Read the layout without taking ownership.
    pub fn identify(&self) -> Result<Detected> {
        let version = read(&self.m, extended::DCC_HW_VERSION)?;
        let info = read(&self.m, extended::DCC_HW_INFO)?;
        let extended = info & 0x3f == 0x3f;
        let lists = if extended {
            read(&self.m, extended::DCC_LL_NUM_INFO)?
        } else {
            8
        };
        if !(1..=32).contains(&lists) {
            return Err(Unsupported::Lists(lists).into());
        }
        Ok(Detected {
            version,
            extended,
            lists: lists as u8,
            timer: extended && info & 0x80 != 0,
        })
    }

    fn free(&self, id: usize) -> Result<()> {
        if read(&self.m, self.layout.ll_lock.at(id, STRIDE))? & 1 != 0
            || read(&self.m, self.layout.ll_cfg.at(id, STRIDE))? != 0
        {
            return Err(Fault::InUse(id as u8).into());
        }
        Ok(())
    }
    fn owned(&self, id: usize) -> Result<()> {
        if read(&self.m, self.layout.ll_lock.at(id, STRIDE))? & 1 == 0 {
            return Err(Fault::Ownership(id as u8).into());
        }
        Ok(())
    }
    async fn idle(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        wait::field(
            h,
            Wait::Idle,
            &self.m,
            self.layout.status,
            Field::new(0, 2),
            0,
            self.cfg.timeouts.idle,
        )
        .await?;
        Ok(())
    }

    // Order descriptors and read back every word while all their
    // triggers are disabled. Leave other owners' SRAM untouched.
    fn upload(&self, h: &(impl Barrier + ?Sized), list: List<'_>, base: u32) -> Result<()> {
        let mut i = base;
        list.encode(|word| {
            self.ram.write(SRAM.at(i as usize, 4), word);
            i += 1;
        });
        for j in i..i + list.size().values {
            self.ram.write(SRAM.at(j as usize, 4), 0xdede_dede);
        }
        h.fence(Fence::Full);
        i = base;
        let mut error = None;
        list.encode(|v| {
            if error.is_none() {
                match read(&self.ram, SRAM.at(i as usize, 4)) {
                    Err(e) => error = Some(e),
                    Ok(actual) if actual != v => error = Some(Fault::Program(i).into()),
                    _ => {}
                }
            }
            i += 1;
        });
        error.map_or(Ok(()), Err)
    }

    fn configure(&self, id: usize, base: u32, size: Size, device: Detected) -> Result<()> {
        let r = self.layout;
        let word = base + self.cfg.ram_offset / 4;
        checked(&self.m, r.ll_base.at(id, STRIDE), word)?;
        checked(&self.m, r.fd_base.at(id, STRIDE), word + size.descriptors)?;
        checked(&self.m, r.ll_timeout.at(id, STRIDE), 0xfff)?;
        if device.timer
            && self.cfg.transaction_timeout != 0
            && let Some(timer) = r.trans_timeout
        {
            checked(
                &self.m,
                timer.at(id, STRIDE),
                u32::from(self.cfg.transaction_timeout),
            )?;
        }
        checked(&self.m, r.ll_int_enable.at(id, STRIDE), 0)?;
        self.m.write(r.ll_int_status.at(id, STRIDE), 7);
        self.m.write(r.ll_bus_access_status.at(id, STRIDE), 3);
        self.owned(id)
    }

    fn triggers(&self, v: u32) -> Result<()> {
        for list in self.lists {
            let id = usize::from(list.slot());
            if self.held & (1 << id) == 0 {
                continue;
            }
            self.owned(id)?;
            checked(&self.m, self.layout.ll_cfg.at(id, STRIDE), v)?;
        }
        Ok(())
    }
    async fn acquire(&mut self, h: &(impl Hal + ?Sized)) -> Result<Detected> {
        let device = self.identify()?;
        self.layout = device.registers();
        for list in self.lists {
            if list.slot() >= device.lists {
                return Err(Unsupported::Slot(list.slot()).into());
            }
            self.free(usize::from(list.slot()))?;
        }
        self.idle(h).await?;
        for list in self.lists {
            let id = usize::from(list.slot());
            self.free(id)?;
            checked(&self.m, self.layout.ll_lock.at(id, STRIDE), 1)?;
            self.held |= 1 << id;
        }
        self.written = true;
        for ((id, base, size), list) in place(self.lists).zip(self.lists) {
            self.upload(h, *list, base)?;
            self.configure(id, base, size, device)?;
        }
        h.fence(Fence::Full);
        self.triggers(self.cfg.trigger.bits())?;
        Ok(device)
    }

    /// Claim and arm every requested slot. On error or cancellation
    /// call [`Self::stop`] before releasing any clocks or mappings.
    pub async fn start(&mut self, h: &(impl Hal + ?Sized)) -> Result<Detected> {
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Suspended
        ) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Starting);
        let result = self.acquire(h).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Armed
            } else {
                State::Failed
            },
        );
        result
    }

    fn bus_status(&self) -> Result<()> {
        for list in self.lists {
            let slot = list.slot();
            let reg = self
                .layout
                .ll_bus_access_status
                .at(usize::from(slot), STRIDE);
            let status = read(&self.m, reg)?;
            if status != 0 {
                self.m.write(reg, 3);
                self.owned(usize::from(slot))?;
                return Err(Fault::Bus(slot, status).into());
            }
        }
        Ok(())
    }
    fn collect(&self, out: &mut [u32]) -> Result<()> {
        let mut pos = 0;
        for (id, base, size) in place(self.lists) {
            let data = base + size.descriptors;
            for i in 0..size.values {
                // All bits set is valid in a sampled counter. Test for
                // removal on the terminator and ownership registers.
                out[pos] = self.ram.read(SRAM.at((data + i) as usize, 4));
                pos += 1;
            }
            if read(&self.ram, SRAM.at((data - 1) as usize, 4))? != 3 << 30 {
                return Err(Fault::Program(data - 1).into());
            }
            self.owned(id)?;
        }
        Ok(())
    }
    async fn snapshot(&self, h: &(impl Hal + ?Sized), manual: bool, out: &mut [u32]) -> Result<()> {
        self.triggers(0)?;
        self.idle(h).await?;
        self.bus_status()?;
        if manual {
            for list in self.lists {
                self.m.write(
                    self.layout
                        .ll_sw_trigger
                        .at(usize::from(list.slot()), STRIDE),
                    1,
                );
            }
            h.fence(Fence::Full);
            self.idle(h).await?;
            self.bus_status()?;
        }
        h.fence(Fence::Full);
        self.collect(out)?;
        h.fence(Fence::Full);
        self.triggers(self.cfg.trigger.bits())
    }

    /// Mask triggers, wait for quiescence and copy the samples in list
    /// order. `Software` requests a fresh sample. `Latched` reads the
    /// SRAM left by an external capture. The caller must have observed
    /// that trigger. Discard the entire output on failure.
    pub async fn capture(
        &mut self,
        h: &(impl Hal + ?Sized),
        source: Source,
        out: &mut [u32],
    ) -> Result<usize> {
        if self.state != State::Armed
            || (source == Source::Latched && self.cfg.trigger == Trigger::Software)
        {
            return Err(Invalid::State.into());
        }
        let count = self.size.values as usize;
        if out.len() < count {
            return Err(Invalid::Capacity.into());
        }
        enter(h, &mut self.state, State::Sampling);
        let result = self.snapshot(h, source == Source::Software, out).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Armed
            } else {
                State::Failed
            },
        );
        result.map(|()| count)
    }

    async fn release(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.held == 0 {
            return Ok(());
        }
        self.triggers(0)?;
        self.idle(h).await?;
        if self.written {
            for i in 0..self.size.values + self.size.descriptors {
                self.ram.write(SRAM.at(i as usize, 4), 0);
            }
            h.fence(Fence::Full);
            if read(&self.ram, SRAM)? != 0 {
                return Err(Fault::Program(0).into());
            }
            self.written = false;
        }
        for list in self.lists {
            let id = usize::from(list.slot());
            if self.held & (1 << id) == 0 {
                continue;
            }
            self.owned(id)?;
            checked(&self.m, self.layout.ll_base.at(id, STRIDE), 0)?;
            checked(&self.m, self.layout.fd_base.at(id, STRIDE), 0)?;
            checked(&self.m, self.layout.ll_lock.at(id, STRIDE), 0)?;
            self.held &= !(1 << id);
        }
        Ok(())
    }

    async fn end(&mut self, h: &(impl Hal + ?Sized), next: State) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        let result = self.release(h).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() { next } else { State::Failed },
        );
        result
    }
    /// Disable captures, scrub used SRAM and release the list locks.
    /// Safe to retry after a timeout or cancellation.
    pub async fn stop(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.end(h, State::Stopped).await
    }
    /// Release the hardware before power loss. Reapply the retained
    /// programs with [`Self::start`] on resume.
    pub async fn suspend(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.state != State::Armed {
            return Err(Invalid::State.into());
        }
        self.end(h, State::Suspended).await
    }
}

/// Select fresh or externally triggered data.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Trigger the armed list set immediately.
    Software,
    /// Drain the most recent external capture.
    Latched,
}
