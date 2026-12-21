//! ACPM discovery, mailbox ownership and shared buffer handles.
pub mod log;
use crate::{
    Error, Fault, Invalid, Result, Unsupported, Wait,
    channel::{Channel, Slot, Table},
    error::mailbox,
    sram::{Directory, Info, Region, Ring},
};
use gs_mailbox::{Config as Port, Mailbox};
use hw::{
    Barrier, Bound, Diag, Fence, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Resources bound.
    Attached,
    /// Firmware channels operational.
    Running,
    /// IRQ mask restored.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Stopped => Stopped,
    }
}
/// Wait limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Queue backpressure.
    pub space: Bound,
    /// Command completion.
    pub response: Bound,
    /// Firmware command drain.
    pub drain: Bound,
}

impl Timeouts {
    /// ACPM allows 500 ms for space. Fold the 100 ms response waits
    /// and retry windows into one deadline without resubmitting the RPC.
    pub const LINUX: Self = Self {
        space: Bound::new(ms(500), us(1)),
        response: Bound::new(ms(700), us(10)),
        drain: Bound::new(ms(100), us(10)),
    };
}
/// Firmware-owned SRAM mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Byte offset of the framework.
    pub init: u32,
    /// Mapped SRAM size.
    pub bytes: u32,
    /// Queue and response limits.
    pub timeouts: Timeouts,
}

impl Config {
    /// Use Linux queue deadlines.
    #[must_use]
    pub const fn new(init: u32, bytes: u32) -> Self {
        Self {
            init,
            bytes,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Acknowledged doorbells.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq(pub u16);
/// Interrupt access independent of per-channel request state.
#[derive(Clone)]
pub struct IrqHandle<M> {
    m: M,
    owned: u16,
}
impl<M: Mmio> IrqHandle<M> {
    /// Claim only interrupt-driven ACPM services.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let mut p = Mailbox::new(&self.m, Port::ACPM).map_err(mailbox)?;
        let mask = p.pending().map_err(mailbox)? & p.enabled().map_err(mailbox)? & self.owned;
        if mask != 0 {
            p.ack(mask).map_err(mailbox)?;
        }
        Ok(Irq(mask))
    }
}
/// Firmware transport. The sixteen slots correspond to hardware doorbells.
pub struct Controller<M, S = M> {
    m: M,
    s: S,
    cfg: Config,
    header: Region,
    state: State,
    directory: Option<Directory>,
    slots: [Option<Slot>; 16],
    owned: u16,
    saved: u16,
}
impl<M: Mmio, S: Mmio> Controller<M, S> {
    /// Bind the mailbox and SRAM without accessing hardware.
    pub fn new(m: M, s: S, cfg: Config) -> Result<Self> {
        if cfg.bytes & 3 != 0
            || [
                cfg.timeouts.space,
                cfg.timeouts.response,
                cfg.timeouts.drain,
            ]
            .iter()
            .any(|t| t.poll.is_zero() || t.limit.is_zero())
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        let header =
            Region::check(cfg.init, 188, cfg.bytes).map_err(|_| Error::Invalid(Invalid::Config))?;
        Ok(Self {
            m,
            s,
            cfg,
            header,
            state: State::Attached,
            directory: None,
            slots: [const { None }; 16],
            owned: 0,
            saved: 0,
        })
    }
    /// Lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Return the mappings.
    #[must_use]
    pub fn into_registers(self) -> (M, S) {
        (self.m, self.s)
    }
    fn port(&self) -> Result<Mailbox<&M>> {
        Mailbox::new(&self.m, Port::ACPM).map_err(mailbox)
    }
    fn directory(&self) -> Result<Directory> {
        self.directory.ok_or(Error::Invalid(Invalid::State))
    }
    /// Validate the firmware directory before enabling any interrupts.
    pub fn start(&mut self, h: &(impl Barrier + Diag)) -> Result<u16> {
        if self.state == State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        self.saved = self.port()?.enabled().map_err(mailbox)?;
        h.fence(Fence::DmaRead);
        let d = Directory::load(&self.s, self.header, self.cfg.bytes)?;
        self.slots = [const { None }; 16];
        let mut owned = 0;
        let mut interrupt = 0;
        for i in 0..d.len() {
            let info = d.info(&self.s, i)?;
            if owned & info.mask() != 0 {
                return Err(Error::Device(Fault::Directory));
            }
            for existing in self.slots.iter().flatten() {
                if existing
                    .info
                    .regions()
                    .any(|a| info.regions().any(|b| a.overlaps(b)))
                {
                    return Err(Error::Device(Fault::Directory));
                }
            }
            if let Some((tx, rx)) = info.outgoing.zip(info.incoming) {
                for r in [tx.front, tx.rear, rx.front, rx.rear] {
                    Ring::cursor(&self.s, r, info.entries)?;
                }
            }
            owned |= info.mask();
            if !info.polling {
                interrupt |= info.mask();
            }
            self.slots[usize::from(info.id)] = Some(Slot::new(info));
        }
        self.port()?
            .enable((self.saved & !owned) | interrupt)
            .map_err(mailbox)?;
        self.owned = owned;
        self.directory = Some(d);
        enter(h, &mut self.state, State::Running);
        Ok(owned)
    }
    /// Descriptor for the hardware channel ID.
    pub fn info(&self, id: u8) -> Result<Info> {
        self.directory()?;
        self.slots
            .get(usize::from(id))
            .and_then(Option::as_ref)
            .map(|s| s.info)
            .ok_or(Error::Invalid(Invalid::Channel))
    }
    /// Borrow the complete local and remote arrays of a bidirectional
    /// buffer channel. Pairing and alias checks run at discovery.
    pub fn table<'a, B: Barrier + ?Sized>(
        &'a mut self,
        id: u8,
        barrier: &'a B,
    ) -> Result<Table<'a, M, S, B>> {
        let info = self.info(id)?;
        let remote = info.buffer.ok_or(Error::Invalid(Invalid::Channel))?;
        let local = info
            .requests
            .ok_or(Error::Unsupported(Unsupported::ReceiveOnly))?;
        Ok(Table {
            m: &self.m,
            s: &self.s,
            barrier,
            remote,
            local,
            mask: info.mask(),
        })
    }
    /// Acquire a fixed-size channel. Sequence tracking survives endpoint drops.
    pub fn channel<'a, const N: usize, B: Barrier + ?Sized>(
        &'a mut self,
        id: u8,
        barrier: &'a B,
    ) -> Result<Channel<'a, M, S, B, N>> {
        if self.info(id)?.size as usize / 4 != N || N == 0 {
            return Err(Error::Invalid(Invalid::Size));
        }
        let slot = self.slots[usize::from(id)]
            .as_mut()
            .ok_or(Error::Invalid(Invalid::Channel))?;
        Ok(Channel {
            slot,
            barrier,
            m: &self.m,
            s: &self.s,
            timeouts: self.cfg.timeouts,
        })
    }
    /// Switch event delivery on a single endpoint.
    pub fn polling(&mut self, id: u8, on: bool) -> Result<()> {
        let info = self.info(id)?;
        let mut p = self.port()?;
        let old = p.enabled().map_err(mailbox)?;
        p.enable(if on {
            old & !info.mask()
        } else {
            old | info.mask()
        })
        .map_err(mailbox)?;
        if let Some(slot) = &mut self.slots[usize::from(id)] {
            slot.info.polling = on;
        }
        Ok(())
    }
    /// Split the hard IRQ endpoint after discovery.
    pub fn irq_handle(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.directory()?;
        Ok(IrqHandle {
            m: self.m.clone(),
            owned: self.owned,
        })
    }
    /// Mark single-buffer channels ready and return the channels to service.
    pub fn on_irq(&mut self, irq: Irq) -> Result<u16> {
        self.directory()?;
        let mask = irq.0 & self.owned;
        for slot in self.slots.iter_mut().flatten() {
            if slot.info.buffer.is_some() && mask & slot.info.mask() != 0 {
                slot.ready = true;
            }
        }
        Ok(mask)
    }
    /// Find a named plugin buffer using the firmware's versioned linked list.
    pub fn find(&self, name: &[u8]) -> Result<Option<Region>> {
        let r = self.directory()?.find(&self.s, name)?;
        self.port()?.pending().map_err(mailbox)?;
        Ok(r)
    }
    /// Return the frequency and voltage map if it is present.
    pub fn fvmap(&self, bytes: u32) -> Result<Option<Region>> {
        self.directory()?.fvmap(&self.s, bytes)
    }
    /// Copy a range from a previously discovered export.
    pub fn read(&self, b: &impl Barrier, r: Region, offset: u32, out: &mut [u32]) -> Result<()> {
        self.directory()?;
        Region::check(r.start(), r.bytes(), self.cfg.bytes)?;
        let n = u32::try_from(core::mem::size_of_val(out))
            .map_err(|_| Error::Invalid(Invalid::Size))?;
        let start = r.index(offset, n)?;
        b.fence(Fence::DmaRead);
        for (i, v) in out.iter_mut().enumerate() {
            *v = self.s.read(Reg::new(start + i * 4));
        }
        self.port()?.pending().map_err(mailbox)?;
        Ok(())
    }
    /// True when the command and response producer counters agree.
    /// Used by the last CPU to recheck the FVP queue before system idle.
    /// linux: is_acpm_ipc_flushed.
    pub fn flushed(&self, id: u8) -> Result<bool> {
        let info = self.info(id)?;
        let Some((tx, rx)) = info.outgoing.zip(info.incoming) else {
            return Ok(true);
        };
        Ok(Ring::cursor(&self.s, tx.front, info.entries)?
            == Ring::cursor(&self.s, rx.front, info.entries)?)
    }
    /// Wait for outstanding firmware processing, without consuming responses.
    pub async fn flush(&self, h: &(impl Sleep + Diag), id: u8) -> Result<()> {
        self.info(id)?;
        wait::until(h, Wait::Drain, self.cfg.timeouts.drain, || {
            match self.flushed(id) {
                Ok(done) => done.then_some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    /// Require local responses to have been consumed before releasing channels.
    pub fn stop(&mut self, h: &impl Diag) -> Result<()> {
        self.directory()?;
        if self.slots.iter().flatten().any(|s| s.busy != 0) {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let mut p = self.port()?;
        let enabled = p.enabled().map_err(mailbox)?;
        p.enable((enabled & !self.owned) | (self.saved & self.owned))
            .map_err(mailbox)?;
        self.directory = None;
        self.owned = 0;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Forget all queue state only after an external firmware reset. Retire
    /// old interrupt handles and buffer descriptors before rediscovery.
    pub fn after_reset(&mut self, h: &impl Diag) {
        self.directory = None;
        self.owned = 0;
        self.slots = [const { None }; 16];
        enter(h, &mut self.state, State::Attached);
    }
}
