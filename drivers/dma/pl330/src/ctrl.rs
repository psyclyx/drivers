//! PrimeCell handoff, channel allocation and DMA program lifetime.
//! linux: `drivers/dma/pl330.c` read_dmac_config, _execute_DBGINSN,
//! _trigger, _stop, pl330_request_channel and pl330_submit_req.
use crate::{
    Binding, Capabilities, Error, Fault, Invalid, Phase, Program, Quirks, Result, Thread,
    Unsupported, Wait, regs as r,
    wire::{self, Encoding},
};
use dma::{Channel, Transfer};
use hw::{
    AmbaId, Bound, BusAddr, Diag, DmaBuffer, Fence, Hal, Mmio, Reg, Segment,
    bits::Register,
    lifecycle::enter,
    mmio::Access,
    time::{ms, us},
    wait,
};

/// Optional 36-bit Exynos extension. Each mapping points directly to a
/// single high-address word. All instruction slots share one window.
#[derive(Debug, Clone)]
pub struct Extension<M> {
    /// Instruction read address extension.
    pub instruction: M,
    /// Per-channel (read, write) extension pair. Supply each owned channel.
    pub data: [Option<(M, M)>; r::CHANNELS],
}
/// Bounded engine and client waits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Debug port busy.
    pub debug: Bound,
    /// Thread transition and stop.
    pub stop: Bound,
    /// Optional polling for a transfer or period event.
    pub event: Bound,
}
impl Timeouts {
    /// linux: _until_dmac_idle uses 5 ms. Also bound the reference
    /// driver's unbounded state loops. The event budget is caller policy.
    pub const LINUX: Self = Self {
        debug: Bound::new(ms(5), us(1)),
        stop: Bound::new(ms(5), us(1)),
        event: Bound::new(ms(1000), us(10)),
    };
}
/// Hardware ownership and instruction storage policy.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Bytes per channel at offset `thread * slot_bytes`.
    pub slot_bytes: usize,
    /// Mask of caller-owned physical threads.
    pub channels: u8,
    /// Mask of caller-owned interrupt events.
    pub events: u32,
    /// Mask of available peripheral request lines.
    pub requests: u32,
    /// Quiesce non-idle owned threads at startup. Requires exclusive
    /// authority over the manager to kill a faulted manager.
    pub takeover: bool,
    /// Peripheral instruction variants.
    pub quirks: Quirks,
    /// Poll bounds.
    pub timeouts: Timeouts,
}
impl Config {
    /// Use all available channels, events and lines. Refuse a live engine.
    #[must_use]
    pub const fn new(slot_bytes: usize) -> Self {
        Self {
            slot_bytes,
            channels: u8::MAX,
            events: u32::MAX,
            requests: u32::MAX,
            takeover: false,
            quirks: Quirks::NONE,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Controller state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed with no I/O.
    Attached,
    /// Probing identity and resources.
    Reset,
    /// Programming the instruction extension.
    Configured,
    /// Ready for clients.
    Running,
    /// Quiescent. The platform may remove clocks.
    Suspended,
    /// Quiescing owned threads.
    Stopping,
    /// Stopped and leases invalidated.
    Stopped,
    /// Teardown required.
    Failed,
}
hw::staged! {State{Attached=>Attached,Reset=>Reset,Configured=>Configured,
Running=>Running,Suspended=>Stopped,Stopping=>Stopped,Stopped=>Stopped,Failed=>Failed,}}

/// A reservation on this controller. Generation checks prevent an old
/// handle from controlling a reassigned thread.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Token {
    binding: Binding,
    generation: u64,
}
impl Token {
    /// Assigned physical resources.
    #[must_use]
    pub const fn binding(self) -> Binding {
        self.binding
    }
    pub(crate) const fn index(self) -> usize {
        self.binding.channel as usize
    }
    pub(crate) const fn event(self) -> u32 {
        1 << self.binding.event
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Slot {
    pub(crate) token: Token,
    pub(crate) phase: Phase,
    pub(crate) program: Option<Program>,
    pub(crate) issue: u64,
}
/// Controller and its device-visible instruction storage.
pub struct Controller<M, D> {
    pub(crate) mmio: M,
    extension: Option<Extension<M>>,
    code: D,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    caps: Option<Capabilities>,
    pub(crate) channels: u8,
    pub(crate) events: u32,
    requests: u32,
    pub(crate) slots: [Option<Slot>; r::CHANNELS],
    generation: u64,
    pub(crate) power: u64,
    owns: bool,
}

#[inline]
pub(crate) fn read<T: Access + Register<Raw = u32>>(m: &impl Mmio, r: Reg<T>) -> Result<T> {
    let v = m.read(r);
    if v.is_all_ones() {
        Err(Error::Gone)
    } else {
        Ok(v)
    }
}
// All 32 bits can be meaningful in security masks, event status and
// addresses. Confirm an all-ones sample against a reserved-bit register.
#[inline]
pub(crate) fn full(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    let v = m.read(reg);
    if v == u32::MAX {
        read(m, r::CR0)?;
    }
    Ok(v)
}
fn checked(m: &impl Mmio, reg: Reg<u32>, value: u32, mask: u32) -> Result<()> {
    m.write(reg, value);
    let got = if reg == r::INTEN {
        full(m, reg)?
    } else {
        read(m, reg)?
    };
    if (value ^ got) & mask != 0 {
        return Err(Fault::Readback {
            offset: reg.offset,
            wanted: value,
            got,
        }
        .into());
    }
    Ok(())
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Validate the contiguous instruction area and timing policy.
    /// No register access. A single 4 GiB instruction window must cover
    /// all slots, including on hardware with the Exynos extension.
    pub fn new(mmio: M, extension: Option<Extension<M>>, code: D, cfg: Config) -> Result<Self> {
        for b in [cfg.timeouts.debug, cfg.timeouts.stop, cfg.timeouts.event] {
            if b.poll.is_zero() {
                return Err(Invalid::Poll.into());
            }
        }
        if cfg.slot_bytes < 32
            || !cfg.slot_bytes.is_multiple_of(32)
            || code.len() < cfg.slot_bytes
            || code.len() > u32::MAX as usize
            || !code.bus_addr().is_aligned(32)
        {
            return Err(Invalid::Program.into());
        }
        let start = code.bus_addr().0;
        let last = start
            .checked_add(code.len() as u64 - 1)
            .ok_or(Invalid::Address)?;
        if start >> 32 != last >> 32 || last >> (if extension.is_some() { 36 } else { 32 }) != 0 {
            return Err(Invalid::Address.into());
        }
        Ok(Self {
            mmio,
            extension,
            code,
            cfg,
            state: State::Attached,
            caps: None,
            channels: 0,
            events: 0,
            requests: 0,
            slots: [None; r::CHANNELS],
            generation: 0,
            power: 0,
            owns: false,
        })
    }
    /// Current controller lifetime.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Probed identity and limits, before applying caller masks.
    #[must_use]
    pub const fn capabilities(&self) -> Option<Capabilities> {
        self.caps
    }
    /// Borrow the instruction buffer for observation after quiescence.
    pub const fn buffer(&self) -> &D {
        &self.code
    }
    /// Reclaim the instruction allocation after stop or physical isolation.
    pub fn into_buffer(self) -> D {
        self.code
    }
    /// Reclaim both mappings and instruction storage.
    pub fn into_parts(self) -> (M, Option<Extension<M>>, D) {
        (self.mmio, self.extension, self.code)
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    pub(crate) fn slot(&self, token: Token) -> Result<Slot> {
        self.slots[token.index()]
            .filter(|s| s.token == token)
            .ok_or_else(|| Invalid::Channel.into())
    }
    /// Current software phase.
    pub fn phase(&self, token: Token) -> Result<Phase> {
        Ok(self.slot(token)?.phase)
    }
    /// Published program metadata, if active.
    pub fn program(&self, token: Token) -> Result<Option<Program>> {
        Ok(self.slot(token)?.program)
    }
    fn set_phase(&mut self, token: Token, phase: Phase, program: Option<Program>) {
        let issue = match phase {
            Phase::Starting => self.generation,
            Phase::Idle => 0,
            _ => self.slots[token.index()].map_or(0, |slot| slot.issue),
        };
        self.slots[token.index()] = Some(Slot {
            token,
            phase,
            program,
            issue,
        });
    }
    fn finish(&mut self, h: &(impl Diag + ?Sized), r: Result<()>, success: State) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() { success } else { State::Failed },
        );
        r
    }
    fn thread(&self, channel: Option<u8>) -> Result<Thread> {
        let value = if let Some(id) = channel {
            read(&self.mmio, r::CS.at(usize::from(id), 8))?.0
        } else {
            read(&self.mmio, r::DS)?.0
        };
        Thread::decode(value).ok_or_else(|| Fault::Thread(value).into())
    }
    /// Current hardware thread status.
    pub fn status(&self, token: Token) -> Result<Thread> {
        self.running()?;
        self.slot(token)?;
        self.thread(Some(token.binding.channel))
    }
    async fn debug_idle(&self, h: &(impl Hal + ?Sized)) -> Result<()> {
        wait::bit(
            h,
            Wait::Debug,
            &self.mmio,
            r::DBGSTATUS,
            r::Debug::BUSY,
            false,
            self.cfg.timeouts.debug,
        )
        .await?;
        Ok(())
    }
    async fn debug(
        &self,
        h: &(impl Hal + ?Sized),
        instruction: r::Instruction,
        arg: u32,
    ) -> Result<()> {
        self.debug_idle(h).await?;
        self.mmio.write(r::DBGINST0, instruction);
        self.mmio.write(r::DBGINST1, arg);
        h.fence(Fence::DmaWrite);
        self.mmio.write(r::DBGCMD, 0);
        self.debug_idle(h).await
    }
    async fn until_state(
        &self,
        h: &(impl Hal + ?Sized),
        id: Option<u8>,
        label: Wait,
        ready: impl Fn(Thread) -> bool,
    ) -> Result<Thread> {
        wait::until(h, label, self.cfg.timeouts.stop, || match self.thread(id) {
            Ok(v) if !ready(v) => None,
            r => Some(r),
        })
        .await?
    }
    // linux: _stop. Do not inject DMAKILL until a fault has settled.
    async fn quiesce(&self, h: &(impl Hal + ?Sized), id: Option<u8>) -> Result<()> {
        self.debug_idle(h).await?;
        let state = self
            .until_state(h, id, Wait::Stable, |s| s != Thread::FaultCompleting)
            .await?;
        if !matches!(
            state,
            Thread::Stopped | Thread::Killing | Thread::Completing
        ) {
            self.debug(h, wire::kill(id), 0).await?;
        }
        self.until_state(h, id, Wait::Stopped, |s| s == Thread::Stopped)
            .await?;
        h.fence(Fence::DmaRead);
        Ok(())
    }
    fn mask_interrupts(&self, bits: u32, enable: bool) -> Result<()> {
        let prev = full(&self.mmio, r::INTEN)?;
        let next = if enable { prev | bits } else { prev & !bits };
        checked(&self.mmio, r::INTEN, next, bits)
    }
    // With the owning thread stopped, no new transfer can raise the
    // event. Inspect ES rather than masked INTSTATUS. An uncleared
    // event would immediately signal the next program on re-enable.
    fn clear_stopped(&self, bits: u32) -> Result<()> {
        self.mmio.write(r::INTCLR, bits);
        let got = full(&self.mmio, r::ES)?;
        if got & bits != 0 {
            return Err(Fault::Readback {
                offset: r::ES.offset,
                wanted: got & !bits,
                got,
            }
            .into());
        }
        Ok(())
    }
    fn decode(&self) -> Result<Capabilities> {
        let id = AmbaId::identify(&self.mmio)?;
        if !id.matches(r::ID, r::ID_MASK) {
            return Err(Unsupported::Identity.into());
        }
        Capabilities::decode(
            id,
            read(&self.mmio, r::CR0)?,
            read(&self.mmio, r::CRD)?,
            full(&self.mmio, r::CR3)?,
            full(&self.mmio, r::CR4)?,
        )
    }
    fn instruction_address(&self) -> Result<()> {
        if let Some(ext) = &self.extension {
            checked(
                &ext.instruction,
                r::HIGH,
                (self.code.bus_addr().0 >> 32) as u32,
                15,
            )?;
        }
        Ok(())
    }
    async fn initialize(&mut self, h: &(impl Hal + ?Sized), resume: bool) -> Result<()> {
        self.power = self.power.checked_add(1).ok_or(Invalid::Busy)?;
        let caps = self.decode()?;
        if resume && self.caps != Some(caps) {
            return Err(Unsupported::Identity.into());
        }
        self.caps = Some(caps);
        self.channels = self.cfg.channels & caps.channel_mask();
        self.events = self.cfg.events & caps.event_mask();
        self.requests = self.cfg.requests & caps.request_mask();
        if self.channels == 0 || self.events == 0 {
            return Err(Unsupported::Mask.into());
        }
        let slots = usize::from(u8::BITS as u8 - self.channels.leading_zeros() as u8);
        if self.code.len() / self.cfg.slot_bytes < slots {
            return Err(Invalid::Program.into());
        }
        for i in 0..slots {
            if self.channels & (1 << i) != 0
                && self.extension.as_ref().is_some_and(|e| e.data[i].is_none())
            {
                return Err(Invalid::Binding.into());
            }
        }
        self.debug_idle(h).await?;
        if !self.cfg.takeover {
            if self.thread(None)? != Thread::Stopped {
                return Err(Invalid::Busy.into());
            }
            for i in 0..caps.channels() {
                if self.channels & (1 << i) != 0 && self.thread(Some(i))? != Thread::Stopped {
                    return Err(Invalid::Busy.into());
                }
            }
        }
        self.owns = true;
        self.mask_interrupts(self.events, false)?;
        if self.cfg.takeover {
            self.quiesce(h, None).await?;
        }
        for i in 0..caps.channels() {
            if self.channels & (1 << i) != 0 {
                self.quiesce(h, Some(i)).await?;
            }
        }
        self.clear_stopped(self.events)?;
        enter(h, &mut self.state, State::Configured);
        self.instruction_address()?;
        self.debug_idle(h).await
    }
    /// Verify the controller, quiesce its owned channels and program
    /// the common instruction extension before granting any lease.
    pub async fn start(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Reset);
        let r = self.initialize(h, false).await;
        self.finish(h, r, State::Running)
    }
    /// Reserve specific free hardware resources.
    pub fn reserve(&mut self, binding: Binding) -> Result<Token> {
        self.running()?;
        self.caps.ok_or(Invalid::State)?.check(binding)?;
        if self.channels & (1 << binding.channel) == 0
            || self.events & (1 << binding.event) == 0
            || binding
                .request
                .is_some_and(|v| self.requests & (1 << v) == 0)
        {
            return Err(Unsupported::Mask.into());
        }
        if self.slots.iter().flatten().any(|s| {
            let b = s.token.binding;
            b.channel == binding.channel
                || b.event == binding.event
                || (b.request.is_some() && b.request == binding.request)
        }) {
            return Err(Invalid::Busy.into());
        }
        self.generation = self.generation.checked_add(1).ok_or(Invalid::Busy)?;
        let token = Token {
            binding,
            generation: self.generation,
        };
        self.set_phase(token, Phase::Idle, None);
        Ok(token)
    }
    /// Bind a request to the first free owned hardware thread and event.
    /// A memory copy needs no peripheral request.
    pub fn allocate(&mut self, request: Option<u8>) -> Result<Token> {
        self.running()?;
        let mut channels = self.channels;
        let mut events = self.events;
        for s in self.slots.iter().flatten() {
            channels &= !(1 << s.token.binding.channel);
            events &= !s.token.event();
        }
        if channels == 0 || events == 0 {
            return Err(Invalid::Busy.into());
        }
        self.reserve(Binding {
            channel: channels.trailing_zeros() as u8,
            event: events.trailing_zeros() as u8,
            request,
        })
    }
    /// Release an idle lease. Drain queued interrupt snapshots first.
    pub fn release(&mut self, token: Token) -> Result<()> {
        self.running()?;
        if self.phase(token)? != Phase::Idle {
            return Err(Invalid::Busy.into());
        }
        self.slots[token.index()] = None;
        Ok(())
    }
    /// Temporarily lend a reserved channel to a DMA client.
    pub fn channel(&mut self, token: Token) -> Result<Port<'_, M, D>> {
        self.running()?;
        self.slot(token)?;
        Ok(Port {
            controller: self,
            token,
        })
    }
    fn prepare(&mut self, token: Token, t: Transfer<'_>) -> Result<Program> {
        let code = self.code.bus_addr().0;
        let end = code + self.code.len() as u64;
        let alias = |s: Segment| s.addr.0 < end && s.addr.0.saturating_add(u64::from(s.len)) > code;
        let overlaps = match t {
            Transfer::Copy {
                source,
                destination,
            } => alias(source) || alias(Segment::new(destination, source.len)),
            Transfer::Scatter {
                segments,
                peripheral,
                ..
            } => {
                segments.iter().copied().any(alias)
                    || alias(Segment::new(peripheral.addr, u32::from(peripheral.width)))
            }
            Transfer::Cyclic {
                ring, peripheral, ..
            } => {
                alias(ring.buffer)
                    || alias(Segment::new(peripheral.addr, u32::from(peripheral.width)))
            }
        };
        if overlaps {
            return Err(Invalid::Alias.into());
        }
        let encoding = Encoding {
            caps: self.caps.ok_or(Invalid::State)?,
            binding: token.binding,
            quirks: self.cfg.quirks,
            extended: self.extension.is_some(),
        };
        let start = token.index() * self.cfg.slot_bytes;
        let p = encoding.assemble(t, self.cfg.slot_bytes, |pos, bytes| {
            self.code.write_bytes(start + pos, bytes);
        })?;
        self.code.sync_for_device(start, p.bytes);
        Ok(p)
    }
    async fn launch(&self, h: &(impl Hal + ?Sized), token: Token, p: Program) -> Result<()> {
        if let Some(ext) = &self.extension {
            let (read, write) = ext.data[token.index()].as_ref().ok_or(Invalid::Binding)?;
            checked(read, r::HIGH, u32::from(p.read_high), 15)?;
            checked(write, r::HIGH, u32::from(p.write_high), 15)?;
        }
        let addr = self
            .code
            .bus_addr()
            .offset((token.index() * self.cfg.slot_bytes) as u64);
        self.clear_stopped(token.event())?;
        self.mask_interrupts(token.event(), true)?;
        let go = wire::go(
            token.binding.channel,
            self.caps.ok_or(Invalid::State)?.nonsecure(),
        );
        self.debug(h, go, addr.0 as u32).await?;
        self.check_fault(token)
    }
    /// Assemble and publish a finite or cyclic program. A geometry error
    /// leaves the channel idle and its previous bytes intact.
    pub async fn submit(
        &mut self,
        h: &(impl Hal + ?Sized),
        token: Token,
        t: Transfer<'_>,
    ) -> Result<()> {
        self.running()?;
        if self.phase(token)? != Phase::Idle {
            return Err(Invalid::Busy.into());
        }
        if self.thread(Some(token.binding.channel))? != Thread::Stopped {
            return Err(Invalid::Busy.into());
        }
        let issue = self.generation.checked_add(1).ok_or(Invalid::Busy)?;
        let program = self.prepare(token, t)?;
        self.generation = issue;
        self.set_phase(token, Phase::Starting, Some(program));
        let result = self.launch(h, token, program).await;
        self.set_phase(
            token,
            if result.is_ok() {
                Phase::Running
            } else {
                Phase::Failed
            },
            Some(program),
        );
        result
    }
    /// Memory side of the current transfer.
    pub fn position(&self, token: Token) -> Result<BusAddr> {
        self.running()?;
        let s = self.slot(token)?;
        if s.phase != Phase::Running {
            return Err(Invalid::State.into());
        }
        self.check_fault(token)?;
        let p = s.program.ok_or(Invalid::State)?;
        let reg = if p.from_device { r::DA } else { r::SA };
        Ok(p.position(full(&self.mmio, reg.at(token.index(), 0x20))?))
    }
    /// Stop or confirm completion. DMA cannot touch the payload or
    /// instruction slot after success. Safe to retry on failure.
    pub async fn stop_channel(&mut self, h: &(impl Hal + ?Sized), token: Token) -> Result<()> {
        if !matches!(self.state, State::Running | State::Failed | State::Stopping) {
            return Err(Invalid::State.into());
        }
        let s = self.slot(token)?;
        if s.phase == Phase::Idle {
            return Ok(());
        }
        self.set_phase(token, Phase::Stopping, s.program);
        let result = async {
            self.mask_interrupts(token.event(), false)?;
            self.quiesce(h, Some(token.binding.channel)).await?;
            self.clear_stopped(token.event())?;
            self.debug_idle(h).await
        }
        .await;
        if result.is_ok() {
            self.set_phase(token, Phase::Idle, None);
        } else {
            self.set_phase(token, Phase::Failed, s.program);
        }
        result
    }
    /// Enter clock-off retention with idle leases preserved.
    pub fn suspend(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.running()?;
        if self.slots.iter().flatten().any(|s| s.phase != Phase::Idle) {
            return Err(Invalid::Busy.into());
        }
        self.mask_interrupts(self.events, false)?;
        self.owns = false;
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Restore the controller after clocks and power are available.
    pub async fn resume(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Reset);
        let r = self.initialize(h, true).await;
        self.finish(h, r, State::Running)
    }
    async fn shutdown(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.owns {
            self.mask_interrupts(self.events, false)?;
            if self.cfg.takeover {
                self.quiesce(h, None).await?;
            }
            for i in 0..r::CHANNELS {
                if self.channels & (1 << i) != 0 {
                    self.quiesce(h, Some(i as u8)).await?;
                }
            }
            self.clear_stopped(self.events)?;
            self.debug_idle(h).await?;
            self.owns = false;
        }
        self.slots = [None; r::CHANNELS];
        Ok(())
    }
    /// Quiesce all owned hardware threads and invalidate every lease.
    /// The owner may then release power and recover instruction memory.
    pub async fn stop(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        let r = self.shutdown(h).await;
        self.finish(h, r, State::Stopped)
    }
    /// After permanent physical isolation and IRQ drain, discard all
    /// leases without touching an inaccessible register bank.
    pub fn removed(&mut self, h: &(impl Diag + ?Sized)) {
        self.owns = false;
        self.slots = [None; r::CHANNELS];
        enter(h, &mut self.state, State::Stopped);
    }
}

/// Short exclusive borrow of one reserved channel. Dropping the borrow
/// leaves the lease and any running transfer with the controller.
pub struct Port<'a, M, D> {
    controller: &'a mut Controller<M, D>,
    token: Token,
}
impl<M: Mmio, D: DmaBuffer> Channel for Port<'_, M, D> {
    type Error = Error;
    async fn start<H: Hal + ?Sized>(&mut self, h: &H, transfer: Transfer<'_>) -> Result<()> {
        self.controller.submit(h, self.token, transfer).await
    }
    async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.controller.stop_channel(h, self.token).await
    }
    fn position(&self) -> Result<BusAddr> {
        self.controller.position(self.token)
    }
}

// A PL330 Controller can service both directions of one peripheral.
// Channel leases remain with the caller and are not released on halt.
impl<M: Mmio, D: DmaBuffer> dma::Finite for Controller<M, D> {
    type Id = Token;
    type Error = Error;
    fn idle(&self, id: Token) -> Result<bool> {
        self.running()?;
        Ok(self.phase(id)? == Phase::Idle)
    }
    async fn queue<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        id: Token,
        direction: dma::Direction,
        peripheral: dma::Peripheral,
        buffer: Segment,
    ) -> Result<()> {
        self.submit(
            h,
            id,
            Transfer::Scatter {
                direction,
                peripheral,
                segments: &[buffer],
            },
        )
        .await
    }
    fn poll(&mut self, h: &(impl hw::Barrier + Diag + ?Sized), id: Token) -> Result<bool> {
        Ok(self.poll_event(h, id)?.is_some())
    }
    async fn halt<H: Hal + ?Sized>(&mut self, h: &H, id: Token) -> Result<()> {
        self.stop_channel(h, id).await
    }
}
