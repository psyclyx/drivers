//! Queue setup, descriptors and interrupt entry.
//! linux: `dhd_msgbuf.c` dhd_prot_init, dhd_prot_ring_write_complete,
//! __dhd_prot_upd_read_idx, `dhd_pcie.c` dhd_bus_hostready,
//! dhdpcie_bus_ringbell_fast and dhdpcie_bus_intr_init.
use crate::{
    AggregateLimits, Aggregation, Arena, Controller, Depths, Error, Fault, Features, Invalid,
    Result, Shared, State, TxTags, Wake,
    ctrl::read,
    regs as r,
    wire::{
        ipc::addressable,
        message::{self, Command, Cursor, Submission},
        post::Extra,
    },
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, PciConfig, Sleep, lifecycle::enter};

mod complete;
mod power;
mod recovery;
pub mod station;
mod submit;
pub use complete::{Completion, Poll, Ring};
pub use power::{Mailbox, Power};
pub use submit::{Buffer, Flow, FlowState, Packet, Slot};

/// One acknowledged interrupt. Poll all three completion rings and
/// service the mailbox when set.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq(pub u16, u64);

/// Fixed BAR0 registers for the interrupt handler. Mask and synchronize
/// the physical interrupt before entering a state without MMIO access.
#[derive(Clone)]
pub struct IrqHandle<M> {
    bar: M,
    epoch: u64,
}
impl<M: Mmio> IrqHandle<M> {
    /// Snapshot and acknowledge enabled device-to-host doorbells.
    pub fn take_irq(&self) -> Result<Irq> {
        let status = read(&self.bar, r::MAILBOX_INT)?;
        let pending = status & read(&self.bar, r::MAILBOX_MASK)? & 0xffff;
        if pending != 0 {
            self.bar.write(r::MAILBOX_INT, pending);
            // Drain the posted W1C. A new indication remains latched.
            read(&self.bar, r::MAILBOX_INT)?;
        }
        Ok(Irq(pending as u16, self.epoch))
    }
}
impl<M: Mmio> Controller<M> {
    /// Clone only the BAR0 mapping for the interrupt handler. Use a
    /// fresh handle after [`Self::prepare`]. Stop the previous handler
    /// before resetting the device or gating the link.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            bar: self.bar.clone(),
            epoch: self.epoch,
        }
    }
    /// Inspect the shared structure published by firmware. Use
    /// [`Arena::new`] before allocating descriptor memory.
    pub fn shared(&self) -> Result<Shared> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        Shared::parse(self.window(), self.pointer, |addr| {
            let value = self.tcm.read32((addr - self.window()) as usize);
            if value == u32::MAX {
                self.presence()?;
            }
            Ok(value)
        })
    }
    /// Read the work-item aggregation limits while firmware is
    /// waiting for host configuration. IPC7 offers no aggregation.
    pub fn aggregate_offer(&self) -> Result<AggregateLimits> {
        self.aggregation(&self.shared()?)
    }
    fn aggregation(&self, shared: &Shared) -> Result<AggregateLimits> {
        if shared.version < 9 {
            return Ok(AggregateLimits::NONE);
        }
        let off = (shared.aggregate_address(self.window())? - self.window()) as usize;
        let flags = self.tcm.read32(off).to_le_bytes()[0];
        let [tx, rx, ..] = self.tcm.read32(off + 4).to_le_bytes();
        self.presence()?;
        Ok(AggregateLimits::advertised(
            shared.features(),
            flags,
            tx,
            rx,
        ))
    }
    fn publish_aggregation(&self, setup: &Setup) -> Result<()> {
        let modes = setup.limits.modes();
        if modes.is_empty() {
            return Ok(());
        }
        // linux: dhd_set_host_cap_rev9. Leave the firmware-owned
        // bytes and unsupported TXPOST limits untouched.
        let address = setup.shared.aggregate_address(self.window())?;
        let off = (address - self.window()) as usize;
        let max = if modes.contains(Aggregation::POST) {
            2
        } else {
            0
        };
        self.tcm.write8(off + 3, max);
        self.tcm.write8(off + 1, modes.0);
        let [_, accepted, _, rxpost] = self.tcm.read32(off).to_le_bytes();
        if (accepted, rxpost) != (modes.0, max) {
            self.presence()?;
            return Err(Fault::Shared { address }.into());
        }
        Ok(())
    }
    fn put16(&self, address: u32, value: u16) {
        self.tcm.write16((address - self.window()) as usize, value);
    }
    fn put32(&self, address: u32, value: u32) {
        self.tcm.write32((address - self.window()) as usize, value);
    }
    fn put64(&self, address: u32, value: u64) {
        self.put32(address, value as u32);
        self.put32(address + 4, (value >> 32) as u32);
    }
    fn signal(&self, h: &(impl Barrier + ?Sized), direct: bool, value: u32) {
        h.fence(Fence::DmaWrite);
        self.bar.write(
            if direct {
                r::DAR_H2D0_DOORBELL0
            } else {
                r::H2D0_DOORBELL0
            },
            value,
        );
    }
    fn ready(&self, h: &(impl Barrier + ?Sized)) {
        h.fence(Fence::DmaWrite);
        self.bar.write(r::H2D0_DOORBELL1, 0x1234_5678);
    }
    fn publish(
        &self,
        h: &(impl Barrier + ?Sized),
        setup: &Setup,
        base: u64,
        cap: u32,
    ) -> Result<()> {
        let shared = &setup.shared;
        let arena = &setup.arena;
        let dma = shared.features.contains(Features::DMA_INDEX);
        h.fence(Fence::DmaWrite);
        self.put64(shared.address + 56, base);
        self.put32(shared.address + 52, 8);
        if let Some(offset) = arena.trap_offset() {
            self.put64(shared.address + 88, base + offset as u64);
        }
        if dma {
            for (i, offset) in arena.index.iter().enumerate() {
                self.put64(shared.info + 20 + 8 * i as u32, base + *offset as u64);
            }
        }
        for i in 0..5u16 {
            let (offset, depth, size) = arena.ring(i).ok_or(Invalid::Config)?;
            let addr = shared.rings + u32::from(i) * 16;
            self.put64(addr + 8, base + offset as u64);
            self.put16(addr + 4, depth);
            self.put16(addr + 6, size as u16);
            self.put16(setup.tcm_index(i, true), 0);
            self.put16(setup.tcm_index(i, false), 0);
        }
        if !shared.extensions().is_empty() {
            self.put32(shared.address + 116, arena.tags().0);
        }
        self.publish_aggregation(setup)?;
        self.put32(shared.address + 84, cap);
        self.presence()?;
        self.mailbox_mask(u16::MAX)?;
        if shared.features.contains(Features::READY) {
            self.ready(h);
        }
        self.presence()
    }
}

struct Setup {
    shared: Shared,
    arena: Arena,
    wake: Wake,
    limits: AggregateLimits,
    host_cap: u32,
}
impl Setup {
    // The index vectors are H2D write, H2D read, D2H write and
    // D2H read in that order. Flow ring 5 is submission index 2.
    fn index(&self, ring: u16, write: bool) -> (usize, usize) {
        let (array, i) = match ring {
            0 | 1 => (0, ring),
            2..=4 => (2, ring - 2),
            _ => (0, ring - 3),
        };
        (
            array + usize::from(!write),
            usize::from(i) * self.shared.stride(),
        )
    }
    fn tcm_index(&self, ring: u16, write: bool) -> u32 {
        let (i, offset) = self.index(ring, write);
        self.shared.index[i] + offset as u32
    }
    fn host_index(&self, ring: u16, write: bool) -> usize {
        let (i, offset) = self.index(ring, write);
        self.arena.index[i] + offset
    }
}

#[derive(Clone, Copy)]
struct Ioctl {
    command: Command,
    transaction: u16,
    acknowledged: bool,
}

/// Live queue owner. The caller supplies flow records and packet slots
/// so stack and static-memory budgets are independent of queue depths.
pub struct Device<'a, M, B> {
    ctrl: Controller<M>,
    dma: B,
    setup: Option<Setup>,
    common: [Cursor; 5],
    batches: [Option<complete::Pending>; 2],
    flows: &'a mut [Flow],
    slots: &'a mut [Slot],
    next: usize,
    counts: [u16; 3],
    transaction: u16,
    ioctl: Option<Ioctl>,
    power: Power,
    pending: u16,
    art: Option<(wondertap::Binding, wondertap::Profile)>,
    art_busy: bool,
    direct: station::p2p::Lease,
    ranging: Option<u16>,
    offloads: crate::Offloads,
}

impl<'a, M: Mmio, B: DmaBuffer> Device<'a, M, B> {
    /// Combine the booted controller and queue storage. No I/O.
    pub fn new(ctrl: Controller<M>, dma: B, flows: &'a mut [Flow], slots: &'a mut [Slot]) -> Self {
        Self {
            ctrl,
            dma,
            setup: None,
            common: [Cursor::FIRST; 5],
            batches: [None; 2],
            flows,
            slots,
            next: 0,
            counts: [0; 3],
            transaction: 0,
            ioctl: None,
            power: Power::Active,
            pending: 0,
            art: None,
            art_busy: false,
            direct: station::p2p::Lease::Idle,
            ranging: None,
            offloads: crate::Offloads::default(),
        }
    }
    /// Controller state, identity and interrupt binding.
    pub const fn controller(&self) -> &Controller<M> {
        &self.ctrl
    }
    /// Firmware-reported offloads for this boot. Empty before discovery.
    pub const fn offloads(&self) -> crate::Offloads {
        self.offloads
    }
    /// Record a successful `cap` query. Use after manually draining
    /// [`station::Session::discover_offloads`] or issuing the iovar
    /// directly. A malformed reply preserves the previous settings.
    pub fn record_offloads(&mut self, reply: &[u8]) -> Result<crate::Offloads> {
        self.active()?;
        self.offloads = crate::Offloads::parse(reply)?;
        Ok(self.offloads)
    }
    /// DMA offsets and ring sizes after configuration.
    pub fn arena(&self) -> Option<&Arena> {
        self.setup.as_ref().map(|s| &s.arena)
    }
    /// Negotiated firmware limits after configuration.
    pub fn shared(&self) -> Option<&Shared> {
        self.setup.as_ref().map(|s| &s.shared)
    }
    /// Active aggregated work-item formats and limits.
    pub fn aggregation(&self) -> AggregateLimits {
        self.setup
            .as_ref()
            .map_or(AggregateLimits::NONE, |s| s.limits)
    }
    /// Accumulate the top half's events. Polling also works without
    /// interrupts. Snapshots may be coalesced. Discard notifications
    /// from an earlier boot. Service retained hints only after resume.
    pub fn on_irq(&mut self, irq: Irq) {
        if self.ctrl.epoch == irq.1
            && matches!(
                self.ctrl.state,
                State::Running | State::Suspending | State::Suspended | State::Resuming
            )
        {
            self.pending |= irq.0;
        }
    }
    /// Return and clear outstanding doorbell hints.
    pub fn take_pending(&mut self) -> Irq {
        Irq(core::mem::take(&mut self.pending), self.ctrl.epoch)
    }
    /// Check the DMA mapping, initialize all common rings, advertise
    /// host capabilities, unmask interrupts and signal host ready.
    /// Invalid layout requests leave the device available for retry.
    pub fn start(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        depths: Depths,
        wake: Wake,
    ) -> Result<()> {
        self.start_extended(h, depths, wake, TxTags::NONE)
    }
    /// Start using the selected TXPOST extensions. See
    /// [`Shared::extensions`] and [`Arena::with_tags`].
    pub fn start_extended(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        depths: Depths,
        wake: Wake,
        tags: TxTags,
    ) -> Result<()> {
        self.start_aggregated(h, depths, wake, tags, Aggregation::NONE)
    }
    /// Start with an explicit subset of [Controller::aggregate_offer].
    /// Unsupported settings fail before any DMA publication. Aggregates
    /// retain the normal descriptor stride. Drain [Self::poll] until
    /// empty, since one entry may own several pending packet cookies.
    pub fn start_aggregated(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        depths: Depths,
        wake: Wake,
        tags: TxTags,
        modes: Aggregation,
    ) -> Result<()> {
        let shared = self.ctrl.shared()?;
        let limits = if modes.is_empty() {
            AggregateLimits::NONE
        } else {
            self.ctrl.aggregation(&shared)?.select(modes, depths)?
        };
        let mut cap = shared.host_cap_with_tags(wake, tags)?;
        let mut arena = Arena::with_tags(&shared, depths, self.flows.len(), tags)?;
        if self.slots.is_empty() || self.slots.len() >= 0xfff0 {
            return Err(Invalid::Token.into());
        }
        let base = self.dma.bus_addr();
        if !base.is_aligned(Arena::ALIGN)
            || self.dma.len() < arena.bytes()
            || !addressable(base.0, arena.bytes(), self.ctrl.cfg.dma_bits)
        {
            return Err(Invalid::Dma.into());
        }
        arena.bind(base.0, &mut cap);
        self.ctrl.shared_ready()?;
        enter(h, &mut self.ctrl.state, State::Configuring);
        self.slots.fill(Slot::EMPTY);
        self.flows.fill(Flow::EMPTY);
        self.dma.zero(0, arena.bytes());
        self.dma.sync_for_device(0, arena.bytes());
        let setup = Setup {
            shared,
            arena,
            wake,
            limits,
            host_cap: cap,
        };
        let result = self.ctrl.publish(h, &setup, base.0, cap);
        self.setup = Some(setup);
        enter(
            h,
            &mut self.ctrl.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    /// Halt and release PCI resources. Keep the DMA arena and all
    /// outstanding payloads mapped until this succeeds and external
    /// PCI transactions have drained.
    pub async fn stop(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &impl PciConfig,
    ) -> Result<()> {
        self.ctrl.stop(h, p).await?;
        self.pending = 0;
        Ok(())
    }
    /// Forget inaccessible hardware after external isolation.
    pub fn release_removed(&mut self, h: &(impl Diag + ?Sized)) {
        self.ctrl.release_removed(h);
        self.pending = 0;
    }
    /// Recover mappings after shutdown. Outstanding packets are
    /// retained in the caller's slot storage for cancellation.
    pub fn into_buffers(self) -> (Controller<M>, B) {
        (self.ctrl, self.dma)
    }

    fn layout(&self) -> Result<&Setup> {
        self.setup.as_ref().ok_or_else(|| Invalid::State.into())
    }
    fn poll_ready(&self) -> Result<()> {
        if !matches!(self.ctrl.state, State::Running | State::Suspending) {
            return Err(Invalid::State.into());
        }
        match self.power {
            Power::Active | Power::Released | Power::Requested => Ok(()),
            Power::Waking if self.layout()?.wake == Wake::InBand => Ok(()),
            Power::Halted => Err(Fault::Halt.into()),
            Power::Asleep | Power::D3 | Power::Waking => Err(Invalid::State.into()),
        }
    }
    fn active(&self) -> Result<&Setup> {
        if self.ctrl.state != State::Running || !self.power.allows_data() {
            return Err(Invalid::State.into());
        }
        self.layout()
    }
    fn device_index(
        &self,
        h: &(impl Barrier + ?Sized),
        ring: u16,
        producer: bool,
        depth: u16,
    ) -> Result<u16> {
        let s = self.layout()?;
        let index = if s.shared.features.contains(Features::DMA_INDEX) {
            let at = s.host_index(ring, producer);
            self.dma.sync_for_cpu(at, 2);
            self.dma.read_u16_le(at)
        } else {
            let addr = s.tcm_index(ring, producer);
            self.ctrl.tcm.read16((addr - self.ctrl.window()) as usize)
        };
        h.fence(Fence::DmaRead);
        if index == u16::MAX && !s.shared.features.contains(Features::DMA_INDEX) {
            return Err(Error::Gone);
        }
        if index >= depth {
            return Err(Fault::Index { ring, index }.into());
        }
        Ok(index)
    }
    // All fallible checks and packet ownership changes precede index
    // publication. The doorbell has no synchronous acknowledgement.
    fn publish(
        &mut self,
        h: &(impl Barrier + ?Sized),
        ring: u16,
        write: bool,
        index: u16,
    ) -> Result<()> {
        let s = self.setup.as_ref().ok_or(Invalid::State)?;
        h.fence(Fence::DmaWrite);
        let dma = s.shared.features.contains(Features::DMA_INDEX);
        if dma {
            let at = s.host_index(ring, write);
            self.dma.write_u16_le(at, index);
            self.dma.sync_for_device(at, 2);
        } else {
            self.ctrl.put16(s.tcm_index(ring, write), index);
        }
        if write || dma {
            self.ctrl.signal(
                h,
                s.shared.features.contains(Features::DAR),
                message::doorbell(ring, index, write),
            );
        }
        Ok(())
    }
    fn cursor(&mut self, ring: u16) -> Result<&mut Cursor> {
        if ring < 5 {
            return Ok(&mut self.common[usize::from(ring)]);
        }
        let flow = self
            .flows
            .get_mut(usize::from(ring - 5))
            .ok_or(Invalid::Flow)?;
        Ok(&mut flow.cursor)
    }
    fn submit(&mut self, h: &(impl Barrier + ?Sized), ring: u16, msg: Submission) -> Result<()> {
        self.submit_extra(h, ring, msg, &Extra::EMPTY)
    }
    fn submit_extra(
        &mut self,
        h: &(impl Barrier + ?Sized),
        ring: u16,
        mut msg: Submission,
        extra: &Extra,
    ) -> Result<()> {
        self.check_trap(h)?;
        let (base, depth, len) = self.layout()?.arena.ring(ring).ok_or(Invalid::Flow)?;
        let cursor = *self.cursor(ring)?;
        let next = cursor.next(depth);
        if self.device_index(h, ring, false, depth)? == next.index {
            return Err(Invalid::Full.into());
        }
        let at = base + usize::from(cursor.index) * len;
        msg.position(cursor);
        let head = len.min(msg.0.len());
        self.dma.write_bytes(at, &msg.0[..head]);
        if len > head {
            self.dma.write_bytes(at + head, &extra.0[..len - head]);
        }
        self.dma.sync_for_device(at, len);
        *self.cursor(ring)? = next;
        self.publish(h, ring, true, next.index)
    }
}
