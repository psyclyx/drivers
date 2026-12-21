//! Control path and software generation ownership.
use super::{Frame, MAX, Role, Slot, Stage, State, Status, status::Report};
use crate::{
    Bank, Controller, Entry, Invalid, Progress, Response, Result, State as Bus, Width,
    zuma::transfer::{Family, Session},
};
use hw::{Barrier, Clock, Diag, DmaBuffer, Hal, Mmio};

/// An exclusive LWIS owner and `P` independently addressed ranges.
/// `N` is the number of register windows, including PDMA when present.
pub struct Processor<'a, M, D, const P: usize, const N: usize = 1> {
    pub(super) session: Session<'a, M, N>,
    pub(super) stage: Stage,
    pub(super) report: Report,
    slots: [Slot<D>; P],
    packet: Option<usize>,
}

impl<'a, M: Mmio, D: DmaBuffer, const P: usize, const N: usize> Processor<'a, M, D, P, N> {
    /// Match the complete interrupt map and validate all direct and
    /// indirect bindings. Takes no hardware action.
    pub fn new(io: Controller<'a, M, N>, stage: Stage, slots: [Slot<D>; P]) -> Result<Self> {
        let mut banks = [Bank::EMPTY; MAX];
        let expected: &[Bank<'static>] = stage.banks(&mut banks)?;
        if io.config().banks != expected {
            return Err(Invalid::Pipeline.into());
        }
        for b in io.config().banks {
            let block = b.registers.ok_or(Invalid::Pipeline)?.source.block;
            if crate::regs::block(&io.blocks, block)?.width() != Width::W32 {
                return Err(Invalid::Width.into());
            }
        }
        let mut commands = slots
            .iter()
            .enumerate()
            .filter(|(_, s)| s.role == Role::Command);
        let packet = commands.next().map(|(i, _)| i);
        if packet.is_some() != stage.command() || commands.next().is_some() {
            return Err(Invalid::Packet.into());
        }
        let len = packet.map_or(0, |i| slots[i].span.bytes());
        for (i, slot) in slots.iter().enumerate() {
            slot.validate(&io, len)?;
            if slot.buffer.active().is_some() || slots[..i].iter().any(|s| s.overlaps(slot)) {
                return Err(Invalid::Ownership.into());
            }
        }
        let family = match stage {
            Stage::Bayer { front, .. } => Family::Bayer(front.context),
            Stage::Phase(front) => Family::Phase(front.context),
            Stage::Gse { .. } => Family::Gse,
            Stage::Align { .. } => Family::Align,
            Stage::Merge { .. } => Family::Merge,
        };
        Ok(Self {
            session: Session::new(io, family)?,
            stage,
            report: Report::default(),
            slots,
            packet,
        })
    }

    /// Immutable hardware and completion selection.
    #[must_use]
    pub const fn stage(&self) -> Stage {
        self.stage
    }
    /// Current processing phase.
    #[must_use]
    pub const fn state(&self) -> State {
        self.session.state
    }
    /// Lifecycle of the nested LWIS owner.
    #[must_use]
    pub const fn bus_state(&self) -> Bus {
        self.session.io.state()
    }
    /// True while hardware owns any enrolled range.
    #[must_use]
    pub fn pending(&self) -> bool {
        self.slots.iter().any(|s| s.buffer.active().is_some())
    }
    /// The current readable frame, if any.
    #[must_use]
    pub const fn completed(&self) -> Option<Frame> {
        self.session.completed
    }
    /// Inspect a binding by enrollment index.
    #[must_use]
    pub fn slot(&self, index: usize) -> Option<&Slot<D>> {
        self.slots.get(index)
    }
    /// Sticky status from this operation in [Stage::banks] order.
    #[must_use]
    pub fn status(&self, index: usize) -> Option<Status> {
        (index < self.stage.count()).then(|| self.report.bank(index))
    }
    /// Bit mask of banks with completion requirements still outstanding.
    #[must_use]
    pub fn waiting(&self) -> u32 {
        self.report.waiting()
    }

    /// Claim and drain the selected sources with all producers stopped.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.session.start(h)?;
        self.report = Report::default();
        Ok(())
    }
    /// Execute a trusted setup while idle. The program must leave DMA
    /// disabled and must not acknowledge or change interrupt ownership.
    pub fn configure(
        &mut self,
        h: &(impl Hal + ?Sized),
        entries: &[Entry<'_>],
        out: &mut Response<'_>,
    ) -> impl core::future::Future<Output = Result<Progress>> {
        self.session.configure(h, entries, out)
    }
    /// Reconcile the completed prefix after cancelling [Self::configure].
    pub fn cancel_setup(&mut self, h: &(impl Diag + Barrier + ?Sized)) -> Result<Progress> {
        self.session.cancel_setup(h)
    }

    /// Write an input range relative to its bound start. Supply the
    /// entire command packet separately at [Self::submit].
    pub fn input(
        &mut self,
        h: &(impl Barrier + ?Sized),
        index: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<()> {
        self.session.expect(State::Ready)?;
        let s = self.slots.get_mut(index).ok_or(Invalid::Buffer(index))?;
        if s.role != Role::Input {
            return Err(Invalid::Ownership.into());
        }
        s.buffer
            .write(h, s.span.position(offset, data.len())?, data)
    }
    /// Read the named output of one matching completed frame.
    pub fn read(
        &self,
        h: &(impl Barrier + ?Sized),
        frame: Frame,
        index: usize,
        offset: usize,
        out: &mut [u8],
    ) -> Result<()> {
        self.session.expect(State::Ready)?;
        if self.completed() != Some(frame) {
            return Err(Invalid::Lease.into());
        }
        let s = self.slot(index).ok_or(Invalid::Buffer(index))?;
        if s.role != Role::Output {
            return Err(Invalid::Ownership.into());
        }
        s.buffer.read(h, s.span.position(offset, out.len())?, out)
    }
    /// Replace one idle range without changing the binding or direction.
    /// Invalidates the previous readable frame. The caller may then use
    /// the displaced range in another pipeline without a CPU frame copy.
    pub fn exchange(&mut self, index: usize, replacement: &mut Slot<D>) -> Result<()> {
        self.session.expect(State::Ready)?;
        let current = self.slot(index).ok_or(Invalid::Buffer(index))?;
        if current.role != replacement.role
            || current.binding != replacement.binding
            || replacement.buffer.active().is_some()
        {
            return Err(Invalid::Ownership.into());
        }
        let len = if self.packet == Some(index) {
            replacement.span.bytes()
        } else {
            self.packet_bytes()
        };
        replacement.validate(&self.session.io, len)?;
        for (i, s) in self.slots.iter().enumerate() {
            if i != index {
                if replacement.overlaps(s) {
                    return Err(Invalid::Ownership.into());
                }
                if self.packet == Some(index) {
                    s.validate(&self.session.io, len)?;
                }
            }
        }
        core::mem::swap(&mut self.slots[index], replacement);
        self.session.completed = None;
        Ok(())
    }

    /// Scratch entries to reserve in the list, before the trusted trigger.
    /// Each enrollment uses two entries, including ignored placeholders
    /// for indirect and narrow bindings.
    #[must_use]
    pub const fn prefix(&self) -> usize {
        P * 2
    }
    /// Required mutable packet length. Zero for direct-only operation.
    #[must_use]
    pub fn packet_bytes(&self) -> usize {
        self.packet.map_or(0, |i| self.slots[i].span.bytes())
    }

    /// Patch the packet and direct pointer entries, publish each range
    /// and launch a one-shot frame. Both scratch areas may be overwritten
    /// during validation. No register or mapped byte is written until all
    /// checks succeed. The trigger must use only dword writes, masked
    /// updates or assertions and must start exactly the configured paths.
    /// A failure after activation requires abort or reset.
    #[inline]
    pub fn submit(
        &mut self,
        h: &(impl Clock + Barrier + Diag + ?Sized),
        program: &mut [Entry<'_>],
        packet: &mut [u8],
    ) -> Result<()> {
        self.session.expect(State::Ready)?;
        if packet.len() != self.packet_bytes() {
            return Err(Invalid::Packet.into());
        }
        let prefix = self.prefix();
        let entries = program.get_mut(..prefix).ok_or(Invalid::Storage)?;
        for (dest, slot) in entries.as_chunks_mut::<2>().0.iter_mut().zip(&self.slots) {
            slot.prepare(dest, packet)?;
        }
        self.session.begin(h, State::Active, program, prefix, |r| {
            self.slots.iter().any(|s| s.binding.contains(r))
        })?;
        self.report = Report::new(self.stage, false);
        for slot in &mut self.slots {
            let span = slot.span;
            let result = if slot.role == Role::Command {
                slot.buffer.publish_bytes(h, span.offset(), packet)
            } else {
                slot.buffer.publish(h, span.offset(), span.bytes())
            };
            if let Err(e) = result {
                return Err(self.session.fail(h, e));
            }
        }
        self.session.launch(h, program)
    }

    /// Begin a fresh abort on FE or GSE, after the producer and old
    /// interrupt handler have stopped. FE requires both DMA completion
    /// and abort done. GSE requires input flush and software reset. For
    /// either path, also flush and reset any enrolled PDMA context.
    /// Keep the mappings until completion or an external hardware reset.
    pub fn abort(
        &mut self,
        h: &(impl Clock + Barrier + Diag + ?Sized),
        trigger: &[Entry<'_>],
    ) -> Result<()> {
        if !self.stage.can_abort() {
            return Err(Invalid::Pipeline.into());
        }
        if self.state() != State::Active && !(self.state() == State::Failed && self.pending()) {
            return Err(Invalid::State.into());
        }
        self.session.begin(h, State::Aborting, trigger, 0, |r| {
            self.slots.iter().any(|s| s.binding.contains(r))
        })?;
        self.report = Report::new(self.stage, true);
        self.session.launch(h, trigger)
    }

    pub(super) fn release(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        for slot in &mut self.slots {
            if slot.buffer.active().is_some() {
                slot.buffer.complete(h)?;
            }
        }
        Ok(())
    }
    /// Disable delivery after draining the IRQ owner and external paths.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.session.stop(h)
    }
    /// **Only after external hardware quiescence**. Invalidate all
    /// outputs and retire leases without interpreting pending flags.
    pub fn after_reset(&mut self, h: &(impl Diag + Barrier + ?Sized)) -> Result<()> {
        self.release(h)?;
        self.session.after_reset(h)
    }
    /// Recover all mappings in enrollment order. First stop the hardware
    /// or revoke its access to every mapping, including after removal.
    pub fn into_buffers(self) -> [D; P] {
        self.slots.map(|s| s.buffer.into_buffers())
    }
}
