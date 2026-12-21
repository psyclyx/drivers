//! Preflight caller-provided launch and abort writes before changing
//! mappings. linux: lwis_io_entry.c, lwis_transaction.c.
use super::{Capture, State, Status, raw10::Writer, status::Abort};
use crate::{Entry, Invalid, Result};
use hw::{Barrier, Clock, Diag, DmaBuffer, Mmio};

impl<M: Mmio, D: DmaBuffer, const P: usize, const N: usize> Capture<'_, M, D, P, N> {
    /// Scratch entries to reserve before a trigger. One pair per
    /// channel in registration order, low word first. Pointers with
    /// no upper word leave `Entry::Ignore` in the second position.
    #[must_use]
    pub const fn prefix(&self) -> usize {
        2 * P
    }

    /// Program all addresses, then execute a trusted one-shot trigger.
    /// Supply scratch in the first [Self::prefix] entries followed by a
    /// nonempty program of dword writes, masked updates and assertions.
    /// The scratch is overwritten even on a preflight failure.
    ///
    /// The trigger must arm exactly the enrolled paths for one frame
    /// each. It must agree with the configured formats and extents, and
    /// leave enough time to enable any external source. A failure after
    /// publication holds every mapping for abort or [Self::after_reset].
    #[inline]
    pub fn submit(
        &mut self,
        h: &(impl Clock + Barrier + Diag + ?Sized),
        program: &mut [Entry<'_>],
    ) -> Result<()> {
        self.session.expect(State::Ready)?;
        let (slots, _) = program
            .split_at_mut_checked(self.prefix())
            .ok_or(Invalid::Storage)?;
        for (dest, c) in slots.as_chunks_mut::<2>().0.iter_mut().zip(&self.channels) {
            dest.copy_from_slice(&c.pointer.entries(c.span)?);
        }
        self.publish(h, program, self.prefix(), Writer::External)
    }

    pub(super) fn publish(
        &mut self,
        h: &(impl Clock + Barrier + Diag + ?Sized),
        program: &[Entry<'_>],
        prefix: usize,
        writer: Writer,
    ) -> Result<()> {
        self.session
            .begin(h, State::Active, program, prefix, |reg| {
                self.channels.iter().any(|c| c.pointer.contains(reg))
            })?;
        self.writer = writer;
        self.full = false;
        for c in &mut self.channels {
            c.status = Status::default();
            if let Err(e) = c.buffer.publish(h, c.span.offset(), c.span.bytes()) {
                return Err(self.session.fail(h, e));
            }
        }
        self.session.launch(h, program)
    }

    /// Begin an abort after any pending submission. Stop the producer,
    /// drain its IRQ handler and provide one program requesting an abort
    /// on *all* enrolled paths. Collect a fresh pair of controller and
    /// DMA acknowledgements per path with [Self::poll] or [Self::finish].
    /// When the hardware cannot acknowledge, keep all spans mapped
    /// through a physical reset and use [Self::after_reset].
    pub fn abort(
        &mut self,
        h: &(impl Clock + Barrier + Diag + ?Sized),
        program: &[Entry<'_>],
    ) -> Result<()> {
        if !self.pending() || !matches!(self.session.state, State::Active | State::Failed) {
            return Err(Invalid::State.into());
        }
        self.session.begin(h, State::Aborting, program, 0, |reg| {
            self.channels.iter().any(|c| c.pointer.contains(reg))
        })?;
        for c in &mut self.channels {
            c.status.events.abort = Abort::NONE;
            c.status.overflow.abort = Abort::NONE;
        }
        self.session.launch(h, program)
    }
}
