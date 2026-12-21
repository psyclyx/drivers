//! One owner for the complete interrupt tree and a set of one-shot
//! capture/replay mappings. A frame keeps its mappings across timeout,
//! errors and cancellation until DMA retirement or an explicit reset.
use super::{Channel, Layout, Port, raw10::Writer};
use crate::{Controller, Entry, Invalid, Progress, Response, Result, State as Bus};
use hw::{Barrier, Diag, DmaBuffer, Hal, Mmio};

use super::{Frame, State};
use crate::zuma::transfer::{Family, Session};

/// Dedicated LWIS controller with `P` channels and `N` MMIO blocks.
/// `Layout::banks` must own the full bank table starting at index zero.
pub struct Capture<'a, M, D, const P: usize, const N: usize = 1> {
    pub(super) session: Session<'a, M, N>,
    pub(super) layout: Layout,
    pub(super) channels: [Channel<D>; P],
    pub(super) full: bool,
    pub(super) writer: Writer,
}

impl<'a, M: Mmio, D: DmaBuffer, const P: usize, const N: usize> Capture<'a, M, D, P, N> {
    /// Verify the dedicated tree and unique, nonoverlapping resources.
    /// The controller must still be at its initial attach boundary.
    pub fn new(
        io: Controller<'a, M, N>,
        layout: Layout,
        channels: [Channel<D>; P],
    ) -> Result<Self> {
        let banks = io.config().banks;
        if banks.len() != layout.count() || layout.mask().count_ones() as usize != P {
            return Err(Invalid::Paths.into());
        }
        if crate::regs::block(&io.blocks, layout.block)?.width() != crate::Width::W32 {
            return Err(Invalid::Width.into());
        }
        layout.walk(0, |i, bank| {
            if banks[i] == bank {
                Ok(())
            } else {
                Err(Invalid::Bank(i).into())
            }
        })?;
        for (i, channel) in channels.iter().enumerate() {
            channel.validate(&io)?;
            if layout.mask() & channel.port.bit() == 0
                || channels[..i].iter().any(|c| channel.conflicts(c))
            {
                return Err(Invalid::Paths.into());
            }
        }
        Ok(Self {
            session: Session::new(io, Family::Capture(layout.mask()))?,
            layout,
            channels,
            full: false,
            writer: Writer::External,
        })
    }
    /// Current capture phase.
    #[must_use]
    pub const fn state(&self) -> State {
        self.session.state
    }
    /// Lifecycle of the nested LWIS owner.
    #[must_use]
    pub const fn bus_state(&self) -> Bus {
        self.session.io.state()
    }
    /// True until all acquired spans are explicitly released.
    #[must_use]
    pub fn pending(&self) -> bool {
        self.channels.iter().any(|c| c.buffer.active().is_some())
    }
    /// Sticky shared EBUF exhaustion indication for this submission.
    #[must_use]
    pub const fn full(&self) -> bool {
        self.full
    }
    /// Inspect a channel and its accumulated events.
    #[must_use]
    pub fn channel(&self, port: Port) -> Option<&Channel<D>> {
        self.channels.iter().find(|c| c.port == port)
    }
    /// Software generation of the current readable frame, if any.
    #[must_use]
    pub const fn completed(&self) -> Option<Frame> {
        self.session.completed
    }

    /// Clear stale status and enable the selected leaves and summary
    /// bits. Keep external producers stopped through configuration.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.session.start(h)
    }
    /// Execute an authorized setup program while no buffer is published.
    /// The program must leave the paths quiescent. Put all DMA triggers
    /// in [Self::submit]. On cancellation, reconcile with [Self::cancel_setup].
    pub async fn configure(
        &mut self,
        h: &(impl Hal + ?Sized),
        entries: &[Entry<'_>],
        out: &mut Response<'_>,
    ) -> Result<Progress> {
        self.session.expect(State::Ready)?;
        self.writer = Writer::External;
        self.session.configure(h, entries, out).await
    }
    /// Abandon the software continuation after cancelling [Self::configure].
    /// Check the returned prefix before reconfiguring any partially
    /// programmed hardware.
    pub fn cancel_setup(&mut self, h: &(impl Diag + Barrier + ?Sized)) -> Result<Progress> {
        self.session.cancel_setup(h)
    }

    /// Fill a replay channel. The displacement is relative to the first
    /// byte of its configured surface.
    pub fn input(
        &mut self,
        h: &(impl Barrier + ?Sized),
        port: Port,
        offset: usize,
        data: &[u8],
    ) -> Result<()> {
        self.session.expect(State::Ready)?;
        let c = self
            .channels
            .iter_mut()
            .find(|c| c.port == port && port.reads())
            .ok_or(Invalid::Paths)?;
        c.buffer
            .write(h, c.span.position(offset, data.len())?, data)
    }
    /// Read a completed output. The displacement is surface-relative.
    /// A new submission, swap, stop or reset invalidates the frame.
    pub fn read(
        &self,
        h: &(impl Barrier + ?Sized),
        frame: Frame,
        port: Port,
        offset: usize,
        out: &mut [u8],
    ) -> Result<()> {
        self.session.expect(State::Ready)?;
        if self.session.completed != Some(frame) {
            return Err(Invalid::Lease.into());
        }
        let c = self
            .channel(port)
            .filter(|c| !c.port.reads())
            .ok_or(Invalid::Paths)?;
        c.buffer.read(h, c.span.position(offset, out.len())?, out)
    }

    /// Exchange one idle mapping for another on the same channel. Keep
    /// the displaced surface for independent CPU consumption. Invalidates
    /// the grouped frame ticket, including the other channels.
    pub fn exchange(&mut self, replacement: &mut Channel<D>) -> Result<()> {
        self.session.expect(State::Ready)?;
        replacement.validate(&self.session.io)?;
        if replacement.buffer.active().is_some() {
            return Err(Invalid::Ownership.into());
        }
        if self
            .channels
            .iter()
            .any(|c| c.port != replacement.port && c.conflicts(replacement))
        {
            return Err(Invalid::Paths.into());
        }
        let old = self
            .channels
            .iter_mut()
            .find(|c| c.port == replacement.port)
            .ok_or(Invalid::Paths)?;
        core::mem::swap(old, replacement);
        self.session.completed = None;
        Ok(())
    }

    pub(super) fn release(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        for c in &mut self.channels {
            if c.buffer.active().is_some() {
                c.buffer.complete(h)?;
            }
        }
        Ok(())
    }
    /// Disable delivery and release interrupt ownership. Drain the hard
    /// handler and stop the producer before calling.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.session.stop(h)?;
        self.writer = Writer::External;
        Ok(())
    }
    /// Discard all frame data **after external reset or isolation has
    /// synchronously stopped all bus masters**. The physical reset is
    /// the caller's responsibility. No completion inference is made
    /// from a timeout, failed command, or loss of the register window.
    pub fn after_reset(&mut self, h: &(impl Diag + Barrier + ?Sized)) -> Result<()> {
        self.writer = Writer::External;
        self.release(h)?;
        self.session.after_reset(h)
    }
    /// Consume this owner and retrieve DMA buffers in insertion order.
    /// Quiesce the paths and interrupt delivery before dropping any
    /// mapping, including on teardown after surprise removal.
    pub fn into_buffers(self) -> [D; P] {
        self.channels.map(|c| c.buffer.into_buffers())
    }
}
