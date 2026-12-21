//! Consecutive primary images on a live logical channel.
//!
//! Linux `zumapro-ispfe.c`, ispfe_arm_next and ispfe_ch_irq. DMA_DONE
//! releases the previous destination. Re-arm only the address and the
//! two commit words. Keep the link and static fields running.
use super::{Capture, Channel, Completion, Frame, Irq, IrqHandle, Layout, Raw10, State, Status};
use crate::{Controller, Entry, Invalid, Progress, Result, Snapshot};
use core::{mem::swap, time::Duration};
use hw::{Barrier, Bound, Clock, Diag, DmaBuffer, Hal, Mmio};

/// One RAW10 writer, one current destination and one other mapping.
/// Use [Self::release] or [Self::exchange] before retiring the next
/// image to sustain the stream. If both buffers contain unconsumed
/// data, the writer stops. Both tickets remain valid.
///
/// Keep all backing, translations and grants alive through completion
/// or confirmed quiescence. Serialize the handler with every rearm,
/// including rearm performed by [Self::on_irq].
pub struct Stream<'a, M, D, const N: usize = 1> {
    capture: Capture<'a, M, D, 1, N>,
    spare: Channel<D>,
    held: Option<Frame>,
    draining: bool,
}

impl<'a, M: Mmio, D: DmaBuffer, const N: usize> Stream<'a, M, D, N> {
    /// Bind two independent destinations to the same native image port.
    /// Both use the same stride and row count. Offsets can differ.
    pub fn new(
        io: Controller<'a, M, N>,
        layout: Layout,
        [first, spare]: [Channel<D>; 2],
    ) -> Result<Self> {
        let capture = Capture::new(io, layout, [first])?;
        capture.channels[0].image_binding(layout)?;
        Self::check(&capture, &spare)?;
        Ok(Self {
            capture,
            spare,
            held: None,
            draining: false,
        })
    }

    fn check(capture: &Capture<'a, M, D, 1, N>, spare: &Channel<D>) -> Result<()> {
        let first = &capture.channels[0];
        if spare.buffer.active().is_some() {
            return Err(Invalid::Ownership.into());
        }
        spare.validate(&capture.session.io)?;
        spare.image_binding(capture.layout)?;
        if first.port != spare.port {
            return Err(Invalid::Paths.into());
        }
        if first.surface.pitch != spare.surface.pitch
            || first.surface.rows != spare.surface.rows
            || first.span.overlaps(spare.span)
        {
            return Err(Invalid::Span.into());
        }
        Ok(())
    }

    /// DMA phase. A terminal frame or an abort returns to `Ready`.
    #[must_use]
    pub const fn state(&self) -> State {
        self.capture.state()
    }

    /// Number of buffers still published. A partial rearm can pin both.
    #[must_use]
    pub fn pending(&self) -> usize {
        usize::from(self.capture.pending()) + usize::from(self.spare.buffer.active().is_some())
    }

    /// Claim interrupt delivery with producers stopped.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.capture.start(h)
    }

    /// Configure the front end before enabling the receiver.
    /// See [Capture::prepare_raw10] for the clock and timing contract.
    pub async fn prepare_raw10(&mut self, h: &(impl Hal + ?Sized), settle: Duration) -> Result<()> {
        self.capture.prepare_raw10(h, settle).await
    }

    /// Abandon an interrupted setup before repeating preparation.
    pub fn cancel_setup(&mut self, h: &(impl Diag + Barrier + ?Sized)) -> Result<Progress> {
        self.capture.cancel_setup(h)
    }

    /// Arm the first destination. Keep producers stopped until success.
    /// Provide [Raw10::ENTRIES] scratch entries. Restart after a drain
    /// or starvation requires returning both completed frames first.
    pub fn submit_raw10(
        &mut self,
        h: &(impl Clock + Barrier + Diag + ?Sized),
        image: Raw10,
        scratch: &mut [Entry<'_>],
    ) -> Result<()> {
        self.no_tickets()?;
        self.capture.submit_raw10(h, [image], scratch)?;
        self.draining = false;
        Ok(())
    }

    /// Select the active frame as the last destination. Leave the
    /// producer running until its DMA_DONE, then stop it externally.
    pub fn drain(&mut self) -> Result<()> {
        self.capture.session.expect(State::Active)?;
        self.draining = true;
        Ok(())
    }

    /// Fresh split handler for this frame. Drain it before retirement
    /// and replace it after every completion, submission or abort.
    pub fn irq_handle(&self) -> Result<IrqHandle<'a, M, N>>
    where
        M: Clone,
    {
        self.capture.irq_handle()
    }

    /// Consume one hardware observation. A frame completion can leave
    /// the writer active. Check [Self::state] before touching the link.
    pub fn on_irq(
        &mut self,
        h: &(impl Clock + Barrier + Diag + ?Sized),
        irq: Result<Irq<'_>>,
    ) -> Result<Option<Completion>> {
        self.capture
            .observe_irq(h, irq)?
            .then(|| self.retire(h))
            .transpose()
    }

    /// Poll both roots and service at most one frame or abort.
    pub fn poll(
        &mut self,
        h: &(impl Clock + Barrier + Diag + ?Sized),
        scratch: &mut [Snapshot],
    ) -> Result<Option<Completion>> {
        self.capture
            .observe_poll(h, scratch)?
            .then(|| self.retire(h))
            .transpose()
    }

    /// Await one frame or abort. Retry with the same mappings after
    /// timeout or cancellation. No suspension point splits a rearm.
    pub async fn finish(
        &mut self,
        h: &(impl Hal + ?Sized),
        scratch: &mut [Snapshot],
        bound: Bound,
    ) -> Result<Completion> {
        self.capture.wait_ready(h, scratch, bound).await?;
        self.retire(h)
    }

    fn retire(&mut self, h: &(impl Clock + Barrier + Diag + ?Sized)) -> Result<Completion> {
        if self.draining || self.held.is_some() || self.state() == State::Aborting {
            let done = self.capture.retire_ready(h)?;
            if done == Completion::Aborted {
                self.reclaim_spare(h)?;
            }
            return Ok(done);
        }
        let session = &mut self.capture.session;
        let current = &mut self.capture.channels[0];
        let old = session.frame;
        let next = old.next().map_err(|e| session.fail(h, e))?;
        let program = self
            .spare
            .arm(self.capture.layout)
            .map_err(|e| session.fail(h, e))?;
        let span = self.spare.span;
        self.spare
            .buffer
            .publish(h, span.offset(), span.bytes())
            .map_err(|e| session.fail(h, e))?;
        // Never drain live IRQ banks between frames. The next fault
        // or EBUF event must reach the owner. Publish the new address
        // before releasing the old one, even on a failed readback.
        session.launch(h, &program)?;
        current.buffer.complete(h).map_err(|e| session.fail(h, e))?;
        swap(current, &mut self.spare);
        current.status = Status::default();
        session.frame = next;
        self.held = Some(old);
        Ok(Completion::Frame(old))
    }

    fn no_tickets(&self) -> Result<()> {
        if self.held.is_some() || self.capture.completed().is_some() {
            return Err(Invalid::Ownership.into());
        }
        Ok(())
    }

    /// Inspect a completed destination, including its effective span.
    #[must_use]
    pub fn channel(&self, frame: Frame) -> Option<&Channel<D>> {
        if self.held == Some(frame) {
            Some(&self.spare)
        } else if self.capture.completed() == Some(frame) {
            Some(&self.capture.channels[0])
        } else {
            None
        }
    }

    /// Read a completed image at a surface-relative displacement.
    pub fn read(
        &self,
        h: &(impl Barrier + ?Sized),
        frame: Frame,
        offset: usize,
        out: &mut [u8],
    ) -> Result<()> {
        let c = self.channel(frame).ok_or(Invalid::Lease)?;
        c.buffer.read(h, c.span.position(offset, out.len())?, out)
    }

    /// Relinquish a frame so its mapping can be published again.
    pub fn release(&mut self, frame: Frame) -> Result<()> {
        if self.held == Some(frame) {
            self.held = None;
        } else if self.capture.completed() == Some(frame) {
            self.capture.session.completed = None;
        } else {
            return Err(Invalid::Lease.into());
        }
        Ok(())
    }

    /// Return a new idle mapping instead of recycling the completed
    /// buffer. On success `replacement` holds the completed image,
    /// usable independently. Failure leaves both objects in place.
    pub fn exchange(&mut self, frame: Frame, replacement: &mut Channel<D>) -> Result<()> {
        self.channel(frame).ok_or(Invalid::Lease)?;
        Self::check(&self.capture, replacement)?;
        if self.spare.span.overlaps(replacement.span) {
            return Err(Invalid::Span.into());
        }
        if self.held == Some(frame) {
            swap(&mut self.spare, replacement);
        } else {
            swap(&mut self.capture.channels[0], replacement);
        }
        self.release(frame)
    }

    /// Stop the producer, drain handlers and submit the hardware's
    /// abort program. Both abort acknowledgements and verified writer
    /// shutdown are required before either pending mapping is released.
    pub fn abort(
        &mut self,
        h: &(impl Clock + Barrier + Diag + ?Sized),
        program: &[Entry<'_>],
    ) -> Result<()> {
        self.capture.abort(h, program)
    }

    /// After retirement, quiesce the producer, drain handlers and
    /// release both tickets before relinquishing interrupt delivery.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.no_tickets()?;
        self.capture.stop(h)
    }

    fn reclaim_spare(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        if self.spare.buffer.active().is_some() {
            self.spare.buffer.complete(h)?;
        }
        Ok(())
    }

    /// Discard all data **after external reset or isolation has
    /// synchronously stopped all bus masters**. Required when the
    /// hardware cannot acknowledge an abort.
    pub fn after_reset(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.held = None;
        self.reclaim_spare(h)?;
        self.capture.after_reset(h)
    }

    /// Consume a stopped or externally quiesced stream. Returns the
    /// latest primary destination followed by the spare.
    pub fn into_buffers(self) -> [D; 2] {
        let [first] = self.capture.into_buffers();
        [first, self.spare.buffer.into_buffers()]
    }
}
