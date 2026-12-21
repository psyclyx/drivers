//! Non-tunneled ASM sessions. linux: __q6asm_open_read_write,
//! audio_hwacc_effects.c and dsp/codecs/audio_*.c.
use super::{Completion, PERIOD, Periods, Tag};
use crate::{
    Client, Controller, Controls, Notice, Result, Session, StreamState,
    error::{BUSY, ENDPOINT, request},
    memory::MEMORY,
};
use hw::{Barrier, Diag, DmaBuffer, Hal};
use ipc::Packet;
use q6::{
    Direction,
    asm::{Boundary, Bridge, Format, Frame, Link, Media, Metadata},
    memory::Handle,
    pcm,
};

/// One host-to-host ASM decoder, encoder or effects session. Both
/// banks share the session and have independent mappings and queues.
/// Playback is the input and capture is the processed output. The
/// session's postprocessing controls refer to the common stream.
/// Keep both allocations pinned until [`Self::into_buffers`] succeeds.
#[must_use]
pub struct Transcoder<I, O, const W: usize, const R: usize> {
    session: Session,
    link: Link,
    decoder: u32,
    encoder: u32,
    metadata: bool,
    ready: [bool; 2],
    input: Periods<I, W>,
    output: Periods<O, R>,
}
fn descriptors(bytes: u32, frames: u32) -> bool {
    let count = frames.max(1);
    count
        .checked_mul(Frame::BYTES as u32)
        .is_some_and(|n| n < bytes)
}
impl<I: DmaBuffer, O: DmaBuffer, const W: usize, const R: usize> Transcoder<I, O, W, R> {
    /// Attach using 64-byte aligned strides and one through 64 slots
    /// per direction. The buffers are separate whole-page ASM mappings.
    pub fn new(
        link: Link,
        input: I,
        input_bytes: usize,
        output: O,
        output_bytes: usize,
    ) -> Result<Self> {
        let wi = input_bytes.checked_next_multiple_of(64).ok_or(PERIOD)?;
        let ro = output_bytes.checked_next_multiple_of(64).ok_or(PERIOD)?;
        Self::with_stride(link, input, input_bytes, wi, output, output_bytes, ro)
    }
    /// Specify each stride explicitly to accommodate cache lines.
    pub fn with_stride(
        link: Link,
        input: I,
        input_bytes: usize,
        input_stride: usize,
        output: O,
        output_bytes: usize,
        output_stride: usize,
    ) -> Result<Self> {
        link.check().map_err(request)?;
        let Bridge::Memory(decoder, encoder, metadata) = link.bridge else {
            return Err(ENDPOINT);
        };
        let input = Periods::new(input, input_bytes, input_stride)?;
        let output = Periods::new(output, output_bytes, output_stride)?;
        if input.mapping.region().overlaps(output.mapping.region()) {
            return Err(MEMORY);
        }
        if metadata && !descriptors(output.period, 1) {
            return Err(PERIOD);
        }
        Ok(Self {
            session: Session::new(link.stream, Direction::Playback),
            link,
            decoder,
            encoder,
            metadata,
            ready: [false; 2],
            input,
            output,
        })
    }
    /// Common session identity and stream processing controls.
    pub const fn session(&self) -> &Session {
        &self.session
    }
    /// Run, pause, suspend or drain the session.
    pub fn control(&mut self) -> Controls<'_> {
        Controls(&mut self.session)
    }
    /// Mapping retained by one bank, including after a rejected open.
    pub const fn handle(&self, direction: Direction) -> Option<Handle> {
        match direction {
            Direction::Playback => self.input.mapping.handle(),
            Direction::Capture => self.output.mapping.handle(),
        }
    }
    /// Queued and retained slots on one side.
    pub fn occupied(&self, direction: Direction) -> u32 {
        match direction {
            Direction::Playback => self.input.occupied(),
            Direction::Capture => self.output.occupied(),
        }
    }
    /// Return both buffers only when neither remains assigned.
    #[expect(
        clippy::result_large_err,
        reason = "Ownership of both DMA allocations must be retained until the last confirmed unmap."
    )]
    pub fn into_buffers(self) -> core::result::Result<(I, O), Self> {
        if self.input.mapping.assigned() || self.output.mapping.assigned() {
            return Err(self);
        }
        Ok((self.input.mapping.buffer, self.output.mapping.buffer))
    }
    /// Register both banks and open the paired AVS stream. A rejected
    /// step keeps previously acknowledged mappings. Retry or close to
    /// release. Supply PCM media blocks before DMA on either side.
    pub async fn open<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.session.active() {
            return Err(BUSY);
        }
        c.validate(&self.link)?;
        self.input.prepare(h, c).await?;
        self.output.prepare(h, c).await?;
        c.command(h, &self.link).await?;
        self.input.frame = 1;
        self.output.frame = 1;
        self.ready = [self.decoder, self.encoder].map(|id| pcm::Version::from_id(id).is_none());
        self.session
            .publish(h, c.generation(), self.ready == [true; 2]);
        Ok(())
    }
    /// Apply a decoder or encoder configuration before run or after a
    /// flush. Input and output must have no pending or retained slots.
    /// Set frames to zero for input and unframed output.
    pub async fn configure<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        direction: Direction,
        format: Format<'_>,
        frames: u32,
    ) -> Result<()> {
        self.session.check(c)?;
        if !matches!(self.session.state(), StreamState::Open | StreamState::Ready)
            || self.input.occupied() != 0
            || self.output.occupied() != 0
        {
            return Err(BUSY);
        }
        let frame = match direction {
            Direction::Playback => self.input.frame_bytes(self.decoder, format)?,
            Direction::Capture => {
                if self.metadata && !descriptors(self.output.period, frames) {
                    return Err(PERIOD);
                }
                self.output.frame_bytes(self.encoder, format)?
            }
        };
        c.command(
            h,
            &Media {
                stream: self.link.stream,
                direction,
                format,
                frames,
            },
        )
        .await?;
        match direction {
            Direction::Playback => {
                self.input.frame = frame;
                self.ready[0] = true;
            }
            Direction::Capture => {
                self.output.frame = frame;
                self.ready[1] = true;
            }
        }
        if self.ready == [true; 2] {
            self.session.prepared(h);
        }
        Ok(())
    }
    /// Open an effects path with PCM on each side. The output encoder
    /// configuration precedes the input media command. Validate both
    /// before publication. After rejection use [`Self::configure`] to
    /// retry the failed media setting on an open session.
    pub async fn pcm<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        input: pcm::Format,
        output: pcm::Format,
    ) -> Result<()> {
        let input = Format::Pcm(pcm::Version::from_id(self.decoder).ok_or(ENDPOINT)?, input);
        let output = Format::Pcm(pcm::Version::from_id(self.encoder).ok_or(ENDPOINT)?, output);
        self.input.frame_bytes(self.decoder, input)?;
        self.output.frame_bytes(self.encoder, output)?;
        for (direction, format) in [(Direction::Capture, output), (Direction::Playback, input)] {
            c.validate(&Media {
                stream: self.link.stream,
                direction,
                format,
                frames: 0,
            })?;
        }
        self.open(h, c).await?;
        self.configure(h, c, Direction::Capture, output, 0).await?;
        self.configure(h, c, Direction::Playback, input, 0).await
    }
    /// Submit one input. None leaves both the transport and queues
    /// unchanged and permits retry with the same bytes.
    pub fn try_write<P: Packet + ?Sized, H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        data: &[u8],
        boundary: Boundary,
    ) -> Result<Option<Tag>> {
        self.input
            .submit(h, c, &self.session, Some((data, boundary)))
    }
    /// Request one processed output period, returning None on backpressure.
    pub fn try_read<P: Packet + ?Sized, H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<Option<Tag>> {
        self.output.submit(h, c, &self.session, None)
    }
    /// Match an out-of-order event by port, direction, token and
    /// original mapping. Capture completions must be released after use.
    pub fn complete<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
        notice: Notice,
    ) -> Result<Option<(Direction, Completion)>> {
        if let Some(done) = self
            .input
            .complete(h, c, &self.session, Direction::Playback, notice)?
        {
            return Ok(Some((Direction::Playback, done)));
        }
        Ok(self
            .output
            .complete(h, c, &self.session, Direction::Capture, notice)?
            .map(|done| (Direction::Capture, done)))
    }
    /// Capture metadata is available only until the slot is released.
    pub fn capture(&self, tag: Tag) -> Result<Metadata> {
        self.output.capture(tag)
    }
    /// Copy samples only, starting at an offset relative to the first
    /// valid byte. Never exposes padding or adjacent DMA slots.
    pub fn copy(&self, tag: Tag, offset: u32, dst: &mut [u8]) -> Result<usize> {
        self.output.copy(tag, offset, dst)
    }
    /// Decode and bound one encoder frame descriptor. Returned offsets
    /// are relative to the start of the DMA slot, as in AVS.
    pub fn frame(&self, tag: Tag, index: u32) -> Result<Frame> {
        self.output.frame(tag, index)
    }
    /// Explicitly hand a completed capture period back to the allocator.
    pub fn release(&mut self, tag: Tag) -> Result<()> {
        self.output.release(tag)
    }

    /// Return every DMA reservation on both sides.
    pub async fn flush<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.session.flush(h, c).await?;
        self.input.flushed(h);
        self.output.flushed(h);
        Ok(())
    }
    /// Close the common stream once, then unregister the mappings in
    /// reverse order. Retry after a rejected close or unmap.
    pub async fn close<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.session.active() {
            self.session.close(h, c).await?;
            self.input.discard();
            self.output.discard();
        }
        self.output.unmap(h, c).await?;
        self.input.unmap(h, c).await
    }
    /// Release both mappings after a confirmed restart.
    pub fn recover<H: Barrier + Diag + ?Sized>(&mut self, h: &H, c: &Controller<'_>) -> Result<()> {
        self.session.recover(h, c)?;
        self.output.mapping.recover(h, c)?;
        self.input.mapping.recover(h, c)?;
        self.input.discard();
        self.output.discard();
        Ok(())
    }
}
#[cfg(kani)]
#[kani::proof]
fn descriptors_leave_data() {
    let bytes: u32 = kani::any();
    let frames: u32 = kani::any();
    assert_eq!(
        descriptors(bytes, frames),
        u64::from(frames.max(1)) * 24 < u64::from(bytes)
    );
}
