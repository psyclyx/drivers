//! Independently tagged ASM DMA periods. linux: q6asm_write,
//! q6asm_read_nolock, q6asm_callback and msm_pcm_playback_prepare.

use crate::{
    Client, Controller, Controls, Error, Invalid, Notice, Result, Session, StreamState,
    error::{BUSY, ENDPOINT},
};
use hw::{Barrier, Diag, DmaBuffer, Hal};
use ipc::Packet;
use q6::{
    Direction,
    asm::{self, Boundary, Format, Frame, Media, Metadata},
    memory::Handle,
    pcm,
};
mod gapless;
pub use gapless::{Gapless, GaplessEvent, Transition};
mod periods;
use periods::{PERIOD, Periods};
mod transcode;
pub use transcode::Transcoder;
const DIRECTION: Error = Error::Invalid(Invalid::Direction);

/// Identity of a single DMA period submission.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tag {
    /// Allocation index.
    pub slot: u8,
    /// Capture sequence number.
    pub sequence: u32,
    /// APR correlation token.
    pub token: u32,
}

/// Validated handback of one DMA period.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Completion {
    /// Submission identifier.
    pub tag: Tag,
    /// Raw DSP status, zero on success.
    pub status: u32,
    /// Playback bytes consumed or captured payload bytes.
    pub bytes: u32,
    /// Capture details, present on successful read only.
    pub capture: Option<Metadata>,
}

/// An ASM playback or capture stream and a single shared DMA mapping.
/// The allocator supports one to 64 simultaneous periods. A captured
/// slot stays reserved until [`Self::release`], flush or close.
#[must_use]
pub struct Stream<D, const N: usize> {
    session: Session,

    periods: Periods<D, N>,
    media: u32,
}
impl<D: DmaBuffer, const N: usize> Stream<D, N> {
    /// Reserve equal-capacity periods separated by a 64-byte aligned
    /// stride. Select a larger stride for larger cache lines.
    pub fn new(buffer: D, id: asm::Stream, direction: Direction, period: usize) -> Result<Self> {
        let stride = period.checked_next_multiple_of(64).ok_or(PERIOD)?;
        Self::with_stride(buffer, id, direction, period, stride)
    }
    /// Supply the distance between consecutive DMA slots. The stride
    /// must accommodate the period, cache line and 32-byte ASM alignment.
    pub fn with_stride(
        buffer: D,
        id: asm::Stream,
        direction: Direction,
        period: usize,
        stride: usize,
    ) -> Result<Self> {
        Ok(Self {
            session: Session::new(id, direction),
            periods: Periods::new(buffer, period, stride)?,
            media: 0,
        })
    }
    /// Stream identity, state and processing controls.
    pub const fn session(&self) -> &Session {
        &self.session
    }
    /// Run, pause, suspend or drain playback.
    pub fn control(&mut self) -> Controls<'_> {
        Controls(&mut self.session)
    }
    /// Confirmed map handle, retained when an open is rejected.
    pub const fn handle(&self) -> Option<Handle> {
        self.periods.mapping.handle()
    }
    /// Period capacity in bytes.
    pub const fn period(&self) -> u32 {
        self.periods.period
    }
    /// Number of in-flight and unconsumed periods.
    pub fn occupied(&self) -> u32 {
        self.periods.occupied()
    }
    /// Return storage after successful close or confirmed reset.
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.periods.mapping.assigned() {
            Err(self)
        } else {
            Ok(self.periods.mapping.buffer)
        }
    }
    fn match_config(&self, id: asm::Stream, direction: Direction) -> Result<()> {
        if self.session.active() {
            return Err(BUSY);
        }
        if id != self.session.id() || direction != self.session.direction() {
            return Err(ENDPOINT);
        }
        Ok(())
    }
    async fn publish<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        cmd: &impl q6::Command,
        media: u32,
        ready: bool,
    ) -> Result<()> {
        c.validate(cmd)?;

        self.periods.prepare(h, c).await?;
        c.command(h, cmd).await?;
        self.media = media;
        self.periods.frame = 1;
        self.session.publish(h, c.generation(), ready);
        Ok(())
    }
    /// Map storage and open one playback decoder or capture encoder.
    /// PCM requires a media update before submission. A rejected open
    /// keeps the mapping available for retry or explicit close.
    pub async fn open<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        open: asm::Open,
    ) -> Result<()> {
        self.match_config(open.stream, open.direction)?;
        self.publish(
            h,
            c,
            &open,
            open.media,
            pcm::Version::from_id(open.media).is_none() && open.media != asm::codec::APTX,
        )
        .await
    }
    /// Open a direct compressed device-matrix stream.
    pub async fn compressed<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        open: asm::Compressed,
    ) -> Result<()> {
        self.match_config(open.stream, open.direction)?;
        self.publish(h, c, &open, 0, true).await
    }

    /// Send a playback media block or capture encoder configuration.
    /// No data from an earlier format may remain outstanding.
    pub async fn configure<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        format: Format<'_>,
        frames: u32,
    ) -> Result<()> {
        self.session.check(c)?;
        if !matches!(self.session.state(), StreamState::Ready | StreamState::Open)
            || self.periods.occupied() != 0
        {
            return Err(BUSY);
        }
        let frame = self.periods.frame_bytes(self.media, format)?;
        let cmd = Media {
            stream: self.session.id(),
            direction: self.session.direction(),
            format,
            frames,
        };
        c.command(h, &cmd).await?;
        self.periods.frame = frame;
        self.session.prepared(h);
        Ok(())
    }
    /// Program the classic aptX output decoder on an opened playback
    /// stream. The HCI address uses wire order. Keep authorization,
    /// licensing and Bluetooth pairing in the embedding. After a failed
    /// or abandoned pair the stream remains open for close or explicit
    /// reconfiguration. Resolve an outstanding APR ticket first.
    ///
    /// linux: msm_compr_send_media_format_block FORMAT_APTX.
    pub async fn aptx<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        rate: u32,
        address: bt_hci::BdAddr,
    ) -> Result<()> {
        use asm::codec::{self, Codec, Configure, Control};
        self.session.check(c)?;
        if self.session.direction() != Direction::Playback || self.media != codec::APTX || rate == 0
        {
            return Err(ENDPOINT);
        }
        if !matches!(self.session.state(), StreamState::Ready | StreamState::Open)
            || self.periods.occupied() != 0
        {
            return Err(BUSY);
        }
        let stream = self.session.id();
        let media = Media {
            stream,
            direction: Direction::Playback,
            format: Format::Codec(Codec::Aptx(rate)),
            frames: 0,
        };
        let addr = Configure {
            stream,
            control: Control::AptxAddress(address.0),
        };
        c.validate(&media)?;
        c.validate(&addr)?;
        self.session.configuring(h);
        c.command(h, &media).await?;
        c.command(h, &addr).await?;
        self.periods.frame = 1;
        self.session.prepared(h);
        Ok(())
    }
    /// Open and configure PCM using the version in `open.media`. Both
    /// commands are validated before the first mapping is published.
    pub async fn pcm<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        open: asm::Open,
        fmt: pcm::Format,
    ) -> Result<()> {
        self.match_config(open.stream, open.direction)?;
        let version = pcm::Version::from_id(open.media).ok_or(ENDPOINT)?;
        let format = Format::Pcm(version, fmt);
        self.periods.frame_bytes(open.media, format)?;
        c.validate(&Media {
            stream: open.stream,
            direction: open.direction,
            format,
            frames: 0,
        })?;
        self.open(h, c, open).await?;
        self.configure(h, c, format, 0).await
    }

    /// Queue at most one playback period. None means no submission
    /// occurred. Preserve the source and retry after making progress.
    pub fn try_write<P: Packet + ?Sized, H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        data: &[u8],
        boundary: Boundary,
    ) -> Result<Option<Tag>> {
        if self.session.direction() != Direction::Playback {
            return Err(DIRECTION);
        }
        self.periods
            .submit(h, c, &self.session, Some((data, boundary)))
    }
    /// Publish one full-capacity capture period. None means backpressure.
    pub fn try_read<P: Packet + ?Sized, H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<Option<Tag>> {
        if self.session.direction() != Direction::Capture {
            return Err(DIRECTION);
        }
        self.periods.submit(h, c, &self.session, None)
    }
    /// Match a notice to this stream and reclaim the matching period.
    /// Unrelated notices and duplicates return None. A malformed response
    /// for an active period retains the reservation until a valid reply,
    /// confirmed flush, close or reset.
    pub fn complete<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
        notice: Notice,
    ) -> Result<Option<Completion>> {
        self.periods
            .complete(h, c, &self.session, self.session.direction(), notice)
    }
    /// Capture metadata is available only until the slot is released.
    pub fn capture(&self, tag: Tag) -> Result<Metadata> {
        self.periods.capture(tag)
    }
    /// Copy samples only, starting at an offset relative to the first
    /// valid byte. Never exposes padding or adjacent DMA slots.
    pub fn copy(&self, tag: Tag, offset: u32, dst: &mut [u8]) -> Result<usize> {
        self.periods.copy(tag, offset, dst)
    }
    /// Decode and bound one encoder frame descriptor. Returned offsets
    /// are relative to the start of the DMA slot, as in AVS.
    pub fn frame(&self, tag: Tag, index: u32) -> Result<Frame> {
        self.periods.frame(tag, index)
    }
    /// Explicitly hand a completed capture period back to the allocator.
    pub fn release(&mut self, tag: Tag) -> Result<()> {
        self.periods.release(tag)
    }

    /// Return all outstanding DMA buffers and discard queued samples.
    /// Pause before flushing a running session. Late completions retain
    /// their old token and cannot free a newly allocated slot.
    pub async fn flush<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.session.flush(h, c).await?;

        self.periods.flushed(h);
        Ok(())
    }
    /// Close a stream and then unmap its storage. If the second command
    /// is rejected, retry to release only the retained mapping.
    pub async fn close<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.session.active() {
            self.session.close(h, c).await?;
            self.periods.discard();
        }
        self.periods.mapping.unmap(h, c).await
    }
    /// Recover a previously assigned allocation following
    /// [`Controller::after_reset`].
    pub fn recover<H: Barrier + Diag + ?Sized>(&mut self, h: &H, c: &Controller<'_>) -> Result<()> {
        self.session.recover(h, c)?;
        self.periods.mapping.recover(h, c)?;
        self.periods.discard();
        Ok(())
    }
}
