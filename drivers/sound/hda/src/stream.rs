//! One stream descriptor: its BDL, its registers, its position
//! (HDA 1.0a §3.3.35-§3.3.45 and §3.6; Linux `sound/hda/core/stream.c`
//! `snd_hdac_stream_*`, `sound/hda/controllers/intel.c` `azx_get_pos_*`,
//! `azx_position_ok`, `azx_via_get_position`, `azx_get_pos_fifo`).
//!
//! A [`Stream`] is one `SDn` block and the BDL memory behind it, owned by
//! whoever drives that stream (a PCM substream in Linux). It touches only
//! its own 0x20-byte register window; the shared registers a start or stop
//! also needs (`INTCTL`, `SSYNC`, `WALLCLK`, `DPLBASE`) belong to the
//! [`Controller`](crate::ctrl::Controller), whose `start_streams` /
//! `stop_streams` / `prepare_stream` coordinate the two.
//!
//! The position buffer is shared by every stream (8 bytes per stream) and
//! owned by the controller; the position readers here take it as a
//! parameter.

use core::time::Duration;

use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, Segment, Sleep, Window, wait};

use crate::ctrl::{Irq, Timeouts, gone_or_ignore};
use crate::error::{Invalid, Result, Wait};
use crate::quirks::{DelayMethod, PositionMethod};
use crate::regs::{self, SD_INT_MASK, SdCtl, SdSts, sd};
use crate::wire::{BDL_ALIGN, BDL_ENTRY_SIZE, BdlEntry, StreamFormat};

/// Stream direction (`SNDRV_PCM_STREAM_PLAYBACK` = 0, `CAPTURE` = 1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction {
    /// Output: host memory to codec.
    Playback = 0,
    /// Input: codec to host memory.
    Capture = 1,
}

impl Direction {
    /// Index into per-direction arrays (`chip->get_position[stream]`).
    #[inline]
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }
}

/// How the controller's stream descriptors are split between the
/// directions (`azx_first_init`: capture descriptors first, then
/// playback; `hda_init_streams`: tag assignment).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StreamLayout {
    /// Input (capture) descriptors (`GCAP.ISS`).
    pub capture_streams: u8,
    /// Output (playback) descriptors (`GCAP.OSS`).
    pub playback_streams: u8,
    /// Bidirectional descriptors (`GCAP.BSS`), not assigned by Linux.
    pub bidir_streams: u8,
    /// Stream tags restart at 1 per direction (`AZX_DCAPS_SEPARATE_STREAM_TAG`).
    pub separate_tags: bool,
}

impl StreamLayout {
    /// Descriptors Linux uses (`chip->num_streams`).
    #[inline]
    #[must_use]
    pub const fn num_streams(&self) -> u8 {
        self.capture_streams + self.playback_streams
    }
    /// `capture_index_offset`: always 0.
    #[inline]
    #[must_use]
    pub const fn capture_index_offset(&self) -> u8 {
        0
    }
    /// `playback_index_offset`: after the capture descriptors.
    #[inline]
    #[must_use]
    pub const fn playback_index_offset(&self) -> u8 {
        self.capture_streams
    }
    /// `azx_stream_direction(chip, index)`.
    #[inline]
    #[must_use]
    pub const fn direction(&self, index: u8) -> Direction {
        if index < self.capture_streams {
            Direction::Capture
        } else {
            Direction::Playback
        }
    }
    /// `hda_init_streams`: the stream tag for descriptor `index`, "unique
    /// throughout the stream direction group, valid values 1...15".
    #[inline]
    #[must_use]
    pub const fn tag(&self, index: u8) -> u8 {
        if self.separate_tags {
            match self.direction(index) {
                Direction::Capture => index + 1,
                Direction::Playback => index - self.capture_streams + 1,
            }
        } else {
            index + 1
        }
    }
    /// The `n`th descriptor of `dir`, if there is one.
    #[inline]
    #[must_use]
    pub const fn index_of(&self, dir: Direction, n: u8) -> Option<u8> {
        match dir {
            Direction::Capture if n < self.capture_streams => Some(n),
            Direction::Playback if n < self.playback_streams => Some(self.capture_streams + n),
            _ => None,
        }
    }
    /// Is `index` one of this controller's descriptors?
    #[inline]
    #[must_use]
    pub const fn contains(&self, index: u8) -> bool {
        index < self.num_streams()
    }
}

/// Buffer and period sizes of a cyclic buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PeriodGeometry {
    /// Bytes in the cyclic buffer (`SD_CBL`).
    pub buffer_bytes: u32,
    /// Bytes per period; the controller interrupts once per period.
    pub period_bytes: u32,
}

impl PeriodGeometry {
    /// Validate as `azx_pcm_hw` constrains it: both non-zero, the period
    /// at least 128 bytes and at most half the buffer, a whole number of
    /// periods, at most `AZX_MAX_FRAG` of them, and the buffer a multiple
    /// of 4 bytes (the HDA minimum; Linux rounds to 128 when
    /// `align_buffer_size`).
    pub const fn check(self) -> core::result::Result<u32, Invalid> {
        let err = Invalid::PeriodGeometry {
            buffer: self.buffer_bytes,
            period: self.period_bytes,
        };
        if self.buffer_bytes == 0
            || self.period_bytes < 128
            || self.period_bytes > self.buffer_bytes / 2
            || !self.buffer_bytes.is_multiple_of(self.period_bytes)
            || !self.buffer_bytes.is_multiple_of(4)
            || self.buffer_bytes > regs::MAX_BUF_SIZE
        {
            return Err(err);
        }
        let periods = self.buffer_bytes / self.period_bytes;
        if periods > regs::MAX_FRAG {
            return Err(err);
        }
        Ok(periods)
    }
}

/// `snd_hdac_stream_setup_bdle`'s position adjustment, in bytes: Linux's
/// `bdl_pos_adj` is in frames at 48 kHz; it is scaled to the stream rate,
/// rounded up to a multiple of itself, converted to bytes, and dropped
/// ("Too big adjustment") when it would not fit in a period.
#[must_use]
pub const fn bdl_pos_adj_bytes(
    pos_adj_frames: u32,
    rate: u32,
    frame_bytes: u32,
    period_bytes: u32,
) -> u32 {
    if pos_adj_frames == 0 {
        return 0;
    }
    let pos_align = pos_adj_frames;
    let mut pos_adj = ((pos_adj_frames as u64 * rate as u64).div_ceil(48000)) as u32;
    if pos_adj == 0 {
        pos_adj = pos_align;
    } else {
        pos_adj = pos_adj.div_ceil(pos_align) * pos_align;
    }
    let bytes = pos_adj.saturating_mul(frame_bytes);
    if bytes >= period_bytes { 0 } else { bytes }
}

/// Options for building a BDL.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BdlOptions {
    /// Position adjustment in bytes (see [`bdl_pos_adj_bytes`]); 0 for none.
    pub pos_adj_bytes: u32,
    /// No entry may cross a 4 KiB boundary (`bus->align_bdle_4k`, CTHDA).
    pub align_4k: bool,
    /// Do not set IOC on any entry (`runtime->no_period_wakeup`).
    pub no_period_wakeup: bool,
}

/// A cursor over the segments describing a cyclic buffer
/// (`snd_sgbuf_get_addr` / `snd_sgbuf_get_chunk_size`).
struct Segments<'a> {
    segs: &'a [Segment],
    i: usize,
    /// Bytes of segment `i` already consumed.
    used: u32,
}

impl Segments<'_> {
    /// The next chunk of at most `max` bytes: `(addr, len)`, or `None`
    /// when the segments are exhausted.
    fn take(&mut self, max: u32) -> Option<(u64, u32)> {
        while self.i < self.segs.len() {
            let s = self.segs[self.i];
            let left = s.len.saturating_sub(self.used);
            if left == 0 {
                self.i += 1;
                self.used = 0;
                continue;
            }
            let n = left.min(max);
            let addr = s.addr.0 + u64::from(self.used);
            self.used += n;
            return Some((addr, n));
        }
        None
    }
}

/// Lay out the BDL for `geometry` over `segments` into `bdl`
/// (`snd_hdac_stream_setup_bdle` + `setup_bdle`): one run of entries per
/// period, each entry at most one segment (and at most 4 KiB-boundary
/// bounded with `align_4k`), IOC on the last entry of each period. With a
/// position adjustment, a first entry of that many bytes carries IOC and
/// the last period is shortened by the same amount with IOC off. Returns
/// the number of entries written (`azx_dev->frags`).
///
/// Entry addresses must be sample (4-byte) aligned: Linux's own
/// `bdl_pos_adj` of one frame on ICH produces entries four bytes into the
/// buffer, so the 128-byte alignment the BDL itself needs does not apply
/// to the buffers it points at.
pub fn build_bdl<D: DmaBuffer>(
    bdl: &mut D,
    segments: &[Segment],
    geometry: PeriodGeometry,
    opts: BdlOptions,
) -> Result<u16> {
    let periods = geometry.check()?;
    let have: u64 = segments.iter().map(|s| u64::from(s.len)).sum();
    if have < u64::from(geometry.buffer_bytes) {
        return Err(Invalid::SegmentsTooShort {
            need: geometry.buffer_bytes,
            have,
        }
        .into());
    }
    let max_entries = bdl.len() / BDL_ENTRY_SIZE;
    let mut cur = Segments {
        segs: segments,
        i: 0,
        used: 0,
    };
    let mut frags: usize = 0;
    let mut ofs: u32 = 0;
    let pos_adj = if opts.no_period_wakeup || opts.pos_adj_bytes >= geometry.period_bytes {
        0
    } else {
        opts.pos_adj_bytes
    };
    let mut emit = |cur: &mut Segments<'_>, mut size: u32, with_ioc: bool| -> Result<()> {
        while size > 0 {
            if frags >= max_entries || frags >= regs::MAX_BDL_ENTRIES {
                return Err(Invalid::TooManyBdlEntries.into());
            }
            let mut max = size;
            if opts.align_4k {
                let remain = 0x1000 - (ofs & 0xfff);
                max = max.min(remain);
            }
            let Some((addr, chunk)) = cur.take(max) else {
                return Err(Invalid::SegmentsTooShort {
                    need: geometry.buffer_bytes,
                    have,
                }
                .into());
            };
            if addr % 4 != 0 {
                return Err(Invalid::SegmentMisaligned.into());
            }
            size -= chunk;
            let entry = BdlEntry::new(addr, chunk, size == 0 && with_ioc);
            bdl.write_bytes(frags * BDL_ENTRY_SIZE, &entry.to_le_bytes());
            frags += 1;
            ofs += chunk;
        }
        Ok(())
    };
    if pos_adj > 0 {
        emit(&mut cur, pos_adj, true)?;
    }
    for i in 0..periods {
        if i == periods - 1 && pos_adj > 0 {
            emit(&mut cur, geometry.period_bytes - pos_adj, false)?;
        } else {
            emit(&mut cur, geometry.period_bytes, !opts.no_period_wakeup)?;
        }
    }
    bdl.sync_for_device(0, frags * BDL_ENTRY_SIZE);
    Ok(frags as u16)
}

/// What a stream's status byte said when its interrupt was acknowledged
/// (`snd_hdac_bus_handle_stream_irq`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StreamIrq {
    /// Buffer completion (a period with IOC finished).
    pub completed: bool,
    /// FIFO error: the DMA could not keep up ("stream %u dma error").
    pub fifo_error: bool,
    /// Descriptor error: a bad BDL entry ("stream %u dma error").
    pub desc_error: bool,
}

impl StreamIrq {
    /// Either DMA error bit.
    #[inline]
    #[must_use]
    pub const fn is_error(self) -> bool {
        self.fifo_error || self.desc_error
    }
}

/// `azx_position_ok`'s verdict on a period interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PositionVerdict {
    /// Process the period.
    Ok,
    /// Bogus (too early) interrupt: ignore it (Linux returns -1).
    TooEarly,
    /// The position is not yet past the period boundary; re-check after a
    /// millisecond (Linux returns 0 and schedules `azx_irq_pending_work`).
    Retry,
}

/// How a stream is told to read its position and delay (a copy of the
/// controller's per-direction policy, taken when the stream is created).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StreamInfo {
    /// Descriptor index (`azx_dev->index`).
    pub index: u8,
    /// Stream tag programmed into `SD_CTL.STRM` and sent to the converter.
    pub tag: u8,
    /// Direction.
    pub direction: Direction,
    /// Position source.
    pub position: PositionMethod,
    /// Delay source.
    pub delay: DelayMethod,
    /// Access `SD_CTL` as a dword rather than bytes (`bus->access_sdnctl_in_dword`).
    pub sdnctl_dword: bool,
    /// Set `SD_CTL.TP` (traffic priority) because the controller does not
    /// snoop (`snd_hdac_stream_setup`: `if (!bus->snoop) val |= SD_CTL_TRAFFIC_PRIO`).
    pub traffic_priority: bool,
    /// Delay to insert after setting `SRST` on a running stream
    /// (`bus->dma_stop_delay`).
    pub dma_stop_delay: Duration,
}

/// AMD FIFO size in frames (`AMD_FIFO_SIZE`).
pub const AMD_FIFO_FRAMES: u32 = 32;

/// One stream descriptor and its BDL.
#[derive(Debug)]
pub struct Stream<M, D> {
    regs: Window<M>,
    info: StreamInfo,
    bdl: D,
    bufsize: u32,
    period_bytes: u32,
    frags: u16,
    format: StreamFormat,
    fifo_size: u16,
    running: bool,
    prepared: bool,
    no_period_wakeup: bool,
    start_wallclk: u32,
    period_wallclk: u32,
    delay_negative_threshold: i32,
    insufficient: bool,
}

impl<M: Mmio, D: DmaBuffer> Stream<M, D> {
    /// A stream over descriptor `info.index` of `bar`, with `bdl` as its
    /// descriptor list memory (128-byte aligned, at least one entry; Linux
    /// gives each stream `BDL_SIZE` = 4 KiB).
    pub fn new(bar: M, info: StreamInfo, bdl: D) -> Result<Self> {
        if !(1..=15).contains(&info.tag) {
            return Err(Invalid::StreamTag(info.tag).into());
        }
        if bdl.len() < BDL_ENTRY_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: BDL_ENTRY_SIZE,
                have: bdl.len(),
            }
            .into());
        }
        if !bdl.bus_addr().is_aligned(BDL_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: BDL_ALIGN }.into());
        }
        Ok(Self {
            regs: Window::new(bar, regs::sd_base(info.index)),
            info,
            bdl,
            bufsize: 0,
            period_bytes: 0,
            frags: 0,
            format: StreamFormat(0),
            fifo_size: 0,
            running: false,
            prepared: false,
            no_period_wakeup: false,
            start_wallclk: 0,
            period_wallclk: 0,
            delay_negative_threshold: 0,
            insufficient: false,
        })
    }

    /// Descriptor index.
    #[inline]
    #[must_use]
    pub const fn index(&self) -> u8 {
        self.info.index
    }
    /// Stream tag.
    #[inline]
    #[must_use]
    pub const fn tag(&self) -> u8 {
        self.info.tag
    }
    /// Direction.
    #[inline]
    #[must_use]
    pub const fn direction(&self) -> Direction {
        self.info.direction
    }
    /// The info this stream was created with (position method as refined).
    #[inline]
    #[must_use]
    pub const fn info(&self) -> &StreamInfo {
        &self.info
    }
    /// The `INTSTS`/`INTCTL`/`SSYNC` bit of this stream (`sd_int_sta_mask`).
    #[inline]
    #[must_use]
    pub const fn int_mask(&self) -> u32 {
        1 << self.info.index
    }
    /// The register window.
    #[inline]
    #[must_use]
    pub const fn regs(&self) -> &Window<M> {
        &self.regs
    }
    /// Bus address of the BDL (what `SD_BDLPL/U` take).
    #[inline]
    #[must_use]
    pub fn bdl_bus_addr(&self) -> hw::BusAddr {
        self.bdl.bus_addr()
    }
    /// The BDL memory.
    #[inline]
    pub fn bdl(&self) -> &D {
        &self.bdl
    }
    /// Buffer size programmed (`azx_dev->bufsize`).
    #[inline]
    #[must_use]
    pub const fn buffer_bytes(&self) -> u32 {
        self.bufsize
    }
    /// Period size programmed.
    #[inline]
    #[must_use]
    pub const fn period_bytes(&self) -> u32 {
        self.period_bytes
    }
    /// BDL entries in use (`azx_dev->frags`).
    #[inline]
    #[must_use]
    pub const fn frags(&self) -> u16 {
        self.frags
    }
    /// The format programmed.
    #[inline]
    #[must_use]
    pub const fn format(&self) -> StreamFormat {
        self.format
    }
    /// `SD_FIFOSIZE` as read after setup (`azx_dev->fifo_size`).
    #[inline]
    #[must_use]
    pub const fn fifo_size(&self) -> u16 {
        self.fifo_size
    }
    /// Has `start_sd` run without a `stop_sd` since?
    #[inline]
    #[must_use]
    pub const fn is_running(&self) -> bool {
        self.running
    }
    /// Has `setup` run since the last `cleanup`?
    #[inline]
    #[must_use]
    pub const fn is_prepared(&self) -> bool {
        self.prepared
    }
    /// `WALLCLK` at the last start (`azx_dev->start_wallclk`).
    #[inline]
    #[must_use]
    pub const fn start_wallclk(&self) -> u32 {
        self.start_wallclk
    }
    /// Wall clock ticks per period (`azx_dev->period_wallclk`).
    #[inline]
    #[must_use]
    pub const fn period_wallclk(&self) -> u32 {
        self.period_wallclk
    }

    // ------------------------------------------------------------------
    // Register helpers
    // ------------------------------------------------------------------

    /// `SD_CTL` as a dword (control bytes plus status).
    #[inline]
    #[must_use]
    pub fn ctl(&self) -> SdCtl {
        self.regs.read(sd::CTL)
    }
    /// `SD_STS`.
    #[inline]
    #[must_use]
    pub fn status(&self) -> SdSts {
        self.regs.read(sd::STS)
    }
    /// `SD_LPIB` (`snd_hdac_stream_get_pos_lpib`).
    #[inline]
    #[must_use]
    pub fn lpib(&self) -> u32 {
        self.regs.read(sd::LPIB)
    }

    /// Read-modify-write the low control byte, as a byte or as a dword
    /// (`snd_hdac_stream_updateb` / `updatel` on `SD_CTL`).
    #[inline]
    fn update_ctl(&self, clear: u8, set: u8) {
        if self.info.sdnctl_dword {
            self.regs.modify(sd::CTL, |v| {
                SdCtl((v.0 & !u32::from(clear)) | u32::from(set))
            });
        } else {
            self.regs.modify(sd::CTL_B, |v| (v & !clear) | set);
        }
    }

    /// `snd_hdac_stream_clear`: clear `RUN` and the interrupt enables,
    /// clear the status bits "to be sure", clear the stripe control.
    #[inline]
    pub fn stop_sd(&mut self) {
        self.update_ctl(SdCtl::RUN.mask() as u8 | SD_INT_MASK, 0);
        self.regs.write(sd::STS, SdSts(SD_INT_MASK));
        self.running = false;
    }

    /// `snd_hdac_stream_start`'s descriptor half: record the wall clock,
    /// set `RUN` and the interrupt enables. The controller enables the
    /// stream's `INTCTL` bit first (`Controller::start_streams`).
    #[inline]
    pub fn start_sd(&mut self, wallclk: u32) {
        self.start_wallclk = wallclk;
        self.update_ctl(0, SdCtl::RUN.mask() as u8 | SD_INT_MASK);
        self.running = true;
    }

    /// Set the stripe control bits (`SD_CTL_3B`), for HDMI streams
    /// (`snd_hdac_get_stream_stripe_ctl`); 0 clears them.
    #[inline]
    pub fn set_stripe(&self, stripe: u8) {
        self.regs.modify(sd::CTL_3B, |v| {
            (v & !regs::SD_CTL_STRIPE_MASK) | (stripe & regs::SD_CTL_STRIPE_MASK)
        });
    }

    /// Acknowledge the stream's interrupt: read `SD_STS`, write the three
    /// interrupt bits back (RW1C), report what was set
    /// (`snd_hdac_bus_handle_stream_irq`).
    #[inline]
    pub fn ack_irq(&self) -> StreamIrq {
        let sts = self.status();
        self.regs.write(sd::STS, SdSts(SD_INT_MASK));
        StreamIrq {
            completed: sts.is_set(SdSts::BCIS),
            fifo_error: sts.is_set(SdSts::FIFOE),
            desc_error: sts.is_set(SdSts::DESE),
        }
    }

    /// This stream's part of an interrupt the controller took
    /// ([`Controller::take_irq`](crate::ctrl::Controller::take_irq) or an
    /// [`IrqHandle`](crate::ctrl::IrqHandle)): if `INTSTS` had this
    /// stream's bit, acknowledge `SD_STS` and say what it held
    /// (`snd_hdac_bus_handle_stream_irq`); otherwise touch nothing.
    /// Needs no `hal`: it neither waits nor logs.
    #[inline]
    pub fn on_irq(&self, irq: Irq) -> Option<StreamIrq> {
        irq.stream(self.info.index).then(|| self.ack_irq())
    }

    // ------------------------------------------------------------------
    // Reset / parameters / setup / cleanup
    // ------------------------------------------------------------------

    /// `snd_hdac_stream_reset`: stop, set `SRST`, wait for it to read set
    /// (300 us), optionally the DMA stop delay, clear `SRST`, wait for it
    /// to read clear, zero the stream's position buffer entry. Linux
    /// ignores both timeouts (`read_poll_timeout_atomic`'s result is
    /// dropped); here they are `Event::Ignored`, and only an all-ones
    /// register fails. Fences on entry and after zeroing the position
    /// entry, as Linux's `writel()` does before the next register write.
    pub async fn reset<H: Sleep + Barrier + Diag, P: DmaBuffer>(
        &mut self,
        hal: &H,
        posbuf: Option<&mut P>,
        t: &Timeouts,
    ) -> Result<()> {
        hal.fence(Fence::DmaWrite);
        self.stop_sd();
        let was_running = self.ctl().is_set(SdCtl::RUN);
        self.update_ctl(0, SdCtl::SRST.mask() as u8);
        let srst = hw::Field::bit(0);
        let r = wait::bit(
            hal,
            Wait::StreamResetSet,
            &self.regs,
            sd::CTL_B,
            srst,
            true,
            t.stream_reset,
        )
        .await;
        gone_or_ignore(hal, Wait::StreamResetSet, r)?;
        if was_running && !self.info.dma_stop_delay.is_zero() {
            hal.sleep(self.info.dma_stop_delay).await;
        }
        self.update_ctl(SdCtl::SRST.mask() as u8, 0);
        let r = wait::bit(
            hal,
            Wait::StreamResetClear,
            &self.regs,
            sd::CTL_B,
            srst,
            false,
            t.stream_reset,
        )
        .await;
        gone_or_ignore(hal, Wait::StreamResetClear, r)?;
        // "reset first position - may not be synced with hw at this time"
        if let Some(pb) = posbuf {
            let off = usize::from(self.info.index) * 8;
            if pb.len() >= off + 4 {
                pb.write_u32_le(off, 0);
                pb.sync_for_device(off, 4);
                hal.fence(Fence::DmaWrite);
            }
        }
        self.prepared = false;
        Ok(())
    }

    /// `snd_hdac_stream_set_params` + `snd_hdac_stream_setup_periods`:
    /// record the geometry and format, clear `SD_BDLPL/U`, build the BDL.
    pub fn set_params(
        &mut self,
        segments: &[Segment],
        geometry: PeriodGeometry,
        format: StreamFormat,
        opts: BdlOptions,
    ) -> Result<u16> {
        if format.bits().is_none() {
            return Err(Invalid::Format.into());
        }
        // "reset BDL address"
        self.regs.write(sd::BDLPL, 0);
        self.regs.write(sd::BDLPU, 0);
        let frags = build_bdl(&mut self.bdl, segments, geometry, opts)?;
        self.bufsize = geometry.buffer_bytes;
        self.period_bytes = geometry.period_bytes;
        self.format = format;
        self.frags = frags;
        self.no_period_wakeup = opts.no_period_wakeup;
        Ok(frags)
    }

    /// `snd_hdac_stream_setup`: clear `RUN`, program the stream tag (and
    /// `TP` when not snooping), `CBL`, `FMT`, `LVI`, `BDLPL/U`, the
    /// interrupt enables, then wait for `SD_FIFOSIZE` to become non-zero
    /// ("Once SDxFMT is set, the controller programs SDxFIFOS") and record
    /// it; a FIFO size timeout is logged, not fatal. The position buffer
    /// enable (`DPLBASE`) is the controller's (`Controller::setup_stream`).
    pub async fn setup<H: Sleep + Barrier + Diag>(&mut self, hal: &H, t: &Timeouts) -> Result<()> {
        if self.frags == 0 {
            return Err(Invalid::PeriodGeometry {
                buffer: self.bufsize,
                period: self.period_bytes,
            }
            .into());
        }
        // The BDL `set_params` wrote is published before the registers
        // that point the engine at it (Linux `writel()`'s barrier).
        hal.fence(Fence::DmaWrite);
        self.stop_sd();
        let mut val = self.ctl();
        val = val.with(SdCtl::STRM, u32::from(self.info.tag));
        if self.info.traffic_priority {
            val = val.with(SdCtl::TP, 1);
        }
        // Writing the dword writes the status byte too: keep its RW1C bits
        // clear so nothing is acknowledged by accident.
        self.regs.write(sd::CTL, SdCtl(val.0 & 0x00ff_ffff));
        self.regs.write(sd::CBL, self.bufsize);
        self.regs.write(sd::FORMAT, self.format);
        self.regs.write(sd::LVI, self.frags - 1);
        let bdl = self.bdl.bus_addr().0;
        self.regs.write(sd::BDLPL, bdl as u32);
        self.regs.write(sd::BDLPU, (bdl >> 32) as u32);
        self.update_ctl(0, SD_INT_MASK);
        // "non-zero" is not one field value, so the probe form (Linux
        // logs "polling SD_FIFOSIZE 0x%04x failed" at debug level and
        // carries on with what it reads).
        let w = &self.regs;
        let polled = wait::until(hal, Wait::FifoSize, t.fifo_size, || {
            let v: u16 = w.read(sd::FIFOSIZE);
            (v & regs::SD_FIFOSIZE_MASK != 0).then_some(v)
        })
        .await;
        self.fifo_size = polled.unwrap_or_else(|_| self.regs.read(sd::FIFOSIZE));
        // "when LPIB delay correction gives a small negative value, we
        // ignore it; currently set the threshold statically to 64 frames"
        let frame_bytes = self.format.frame_bytes().unwrap_or(4);
        self.delay_negative_threshold = if self.period_bytes > 64 * frame_bytes {
            -(64 * frame_bytes).cast_signed()
        } else {
            0
        };
        // "wallclk has 24Mhz clock source": period_frames * 24000 / rate * 1000
        let period_frames = u64::from(self.period_bytes / frame_bytes);
        self.period_wallclk =
            ((period_frames * 24000 / u64::from(self.format.rate().max(1))) * 1000) as u32;
        self.prepared = true;
        Ok(())
    }

    /// `snd_hdac_stream_cleanup`: zero the BDL pointer and control, forget
    /// the geometry.
    pub fn cleanup(&mut self) {
        self.regs.write(sd::BDLPL, 0);
        self.regs.write(sd::BDLPU, 0);
        self.regs.write(sd::CTL, SdCtl(0));
        self.bufsize = 0;
        self.period_bytes = 0;
        self.format = StreamFormat(0);
        self.frags = 0;
        self.prepared = false;
        self.running = false;
    }

    /// `azx_pcm_trigger` sets `insufficient` on every start so the VIA and
    /// AMD position readers know the FIFO has not filled yet.
    #[inline]
    pub(crate) fn mark_started(&mut self) {
        self.insufficient = true;
    }

    // ------------------------------------------------------------------
    // Position
    // ------------------------------------------------------------------

    /// The position buffer entry of this stream (`snd_hdac_stream_get_pos_posbuf`).
    #[inline]
    #[must_use]
    pub fn posbuf_position<P: DmaBuffer>(&self, posbuf: &P) -> u32 {
        let off = usize::from(self.info.index) * 8;
        posbuf.sync_for_cpu(off, 4);
        posbuf.read_u32_le(off)
    }

    /// `azx_get_position`: the DMA position in bytes within the buffer by
    /// the stream's method (an `Undecided` method reads the position
    /// buffer, as Linux's default does), wrapped to 0 at the buffer end,
    /// and the delay in bytes by the delay method. The AMD and VIA
    /// corrections and the LPIB delay need `&mut self` for their
    /// first-period bookkeeping; the LPIB delay disables itself when it
    /// is unstable ("Unstable LPIB ... disabling LPIB delay counting").
    pub fn position<P: DmaBuffer>(&mut self, posbuf: Option<&P>) -> (u32, u32) {
        let mut delay: u32 = 0;
        let mut pos = match self.info.position {
            PositionMethod::Lpib => self.lpib(),
            PositionMethod::Posbuf | PositionMethod::Undecided => {
                posbuf.map_or_else(|| self.lpib(), |p| self.posbuf_position(p))
            }
            PositionMethod::ViaCombo => self.via_position(posbuf),
            PositionMethod::Fifo => {
                let (p, d) = self.fifo_position();
                delay = d;
                p
            }
        };
        if pos >= self.bufsize {
            pos = 0;
        }
        match self.info.delay {
            DelayMethod::None | DelayMethod::FromFifo => {}
            DelayMethod::FromLpib => delay = self.delay_from_lpib(pos),
        }
        (pos, delay)
    }

    /// `azx_get_delay_from_lpib`: the distance between the position buffer
    /// and `LPIB` (the controller's FIFO), in bytes.
    fn delay_from_lpib(&mut self, pos: u32) -> u32 {
        let lpib = self.lpib();
        let mut delay: i64 = match self.info.direction {
            Direction::Playback => i64::from(pos) - i64::from(lpib),
            Direction::Capture => i64::from(lpib) - i64::from(pos),
        };
        if delay < 0 {
            if delay >= i64::from(self.delay_negative_threshold) {
                delay = 0;
            } else {
                delay += i64::from(self.bufsize);
            }
        }
        if delay >= i64::from(self.period_bytes) || delay < 0 {
            // "Unstable LPIB (%d >= %d); disabling LPIB delay counting"
            self.info.delay = DelayMethod::None;
            return 0;
        }
        u32::try_from(delay).unwrap_or(0)
    }

    /// `azx_get_pos_fifo`: `LPIB` corrected by the 32-frame AMD FIFO.
    /// Returns `(position, delay_bytes)`.
    fn fifo_position(&mut self) -> (u32, u32) {
        let pos = self.lpib();
        let frame_bytes = self.format.frame_bytes().unwrap_or(4);
        let mut delay = AMD_FIFO_FRAMES * frame_bytes;
        if self.insufficient {
            if pos < delay {
                delay = pos;
            } else {
                self.insufficient = false;
            }
        }
        let pos = match self.info.direction {
            Direction::Capture => {
                let p = if pos < delay { pos + self.bufsize } else { pos };
                p - delay
            }
            Direction::Playback => pos,
        };
        (pos, delay)
    }

    /// `azx_via_get_position`: `LPIB` for playback; for capture the
    /// position buffer's offset within the period combined with the `LPIB`
    /// corrected by the FIFO size.
    fn via_position<P: DmaBuffer>(&mut self, posbuf: Option<&P>) -> u32 {
        let link_pos = self.lpib();
        if self.info.direction == Direction::Playback || self.period_bytes == 0 {
            return link_pos;
        }
        let dma_pos = posbuf.map_or(0, |p| self.posbuf_position(p));
        let mod_dma_pos = dma_pos % self.period_bytes;
        let fifo = u32::from(self.fifo_size);
        if self.insufficient {
            // "Link position never gather than FIFO size"
            if link_pos <= fifo {
                return 0;
            }
            self.insufficient = false;
        }
        let mini_pos = if link_pos <= fifo {
            self.bufsize + link_pos - fifo
        } else {
            link_pos - fifo
        };
        let mod_mini_pos = mini_pos % self.period_bytes;
        let mod_link_pos = link_pos % self.period_bytes;
        let bound_pos = if mod_link_pos >= fifo {
            link_pos - mod_link_pos
        } else if mod_dma_pos >= mod_mini_pos {
            mini_pos - mod_mini_pos
        } else {
            let b = mini_pos - mod_mini_pos + self.period_bytes;
            if b >= self.bufsize { 0 } else { b }
        };
        bound_pos + mod_dma_pos
    }

    /// The hardware half of `azx_position_ok`, run on a period interrupt
    /// with the current `WALLCLK`: too early if less than 2/3 of a period
    /// of wall clock passed since the start (or last accepted period); with
    /// an undecided position method, decide it now (position buffer unless
    /// it reads 0 or all ones, then `LPIB`; `count_lpib_delay` enables the
    /// LPIB delay with the position buffer); if less than 5/4 period passed
    /// and the position sits in the second half of a period, the interrupt
    /// came before the data moved: `Retry` when `bdl_pos_adj` is in use,
    /// `TooEarly` otherwise. On `Ok` the start wall clock advances. The
    /// ALSA `hw_ptr` comparison that follows in Linux belongs to the
    /// caller's ring accounting.
    pub fn position_ok<P: DmaBuffer>(
        &mut self,
        wallclk_now: u32,
        posbuf: Option<&P>,
        count_lpib_delay: bool,
        bdl_pos_adj: bool,
    ) -> PositionVerdict {
        let wallclk = wallclk_now.wrapping_sub(self.start_wallclk);
        if wallclk < (self.period_wallclk / 3) * 2 {
            return PositionVerdict::TooEarly;
        }
        if self.info.position == PositionMethod::Undecided {
            let pos = posbuf.map_or(0, |p| self.posbuf_position(p));
            if pos == 0 || pos == u32::MAX {
                // "Invalid position buffer, using LPIB read method instead."
                self.info.position = PositionMethod::Lpib;
                self.info.delay = DelayMethod::None;
            } else {
                self.info.position = PositionMethod::Posbuf;
                if count_lpib_delay {
                    self.info.delay = DelayMethod::FromLpib;
                }
            }
        }
        let (pos, _) = self.position(posbuf);
        if self.period_bytes == 0 {
            return PositionVerdict::TooEarly;
        }
        if wallclk < (self.period_wallclk / 4) * 5
            && pos % self.period_bytes > self.period_bytes / 2
        {
            return if bdl_pos_adj {
                PositionVerdict::Retry
            } else {
                PositionVerdict::TooEarly
            };
        }
        self.start_wallclk = self.start_wallclk.wrapping_add(wallclk);
        PositionVerdict::Ok
    }

    /// Give the BDL memory back.
    pub fn into_buffer(self) -> D {
        self.bdl
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::Error;
    use hw::BusAddr;
    use hw::dma::HostDma;
    use std::vec;
    use std::vec::Vec;

    fn entries(buf: &HostDma<Vec<u8>>, n: u16) -> Vec<BdlEntry> {
        (0..usize::from(n))
            .map(|i| {
                let mut b = [0u8; 16];
                b.copy_from_slice(&buf.bytes()[i * 16..i * 16 + 16]);
                BdlEntry::from_le_bytes(b)
            })
            .collect()
    }

    #[test]
    fn layout_and_tags() {
        let l = StreamLayout {
            capture_streams: 4,
            playback_streams: 4,
            bidir_streams: 0,
            separate_tags: false,
        };
        assert_eq!(l.num_streams(), 8);
        assert_eq!(l.direction(3), Direction::Capture);
        assert_eq!(l.direction(4), Direction::Playback);
        assert_eq!(l.tag(4), 5);
        assert_eq!(l.index_of(Direction::Playback, 0), Some(4));
        assert_eq!(l.index_of(Direction::Capture, 4), None);
        let s = StreamLayout {
            separate_tags: true,
            ..l
        };
        assert_eq!(s.tag(4), 1);
        assert_eq!(s.tag(0), 1);
        assert_eq!(s.tag(7), 4);
    }

    #[test]
    fn geometry_checks() {
        assert_eq!(
            PeriodGeometry {
                buffer_bytes: 8192,
                period_bytes: 4096
            }
            .check(),
            Ok(2)
        );
        assert!(
            PeriodGeometry {
                buffer_bytes: 8192,
                period_bytes: 8192
            }
            .check()
            .is_err()
        );
        assert!(
            PeriodGeometry {
                buffer_bytes: 8192,
                period_bytes: 3000
            }
            .check()
            .is_err()
        );
        assert!(
            PeriodGeometry {
                buffer_bytes: 1024,
                period_bytes: 64
            }
            .check()
            .is_err()
        );
        assert!(
            PeriodGeometry {
                buffer_bytes: 128 * 40,
                period_bytes: 128
            }
            .check()
            .is_err()
        );
    }

    #[test]
    fn pos_adj_arithmetic() {
        // ICH default 1 frame at 48 kHz stereo 16-bit: 1 frame = 4 bytes.
        assert_eq!(bdl_pos_adj_bytes(1, 48000, 4, 4096), 4);
        // 44.1 kHz: ceil(1*44100/48000)=1 -> 1 frame.
        assert_eq!(bdl_pos_adj_bytes(1, 44100, 4, 4096), 4);
        // 32 frames at 96 kHz: ceil(32*96000/48000)=64 -> roundup(64,32)=64 frames = 256 bytes.
        assert_eq!(bdl_pos_adj_bytes(32, 96000, 4, 4096), 256);
        // 32 frames at 44.1k: ceil(29.4)=30 -> roundup 32 -> 128 bytes.
        assert_eq!(bdl_pos_adj_bytes(32, 44100, 4, 4096), 128);
        assert_eq!(bdl_pos_adj_bytes(0, 48000, 4, 4096), 0);
        // Too big adjustment -> 0.
        assert_eq!(bdl_pos_adj_bytes(32, 48000, 4, 128), 0);
    }

    #[test]
    fn bdl_two_periods_one_segment() {
        let mut bdl = HostDma::new(vec![0u8; 4096], BusAddr(0x1000));
        let segs = [Segment::new(BusAddr(0x10_0000), 8192)];
        let g = PeriodGeometry {
            buffer_bytes: 8192,
            period_bytes: 4096,
        };
        let n = build_bdl(&mut bdl, &segs, g, BdlOptions::default()).unwrap();
        assert_eq!(n, 2);
        assert_eq!(
            entries(&bdl, n),
            [
                BdlEntry::new(0x10_0000, 4096, true),
                BdlEntry::new(0x10_1000, 4096, true)
            ]
        );
        // With pos_adj 4 bytes: first entry 4 bytes IOC, then 4096 IOC, then 4092 no IOC.
        let n = build_bdl(
            &mut bdl,
            &segs,
            g,
            BdlOptions {
                pos_adj_bytes: 4,
                ..BdlOptions::default()
            },
        )
        .unwrap();
        assert_eq!(n, 3);
        assert_eq!(
            entries(&bdl, n),
            [
                BdlEntry::new(0x10_0000, 4, true),
                BdlEntry::new(0x10_0004, 4096, true),
                BdlEntry::new(0x10_1004, 4092, false)
            ]
        );
    }

    #[test]
    fn bdl_segments_and_4k() {
        let mut bdl = HostDma::new(vec![0u8; 4096], BusAddr(0x1000));
        let segs = [
            Segment::new(BusAddr(0x10_0000), 4096),
            Segment::new(BusAddr(0x20_0000), 2048),
            Segment::new(BusAddr(0x30_0000), 2048),
        ];
        let g = PeriodGeometry {
            buffer_bytes: 8192,
            period_bytes: 2048,
        };
        let n = build_bdl(&mut bdl, &segs, g, BdlOptions::default()).unwrap();
        assert_eq!(n, 4);
        assert_eq!(
            entries(&bdl, n),
            [
                BdlEntry::new(0x10_0000, 2048, true),
                BdlEntry::new(0x10_0800, 2048, true),
                BdlEntry::new(0x20_0000, 2048, true),
                BdlEntry::new(0x30_0000, 2048, true)
            ]
        );
        // Period straddling segments: 3 periods of 2730 would not divide; use 4096/1024.
        let g = PeriodGeometry {
            buffer_bytes: 8192,
            period_bytes: 4096,
        };
        let n = build_bdl(&mut bdl, &segs, g, BdlOptions::default()).unwrap();
        assert_eq!(n, 3);
        assert_eq!(
            entries(&bdl, n),
            [
                BdlEntry::new(0x10_0000, 4096, true),
                BdlEntry::new(0x20_0000, 2048, false),
                BdlEntry::new(0x30_0000, 2048, true)
            ]
        );
        // 4K boundary: a 6144-byte period from a contiguous segment splits at 4 KiB.
        let segs = [Segment::new(BusAddr(0x10_0000), 12288)];
        let g = PeriodGeometry {
            buffer_bytes: 12288,
            period_bytes: 6144,
        };
        let n = build_bdl(
            &mut bdl,
            &segs,
            g,
            BdlOptions {
                align_4k: true,
                ..BdlOptions::default()
            },
        )
        .unwrap();
        assert_eq!(n, 4);
        assert_eq!(
            entries(&bdl, n),
            [
                BdlEntry::new(0x10_0000, 4096, false),
                BdlEntry::new(0x10_1000, 2048, true),
                BdlEntry::new(0x10_1800, 2048, false),
                BdlEntry::new(0x10_2000, 4096, true)
            ]
        );
        // no_period_wakeup: no IOC anywhere.
        let n = build_bdl(
            &mut bdl,
            &segs,
            g,
            BdlOptions {
                no_period_wakeup: true,
                pos_adj_bytes: 4,
                ..BdlOptions::default()
            },
        )
        .unwrap();
        assert_eq!(n, 2);
        assert!(entries(&bdl, n).iter().all(|e| !e.ioc));
    }

    #[test]
    fn bdl_errors() {
        let mut bdl = HostDma::new(vec![0u8; 32], BusAddr(0x1000));
        let segs = [Segment::new(BusAddr(0x10_0000), 8192)];
        let g = PeriodGeometry {
            buffer_bytes: 8192,
            period_bytes: 2048,
        };
        assert_eq!(
            build_bdl(&mut bdl, &segs, g, BdlOptions::default()),
            Err(Error::Invalid(Invalid::TooManyBdlEntries))
        );
        let mut bdl = HostDma::new(vec![0u8; 4096], BusAddr(0x1000));
        let short = [Segment::new(BusAddr(0x10_0000), 4096)];
        assert_eq!(
            build_bdl(&mut bdl, &short, g, BdlOptions::default()),
            Err(Error::Invalid(Invalid::SegmentsTooShort {
                need: 8192,
                have: 4096
            }))
        );
        let misaligned = [Segment::new(BusAddr(0x10_0002), 8192)];
        assert_eq!(
            build_bdl(&mut bdl, &misaligned, g, BdlOptions::default()),
            Err(Error::Invalid(Invalid::SegmentMisaligned))
        );
    }
}
