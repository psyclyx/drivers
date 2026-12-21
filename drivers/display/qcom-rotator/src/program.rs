//! R3 direct and register DMA command construction. Only the driver
//! generates operations. Command RAM offsets are in dwords while every
//! register address inside a packet is a byte offset from MDSS.
//! linux: sde_rotator_r3.c setup_fetchengine, setup_wbengine,
//! setup_timestamp_packet and start_regdma.
use crate::{
    Capabilities, Client, Config, Field, Format, Invalid, Job, Mode, Pixel, Queue, Result,
    regs as r,
};
use blit::Planes;
use hw::{Barrier, Fence, Mmio, Reg};
use scanout::Rect;

/// Number of slots in the two command RAM banks together.
pub const SLOTS: usize = 16;
/// Dwords reserved per operation, including the timestamp packet.
pub const WORDS: usize = 128;
const WRITE: u32 = 1 << 28;
const MODIFY: u32 = 2 << 28;
const BLOCK: u32 = 4 << 28;
pub(crate) const MASK: u16 = 0xfff;

/// Only one compiler can produce one of these segments.
pub(crate) struct Program {
    data: [u32; WORDS],
    used: usize,
    split: usize,
}
/// Data-dependent inputs after the driver's geometric and DMA checks.
pub(crate) struct Request<'a> {
    pub(crate) protected: bool,
    pub(crate) job: &'a Job,
    pub(crate) source: Planes,
    pub(crate) destination: Planes,
    pub(crate) scale: u8,
    pub(crate) completion: Stamp,
}
#[derive(Debug, Clone, Copy)]
pub(crate) struct Stamp {
    pub(crate) queue: Queue,
    pub(crate) sequence: u16,
    pub(crate) scratch: u32,
}
#[inline]
pub(crate) const fn descriptor(
    offset: usize,
    words: usize,
    sequence: u16,
    interrupt: bool,
    inline: bool,
) -> u32 {
    let irq = if interrupt {
        ((sequence as u32 & 1) + 1) << 30
    } else {
        0
    };
    irq | ((inline as u32) << 27) | ((words as u32) << 14) | offset as u32
}
#[inline]
const fn size(r: Rect) -> u32 {
    r.width() | (r.height() << 16)
}
#[inline]
const fn xy(r: Rect) -> u32 {
    r.x1.cast_unsigned() | (r.y1.cast_unsigned() << 16)
}
#[inline]
const fn stride(v: [u32; 4]) -> [u32; 2] {
    [v[0] | (v[1] << 16), v[2] | (v[3] << 16)]
}
fn ubwc(cfg: &Config) -> u32 {
    u32::from(cfg.swizzle)
        | (u32::from(cfg.highest_bank) << 4)
        | (u32::from(cfg.minimum_access) << 8)
}
impl Program {
    fn append(&mut self, words: &[u32]) -> Result<()> {
        let slot = self
            .data
            .get_mut(self.used..self.used + words.len())
            .ok_or(Invalid::Program)?;
        slot.copy_from_slice(words);
        self.used += words.len();
        Ok(())
    }
    #[inline]
    fn write(&mut self, reg: Reg<u32>, word: u32) -> Result<()> {
        self.append(&[WRITE | reg.offset as u32, word])
    }
    #[inline]
    fn modify(&mut self, reg: Reg<u32>, keep: u32, word: u32) -> Result<()> {
        self.append(&[MODIFY | reg.offset as u32, keep, word])
    }
    #[inline]
    fn block(&mut self, reg: Reg<u32>, words: &[u32]) -> Result<()> {
        self.append(&[BLOCK | reg.offset as u32, words.len() as u32])?;
        self.append(words)
    }
    fn qos(&mut self, f: Format, c: Client, write: bool) -> Result<()> {
        let (cdp, req, danger, safe) = if write {
            (
                r::WB_CDP_CNTL,
                r::WB_CREQ_LUT_0,
                r::WB_DANGER_LUT,
                r::WB_SAFE_LUT,
            )
        } else {
            (
                r::SSPP_CDP_CNTL,
                r::SSPP_CREQ_LUT_0,
                r::SSPP_DANGER_LUT,
                r::SSPP_SAFE_LUT,
            )
        };
        let control = if c.prefetch {
            9 | (u32::from(f.compressed()) << 1) | (u32::from(f.modifier.tiled()) << 2)
        } else {
            0
        };
        self.write(cdp, control)?;
        if let Some(lut) = c.request {
            self.block(req, &lut)?;
        }
        if let Some(lut) = c.danger {
            self.write(danger, lut)?;
        }
        if let Some(lut) = c.safe {
            self.write(safe, lut)?;
        }
        Ok(())
    }

    fn source(
        &mut self,
        caps: Capabilities,
        cfg: &Config,
        op: &Request<'_>,
        client: Client,
    ) -> Result<()> {
        let job = op.job;
        let input = job.source.format;
        let cfg_src = input.packing(false)?;
        let shape = size(job.source.crop);
        let origin = xy(job.source.crop);
        let mut addr = op.source.segments.map(|s| s.addr.0 as u32);
        let mut pitch = op.source.pitch;
        if job.field != Field::Frame {
            for i in 0..4 {
                // Every plane was checked to contain complete field pairs.
                if job.field == Field::Odd {
                    addr[i] = addr[i].checked_add(pitch[i]).ok_or(Invalid::Geometry)?;
                }
                pitch[i] *= 2;
            }
        }
        let [lo, hi] = stride(pitch);
        let format = cfg_src.format | (u32::from(job.transform.rotate) << 11);
        let mode = (1 << 31)
            | (u32::from(job.transform.reflect_y) << 14)
            | (u32::from(job.transform.reflect_x) << 13)
            | u32::from(cfg_src.compressed);
        self.block(
            r::SSPP_SRC_SIZE,
            &[
                shape,
                0,
                origin,
                shape,
                origin,
                addr[0],
                addr[1],
                addr[2],
                addr[3],
                lo,
                hi,
                0,
                format,
                cfg_src.pattern,
                mode,
            ],
        )?;
        let fetch = 0x87
            | (u32::from(cfg.highest_bank) << 18)
            | (u32::from(input.pixel == Pixel::Tp10) << 17)
            | (u32::from(op.scale == 1) << 15);
        self.write(r::SSPP_FETCH_CONFIG, fetch)?;
        match caps.ubwc() {
            2 => self.write(r::SSPP_UBWC_STATIC_CTRL, ubwc(cfg))?,
            3 | 4 => self.write(r::SSPP_UBWC_STATIC_CTRL, 1 << 30)?,
            _ => (),
        }
        self.write(
            r::SSPP_SRC_ADDR_SW_STATUS,
            if op.protected { 15 } else { 0 },
        )?;
        self.qos(input, client, false)
    }

    fn destination(
        &mut self,
        caps: Capabilities,
        cfg: &Config,
        op: &Request<'_>,
        client: Client,
    ) -> Result<()> {
        let job = op.job;
        let out = job.destination;
        let dst = out.format.packing(true)?;
        if dst.format & (1 << 14) != 0 {
            self.write(r::WB_DST_ALPHA_X_VALUE, 0)?;
        }
        let [a, b, c, d] = op.destination.segments.map(|s| s.addr.0 as u32);
        let [lo, hi] = stride(op.destination.pitch);
        self.block(
            r::WB_DST_FORMAT,
            &[
                dst.format,
                u32::from(dst.compressed),
                dst.pattern,
                a,
                b,
                c,
                d,
                lo,
                hi,
            ],
        )?;
        self.write(r::WB_OUT_IMG_SIZE, out.width | (out.height << 16))?;
        self.write(r::WB_OUT_SIZE, size(out.crop))?;
        self.write(r::WB_OUT_XY, xy(out.crop))?;
        self.write(r::WB_DST_ADDR_SW_STATUS, u32::from(op.protected))?;
        self.write(r::ROTTOP_DNSC, u32::from(op.scale) * 0x0001_0001)?;
        let whole = !caps.legacy()
            && !dst.compressed
            && out.crop.width() == out.width
            && op.destination.pitch.iter().all(|p| p.is_multiple_of(32));
        self.write(
            r::WB_DST_WRITE_CONFIG,
            (u32::from(whole) << 10) | (u32::from(cfg.highest_bank) << 8),
        )?;
        if caps.ubwc() == 2 {
            self.write(r::WB_UBWC_STATIC_CTRL, ubwc(cfg))?;
        }
        if caps.inline() {
            let cache = job.inline.map_or(0, |i| {
                (1 << 15) | (u32::from(i.slice) << 8) | if i.writeback { 5 } else { 0 }
            });
            self.write(r::WB_SYS_CACHE_MODE, cache)?;
        }
        let mode = 1
            | (u32::from(job.transform.rotate) << 1)
            | job
                .inline
                .map_or(0, |i| (1 << 4) | (u32::from(i.headroom) << 8));
        self.write(r::ROTTOP_OP_MODE, mode)?;
        self.qos(out.format, client, true)?;
        self.write(r::WB_TRAFFIC_SHAPER_WR_CLIENT, job.shaper())
    }

    // Before hardware counters, a second one-pixel solid fill advances
    // the queue's timestamp only after the real picture has retired.
    fn timestamp(&mut self, stamp: Stamp, cfg: &Config, protected: bool) -> Result<()> {
        let value = u32::from(stamp.sequence);
        let one = 0x0001_0001;
        self.block(r::SSPP_SRC_SIZE, &[one, 0, 0, one, 0, stamp.scratch])?;
        self.write(r::SSPP_SRC_YSTRIDE, 4)?;
        self.block(
            r::SSPP_SRC_FORMAT,
            &[0x0040_37ff, 0x0302_0100, 1 << 31, value],
        )?;
        // linux: setup_timestamp_packet. The synthetic fill always
        // addresses ordinary DMA, even across a camera SID switch.
        if protected {
            self.write(r::SSPP_SRC_ADDR_SW_STATUS, 0)?;
            self.write(r::WB_DST_ADDR_SW_STATUS, 0)?;
        }
        self.block(
            r::WB_DST_FORMAT,
            &[0x0000_37ff, 0, 0x0302_0100, stamp.scratch],
        )?;
        self.write(r::WB_DST_YSTRIDE, 4)?;
        self.write(r::WB_OUT_SIZE, one)?;
        self.write(r::WB_OUT_IMG_SIZE, one)?;
        self.write(r::WB_OUT_XY, 0)?;
        self.write(r::WB_DST_WRITE_CONFIG, u32::from(cfg.highest_bank) << 8)?;
        self.write(r::ROTTOP_DNSC, 0)?;
        self.write(r::ROTTOP_OP_MODE, 1)?;
        let shift = stamp.queue.index() * 12;
        self.modify(
            r::SSPP_TPG_PATTERN_GEN_INIT_VAL,
            !(0xfff << shift),
            value << shift,
        )?;
        self.write(r::ROTTOP_START_CTRL, 1)
    }
    pub(crate) fn compile(caps: Capabilities, cfg: &Config, op: &Request<'_>) -> Result<Self> {
        let mut p = Self {
            data: [0; WORDS],
            used: 0,
            split: 0,
        };
        let inline = op.job.inline;
        let start = inline.map_or(1, |i| (i.trigger as u32) << 4);
        let qos = if inline.is_some() {
            cfg.inline
        } else {
            cfg.offline
        };
        if caps.inline() {
            p.write(
                r::ROTTOP_START_CTRL,
                if inline.is_some() { start } else { 0 },
            )?;
        }
        p.source(caps, cfg, op, qos.input)?;
        p.destination(caps, cfg, op, qos.output)?;
        if cfg.mode == Mode::Direct {
            p.write(r::ROTTOP_INTR_CLEAR, 1)?;
            p.write(r::ROTTOP_INTR_EN, 1)?;
        } else if caps.counters() {
            let bit = 1 << op.completion.queue.index();
            p.modify(r::ROT_CNTR_CTRL, !bit, bit)?;
        }
        p.write(r::ROTTOP_START_CTRL, start)?;
        p.split = p.used;
        if cfg.mode == Mode::RegisterDma && !caps.counters() && inline.is_none() {
            p.timestamp(op.completion, cfg, op.protected)?;
        }
        Ok(p)
    }

    /// Replay only private WRITE and incrementing BLOCK operations.
    /// Direct mode never emits MODIFY.
    pub(crate) fn direct<M: Mmio, B: Barrier + ?Sized>(&self, m: &M, b: &B) -> Result<()> {
        let mut iter = self.data[..self.used].iter().copied();
        while let Some(cmd) = iter.next() {
            let reg = Reg::<u32>::new((cmd & 0xfffff) as usize);
            let word = iter.next().ok_or(Invalid::Program)?;
            match cmd >> 28 {
                1 => {
                    if reg == r::ROTTOP_START_CTRL {
                        b.fence(Fence::DmaWrite);
                    }
                    m.write(reg, word);
                }
                4 => {
                    for i in 0..word as usize {
                        m.write(reg.at(i, 4), iter.next().ok_or(Invalid::Program)?);
                    }
                }
                _ => return Err(Invalid::Program.into()),
            }
        }
        Ok(())
    }
    /// Submit one or two descriptors after publishing the complete list.
    pub(crate) fn dispatch<M: Mmio, B: Barrier + ?Sized>(
        &self,
        m: &M,
        b: &B,
        stamp: Stamp,
        inline: bool,
    ) {
        let offset = stamp.queue.slot(stamp.sequence) * WORDS;
        for (i, &word) in self.data[..self.used].iter().enumerate() {
            m.write(r::REGDMA_CMD_RAM.at(offset + i, 4), word);
        }
        let submit = r::REGDMA_QUEUE_SUBMIT.at(stamp.queue.index(), 8);
        let extra = self.used - self.split;
        b.fence(Fence::DmaWrite);
        m.write(
            submit,
            descriptor(offset, self.split, stamp.sequence, extra == 0, inline),
        );
        if extra != 0 {
            b.fence(Fence::DmaWrite);
            m.write(
                submit,
                descriptor(offset + self.split, extra, stamp.sequence, true, false),
            );
        }
    }
}
