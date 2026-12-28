//! Channel and stream words of `configure_vc()`, `configure_dt()` and
//! `configure_global_configs()` in `tpg_hw_v_1_4.c`.

use crate::{Invalid, Result, Slot, Unsupported};
use csi2::{Lanes, Phy, Raw};
use hw::{
    Bound,
    time::{ms, us},
};

/// How the channels share the link (`vc_dt_pattern_id`).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Interleave {
    /// Whole frames in turn.
    #[default]
    Frame,
    /// Lines in turn.
    Line,
    /// Staggered exposures.
    Shdr,
    /// Sparse focus pixel lines.
    SparsePd,
    /// Both.
    ShdrSparsePd,
}

/// One virtual channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel {
    /// Channel number, 0 to 63 (`vc_num`, below the frame packet bits).
    pub vc: u8,
    /// One to four data types, in consecutive slots.
    pub streams: [Option<Slot>; 4],
    /// Horizontal blanking in clocks.
    pub hbi: u32,
    /// Vertical blanking in lines.
    pub vbi: u32,
    /// Line skip pattern.
    pub skip: u32,
    /// Frames to send. Zero follows the vendor default and does not stop.
    pub frames: u16,
    /// Lower half of the picture carries the reversed bars.
    pub split_bars: bool,
    /// Quad Bayer mosaic instead of plain Bayer.
    pub quad: bool,
    /// Frames between bar rotations, 6 bits.
    pub rotate: u8,
    /// Line offsets per exposure, `shdr_line_offset0` and `1`.
    pub shdr_lines: [u16; 2],
}
impl Channel {
    /// One stream with moderate blanking, plain bars and free running.
    #[must_use]
    pub const fn new(vc: u8, first: Slot) -> Self {
        Self {
            vc,
            streams: [Some(first), None, None, None],
            hbi: 500,
            vbi: 600,
            skip: 0,
            frames: 0,
            split_bars: false,
            quad: false,
            rotate: 0,
            shdr_lines: [0x6c; 2],
        }
    }
}

/// Waits for the generator.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// `CAM_TPG_HW_WAIT_TIMEOUT`: registers taken over after an update.
    pub update: Bound,
}
impl Timeouts {
    /// Linux waits for an interrupt, so the interval is this driver's.
    pub const LINUX: Self = Self {
        update: Bound::new(ms(100), us(100)),
    };
}

/// The whole program.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Phase mode and lane count.
    pub lanes: Lanes,
    /// One to four channels with distinct numbers, in consecutive slots.
    pub channels: [Option<Channel>; 4],
    /// Sharing of the link.
    pub interleave: Interleave,
    /// `async_mode_min_hbi`.
    pub min_hbi: u16,
    /// Pseudo-random start state.
    pub seed: u32,
    /// Waits.
    pub timeouts: Timeouts,
}
impl Config {
    /// A single channel.
    #[must_use]
    pub const fn new(lanes: Lanes, first: Channel) -> Self {
        Self {
            lanes,
            channels: [Some(first), None, None, None],
            interleave: Interleave::Frame,
            min_hbi: 0x0a,
            seed: 0x1234_5678,
            timeouts: Timeouts::LINUX,
        }
    }

    /// Validate and encode everything before touching the device.
    pub fn plan(&self) -> Result<Plan> {
        if self.seed == 0 {
            return Err(Invalid::Seed.into());
        }
        if !self.timeouts.update.is_paced() {
            return Err(Invalid::Interval.into());
        }
        let mut plan = Plan {
            ctrl: 0,
            count: 0,
            channels: [ChannelWords::default(); 4],
        };
        let mut seen = 0u64;
        for (i, slot) in self.channels.iter().enumerate() {
            let Some(c) = slot else { continue };
            if c.vc > 63 {
                return Err(Invalid::Channel(c.vc).into());
            }
            if i != plan.count || seen & (1 << c.vc) != 0 {
                return Err(Invalid::Slots.into());
            }
            seen |= 1 << c.vc;
            plan.channels[i] = ChannelWords::encode(c, i)?;
            plan.count += 1;
        }
        if plan.count == 0 {
            return Err(Invalid::Slots.into());
        }
        plan.ctrl = ((plan.count as u32 - 1) << 30)
            | (u32::from(self.lanes.count() - 1) << 4)
            | ((self.interleave as u32) << 6)
            | (u32::from(self.lanes.phy() == Phy::Cphy) << 3)
            | (u32::from(self.min_hbi) << 16);
        if self.min_hbi >= 1 << 14 {
            return Err(Invalid::Blanking.into());
        }
        Ok(plan)
    }
}

/// Geometry, data type and payload words of one stream.
// linux: configure_dt()
pub fn stream_words(s: &Slot) -> Result<[u32; 3]> {
    let code = match s.raw {
        Raw::Bits8 => 1u32,
        Raw::Bits10 => 2,
        Raw::Bits12 => 3,
        Raw::Bits14 => 4,
        Raw::Bits16 => 5,
        other => return Err(Unsupported::Format(other.bits()).into()),
    };
    if s.height == 0 || s.raw.word_count(u32::from(s.width)).is_none() {
        return Err(Invalid::Geometry.into());
    }
    Ok([
        (u32::from(s.width) << 16) | u32::from(s.height),
        u32::from(s.raw.dt().bits()),
        (code << 28) | s.pattern.word(),
    ])
}

/// Register words of one channel slot.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct ChannelWords {
    /// `VC_CFG0`.
    pub cfg: u32,
    /// `VC_COLOR_BARS_CFG`.
    pub bars: u32,
    /// Blanking and skip words.
    pub timing: [u32; 3],
    /// Data type words, `streams` rows of them valid.
    pub dt: [[u32; 3]; 4],
    /// Number of data types.
    pub streams: usize,
    /// Gain and line offsets, for channel slots above zero.
    pub shdr: Option<[u32; 2]>,
}
impl ChannelWords {
    // linux: configure_vc()
    fn encode(c: &Channel, slot: usize) -> Result<Self> {
        if c.rotate > 0x3f {
            return Err(Invalid::Blanking.into());
        }
        let mut w = Self::default();
        let mut types = 0u64;
        for (i, s) in c.streams.iter().enumerate() {
            let Some(s) = s else { continue };
            let bit = 1u64 << s.raw.dt().bits();
            if i != w.streams || types & bit != 0 {
                return Err(Invalid::Slots.into());
            }
            types |= bit;
            w.dt[i] = stream_words(s)?;
            w.streams += 1;
        }
        if w.streams == 0 {
            return Err(Invalid::Slots.into());
        }
        w.cfg = (u32::from(c.frames) << 16) | ((w.streams as u32 - 1) << 8) | u32::from(c.vc);
        w.bars =
            (u32::from(c.quad) << 3) | (u32::from(c.split_bars) << 4) | (u32::from(c.rotate) << 8);
        w.timing = [c.hbi, c.vbi, c.skip];
        if slot > 0 {
            let lines = |n: u16| {
                (slot as u32)
                    .checked_mul(u32::from(n))
                    .filter(|v| *v <= 0xffff)
                    .ok_or(Invalid::Blanking)
            };
            let [a, b] = c.shdr_lines;
            // `VC1_GAIN`, with `shdr_offset_num_batch` at its default zero.
            w.shdr = Some([0x100, lines(a)? | (lines(b)? << 16)]);
        }
        Ok(w)
    }
}

/// Encoded program.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// `CTRL`.
    pub ctrl: u32,
    /// Used channel slots.
    pub count: usize,
    /// Channel slots.
    pub channels: [ChannelWords; 4],
}
