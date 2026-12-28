//! Path tables and register words.

use crate::regs as r;
use crate::{Error, Invalid, Result, Unsupported};
use csi2::{DataType, Lanes, PacketId, Phy, Raw};
use hw::{Bound, Reg, time::ms, time::us};

/// Which decoder this is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variant {
    /// `qcom,csid1080`: three IPP contexts, PPP and five RDI.
    Full,
    /// `qcom,csid-lite1080`: one IPP and four RDI.
    Lite,
}

/// One output of the decoder.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Path {
    /// Image pixel path, context 0.
    Ipp0,
    /// Image pixel path, context 1.
    Ipp1,
    /// Image pixel path, context 2.
    Ipp2,
    /// Phase detection pixel path.
    Ppp,
    /// Raw path 0.
    Rdi0,
    /// Raw path 1.
    Rdi1,
    /// Raw path 2.
    Rdi2,
    /// Raw path 3.
    Rdi3,
    /// Raw path 4.
    Rdi4,
}
impl Path {
    /// Every path in table order.
    pub const ALL: [Self; 9] = [
        Self::Ipp0,
        Self::Ipp1,
        Self::Ipp2,
        Self::Ppp,
        Self::Rdi0,
        Self::Rdi1,
        Self::Rdi2,
        Self::Rdi3,
        Self::Rdi4,
    ];
    /// This path alone.
    #[must_use]
    pub const fn flag(self) -> Paths {
        Paths(1 << self as u8)
    }
    /// A raw data path.
    #[must_use]
    pub const fn is_raw(self) -> bool {
        self as u8 >= Self::Rdi0 as u8
    }
}

/// A set of paths, bit n for `Path::ALL[n]`.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Paths(pub u16);
impl Paths {
    /// No path.
    pub const NONE: Self = Self(0);
    /// Union.
    #[must_use]
    pub const fn with(self, p: Path) -> Self {
        Self(self.0 | p.flag().0)
    }
    /// Contains the path.
    #[must_use]
    pub const fn has(self, p: Path) -> bool {
        self.0 & p.flag().0 != 0
    }
    /// Contains every path of `o`.
    #[must_use]
    pub const fn contains(self, o: Self) -> bool {
        self.0 & o.0 == o.0
    }
    /// Nothing in the set.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }
}

/// Where a path lives and which bits belong to it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Row {
    /// Base of its register block.
    pub base: usize,
    /// Its status word; enable and acknowledgement follow.
    pub irq: usize,
    /// Its bit in the summary status.
    pub top: u32,
    /// Its bit in the RUP and AUP commands.
    pub update: u32,
    /// Start mode bits that stay set in the control word.
    pub start: u32,
    /// Errors that end the path's stream.
    pub fatal: u32,
}
impl Row {
    /// A register of the block.
    #[must_use]
    pub const fn reg(&self, rel: Reg<u32>) -> Reg<u32> {
        Reg::new(self.base + rel.offset)
    }
    /// Status (0), enable (1) or acknowledgement (2).
    #[must_use]
    pub const fn irq(&self, n: usize) -> Reg<u32> {
        Reg::new(self.irq + 4 * n)
    }
}

impl Variant {
    /// The row of a path, `None` when the variant lacks it.
    #[must_use]
    pub const fn row(self, p: Path) -> Option<Row> {
        let n = p as usize;
        let (base, irq, top, update) = match (self, p) {
            (Self::Full, Path::Ipp0 | Path::Ipp1 | Path::Ipp2) => (
                [0xc00, 0x1000, 0x1400][n],
                0x1e4 + 0x10 * n,
                1 << (8 + n),
                1 << n,
            ),
            (Self::Lite, Path::Ipp0) => (0xc00, 0x1e4, 1 << 8, 1),
            (Self::Full, Path::Ppp) => (0x3000, 0x1d0, 1 << 4, 1 << 16),
            (Self::Lite, Path::Ipp1 | Path::Ipp2 | Path::Ppp | Path::Rdi4) => return None,
            (_, Path::Rdi0 | Path::Rdi1 | Path::Rdi2 | Path::Rdi3 | Path::Rdi4) => {
                let i = n - Path::Rdi0 as usize;
                let first = match self {
                    Self::Full => 0x5400,
                    Self::Lite => 0x3000,
                };
                (
                    first + 0x200 * i,
                    0x224 + 0x10 * i,
                    1 << (16 + i),
                    1 << (8 + i),
                )
            }
        };
        Some(Row {
            base,
            irq,
            top,
            update,
            // `start_master_sel_val` of the PPP row applies to a started
            // master or slave only; every path here starts by itself.
            start: 0,
            fatal: match self {
                Self::Full => 0x2c1c_6001,
                // Illegal data type switches are fatal here, too.
                Self::Lite => 0x2c1c_6081,
            },
        })
    }
    /// Position of the sensor mode bank bit (`mup_shift_val`).
    #[must_use]
    pub const fn bank_shift(self) -> u32 {
        match self {
            Self::Full => 4,
            Self::Lite => 28,
        }
    }
    /// Errors of the second summary: late vote and line buffer conflict, or
    /// the blanking error of the lite variant.
    #[must_use]
    pub const fn top2_errors(self) -> u32 {
        match self {
            Self::Full => 0x18,
            Self::Lite => 0x20,
        }
    }
}

/// Sender of the packets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// CSIPHY by its zero-based number.
    Phy(u8),
    /// Test pattern generator 0, 1 or 2.
    Generator(u8),
}

/// Decode format of a sample depth (`cam_ife_csid_get_format_rdi()`).
pub(crate) const fn decode(raw: Raw) -> Result<u32> {
    Ok(match raw.bits() {
        6 => 0,
        8 => 1,
        10 => 2,
        12 => 3,
        14 => 4,
        16 => 5,
        20 => 6,
        bits => return Err(Error::Unsupported(Unsupported::Format(bits))),
    })
}

/// How a raw path hands samples to the write master.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Output {
    /// CSI-2 packing kept.
    Packed,
    /// One sample per 8, 16 or 32 bit container, right-aligned.
    Plain,
    /// The same, left-aligned. The full front end's write masters expect
    /// this when they pack the samples themselves.
    PlainHigh,
}
impl Output {
    const fn word(self, raw: Raw) -> u32 {
        let plain = match raw.bits() {
            0..=8 => 0,
            9..=16 => 1,
            _ => 2,
        };
        match self {
            Self::Packed => 1 << 15,
            Self::Plain => plain << 12,
            // linux: cam_ife_csid_ver2_init_config_rdi_path() aligns only
            // containers wider than a byte.
            Self::PlainHigh if plain != 0 => plain << 12 | 1 << 11,
            Self::PlainHigh => 0,
        }
    }
}

/// Window of samples and lines a raw path keeps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Crop {
    /// First sample.
    pub left: u16,
    /// First line.
    pub top: u16,
    /// Samples per line.
    pub width: u16,
    /// Lines.
    pub height: u16,
}
impl Crop {
    /// The horizontal and vertical word: last coordinate above the first.
    pub const fn words(self) -> Result<[u32; 2]> {
        const fn word(first: u16, len: u16) -> Option<u32> {
            // `crop_pix_start_mask` has 14 bits, `crop_pix_end_mask` 16.
            if first > 0x3fff || len == 0 {
                return None;
            }
            match first.checked_add(len - 1) {
                Some(last) => Some((last as u32) << 16 | first as u32),
                None => None,
            }
        }
        match (word(self.left, self.width), word(self.top, self.height)) {
            (Some(h), Some(v)) => Ok([h, v]),
            _ => Err(Error::Invalid(Invalid::Crop)),
        }
    }
}

/// A second channel that shares a path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Second {
    /// Channel.
    pub vc: u8,
    /// Its data type and depth. `None` accepts the channel with data type
    /// zero, which the kernel uses when channel and type are decoupled.
    pub ty: Option<(DataType, Raw)>,
}

/// What one path receives and forwards.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stream {
    /// Channel and data type.
    pub packet: PacketId,
    /// Depth of a sample, which user-defined data types do not tell.
    pub raw: Raw,
    /// Another channel and data type on the same path.
    pub second: Option<Second>,
    /// Up to two further data types, first slot first.
    pub more: [Option<(DataType, Raw)>; 2],
    /// Container format. Raw paths only; leave [`Output::Packed`] on a
    /// pixel path.
    pub output: Output,
    /// Kept window. Raw paths only.
    pub crop: Option<Crop>,
    /// Line of the first epoch interrupt. Raw paths only.
    pub epoch: Option<u16>,
    /// Variable frame rate mode.
    pub vfr: bool,
}
impl Stream {
    /// Everything of one packet kind, packed.
    #[must_use]
    pub const fn new(packet: PacketId, raw: Raw) -> Self {
        Self {
            packet,
            raw,
            second: None,
            more: [None; 2],
            output: Output::Packed,
            crop: None,
            epoch: None,
            vfr: false,
        }
    }

    /// Register words for a path.
    // linux: cam_ife_csid_ver2_init_config_rdi_path(),
    // cam_ife_csid_ver2_init_config_pxl_path()
    pub fn program(&self, p: Path, sof_retiming: bool) -> Result<Program> {
        let channel = |vc: u8| {
            if vc < 32 {
                Ok(u32::from(vc))
            } else {
                Err(Unsupported::Channel(vc))
            }
        };
        let ty = |(dt, raw): (DataType, Raw)| decode(raw).map(|f| (u32::from(dt.bits()), f));
        let (dt, format) = ty((self.packet.dt(), self.raw))?;
        // Enable, channel, type, format, timestamps on their strobe 2.
        let cfg0 = 1 << 31
            | channel(self.packet.vc())? << 22
            | dt << 16
            | format << 12
            | 2 << 8
            | 1 << 6
            | u32::from(!sof_retiming) << 5
            | u32::from(self.vfr);
        let types0 = match self.second {
            None => None,
            Some(s) => {
                let (dt, format) = s.ty.map(ty).transpose()?.unwrap_or((0, 0));
                // Enabled, with the channel mixed into the timestamp.
                Some(1 | channel(s.vc)? << 2 | dt << 7 | 1 << 13 | format << 16)
            }
        };
        let types1 = match self.more {
            [None, None] => None,
            [Some(a), b] if types0.is_some() => {
                let (a, fa) = ty(a)?;
                let (b, fb) = b.map(ty).transpose()?.unwrap_or((0, 0));
                Some(fa | fb << 4 | a << 8 | b << 16)
            }
            _ => return Err(Invalid::Types.into()),
        };
        let crop = self.crop.map(Crop::words).transpose()?;
        let raw = if p.is_raw() {
            let crop_on = if crop.is_some() { 3 << 7 } else { 0 };
            Some(self.output.word(self.raw) | crop_on)
        } else {
            if crop.is_some() || self.epoch.is_some() || self.output != Output::Packed {
                return Err(Unsupported::Pixel(p as u8).into());
            }
            None
        };
        Ok(Program {
            cfg0,
            types: [types0, types1],
            cfg1: raw,
            crop,
            epoch: self.epoch.map(|line| u32::from(line) << 16),
        })
    }
}

/// Register words of one path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Program {
    /// Filter word with the enable bit.
    pub cfg0: u32,
    /// The two extra type words.
    pub types: [Option<u32>; 2],
    /// Output word of a raw path.
    pub cfg1: Option<u32>,
    /// Crop words.
    pub crop: Option<[u32; 2]>,
    /// Epoch word.
    pub epoch: Option<u32>,
}

/// Which end of the frame a timestamp marks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mark {
    /// Start of the current frame.
    Sof,
    /// Start of the previous frame.
    PreviousSof,
    /// End of the current frame.
    Eof,
    /// End of the previous frame.
    PreviousEof,
}

/// Register-update words, for the bus or for a command buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Update {
    /// Paths that take over their registers.
    pub registers: u32,
    /// Paths whose front end takes over its addresses; `None` keeps them.
    pub addresses: Option<u32>,
    /// Trigger and sensor mode bank.
    pub apply: u32,
}
impl Update {
    /// Offset and value pairs in the order the hardware needs.
    // linux: cam_ife_csid_ver2_get_mc_reg_val_pair()
    #[must_use]
    pub fn pairs(self) -> [Option<(Reg<u32>, u32)>; 3] {
        [
            Some((r::RUP_CMD, self.registers)),
            self.addresses.map(|v| (r::AUP_CMD, v)),
            Some((r::RUP_AUP_CMD, self.apply)),
        ]
    }
}

/// Wait bounds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Either reset.
    pub reset: Bound,
    /// Re-reads of a split timestamp.
    pub timestamp: Bound,
}
impl Timeouts {
    /// `CAM_IFE_CSID_RESET_TIMEOUT_MS`. The kernel reads the timestamp once.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(100), us(50)),
        timestamp: Bound::new(ms(1), us(1)),
    };
}

/// One decoder setup.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Full or lite.
    pub variant: Variant,
    /// Sender.
    pub source: Source,
    /// Link type and lane order.
    pub lanes: Lanes,
    /// Streams by [`Path`] index.
    pub streams: [Option<Stream>; 9],
    /// Buffer-done bits of the front end to report.
    pub buffers: u32,
    /// IPP contexts that feed (bits 4 to 6) and share (bits 0 to 2) the
    /// composed interrupts; full variant only.
    pub composite: Option<u8>,
    /// Checksum errors tolerated per stream. The kernel takes one per
    /// hundred lines of the first path.
    pub crc_limit: u16,
    /// Refuse any other revision.
    pub expected: Option<u32>,
    /// Wait bounds.
    pub timeouts: Timeouts,
}
impl Config {
    /// No stream yet.
    #[must_use]
    pub const fn new(variant: Variant, source: Source, lanes: Lanes) -> Self {
        Self {
            variant,
            source,
            lanes,
            streams: [None; 9],
            buffers: 0,
            composite: None,
            crc_limit: 0,
            expected: None,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Add a stream.
    #[must_use]
    pub const fn stream(mut self, p: Path, s: Stream) -> Self {
        self.streams[p as usize] = Some(s);
        self
    }
    /// Validate and pack.
    pub fn plan(&self) -> Result<Plan> {
        let v = self.variant;
        // linux: cam_ife_csid_hw_ver2_config_rx() and
        // cam_ife_csid_ver2_enable_csi2(): PHY n is selected as n + 1,
        // generator n by its own field.
        let source = match self.source {
            Source::Phy(n @ 0..=14) => (u32::from(n) + 1) << 20,
            Source::Generator(n @ 0..=2) => (u32::from(n) + 1) << 28 | 1 << 27,
            Source::Phy(n) | Source::Generator(n) => return Err(Invalid::Source(n).into()),
        };
        let phase = u32::from(matches!(self.lanes.phy(), Phy::Cphy)) << 24;
        let lanes = u32::from(self.lanes.assignment()) << 4 | u32::from(self.lanes.count() - 1);
        let mut plan = Plan {
            rx: [source | phase | lanes, 1 << 6 | 1],
            programs: [None; 9],
            paths: Paths::NONE,
            coupling: None,
            coupled_channel: None,
        };
        for (p, s) in Path::ALL.into_iter().zip(&self.streams) {
            let Some(s) = s else { continue };
            v.row(p).ok_or(Invalid::Path(p as u8))?;
            // linux: cam_ife_csid_ver2_disable_sof_retime(): retiming is off
            // on every pixel path, RDI 0 and RDI 1 of the full variant. The
            // lite rows lack the control.
            let retimed = v == Variant::Lite || matches!(p, Path::Rdi2 | Path::Rdi3 | Path::Rdi4);
            plan.programs[p as usize] = Some(s.program(p, retimed)?);
            plan.paths = plan.paths.with(p);
            if s.packet.vc() > 3 || s.second.is_some_and(|s| s.vc > 3) {
                plan.rx[1] |= 1 << 2;
            }
            // linux: cam_ife_csid_ver2_res_master_slave_cfg(), whose
            // defaults couple RDI 0 and PPP.
            if v == Variant::Full {
                let bit = match p {
                    Path::Rdi0 => 1 << 4,
                    Path::Ppp => 1 << 16,
                    _ => continue,
                };
                *plan.coupling.get_or_insert(1) |= bit;
                if p == Path::Rdi0 && s.packet.vc() != 0 {
                    plan.coupled_channel = Some(u32::from(s.packet.vc()));
                }
            }
        }
        if plan.paths.is_empty() {
            return Err(Invalid::Paths(0).into());
        }
        if self.composite.is_some() && v == Variant::Lite {
            return Err(Invalid::Path(Path::Ipp1 as u8).into());
        }
        Ok(plan)
    }
}

/// All words of a [`Config`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// The two receiver words.
    pub rx: [u32; 2],
    /// Path words by [`Path`] index.
    pub programs: [Option<Program>; 9],
    /// Configured paths.
    pub paths: Paths,
    /// Exposure coupling word.
    pub coupling: Option<u32>,
    /// Channel of a coupled RDI 0.
    pub coupled_channel: Option<u32>,
}
