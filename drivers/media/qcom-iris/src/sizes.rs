//! Internal buffer sizes of the fourth-generation core.
//!
//! This generation does not report its buffer requirements. The host
//! computes them from the coded size, the number of pixel pipes and a few
//! stream properties, and the firmware trusts the result. A size that is too
//! small lets the engine write past the allocation, so every formula here is
//! compared with vectors taken from the vendor macros, and the arithmetic is
//! proved free of overflow for each admitted picture.
//!
//! linux: `hfi_buffer_iris4.h` for the arithmetic and
//! `msm_vidc_buffer_iris4.c` for the macro each buffer type selects.
use crate::{Invalid, Result, Unsupported};
use venus::{Grid, Layout, Tile};
use video::{Codec, Size};

/// Alignment of every internal allocation part, `VENUS_DMA_ALIGNMENT`.
pub const DMA: u32 = 256;
/// Delay between the bitstream and the pixel engines in frames,
/// `DEFAULT_BSE_VPP_DELAY`.
pub const DELAY: u32 = 2;
/// Largest output count accepted from firmware. No codec keeps more
/// pictures, and the co-located vector buffer grows with this number.
pub const PICTURES: u32 = 32;
/// Largest frame in 16x16 blocks, `(8192 * 4320) / 256` in the canoe
/// capability table.
pub const BLOCKS: u32 = 138_240;

mod encode;
pub use encode::{Encode, References};

/// Work the host allocates for the firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Entropy-decoded intermediate stream.
    Bin,
    /// Co-located motion vectors.
    Comv,
    /// Command lists and picture descriptors.
    NonComv,
    /// Line buffers of the pixel pipes.
    Line,
    /// Intra block copy reference of an AV1 frame.
    Partial,
    /// Decoder state that survives a stream change.
    Persist,
    /// Reference pictures separate from the client output.
    Dpb,
    /// Encoder rate-control state for the whole session.
    Arp,
    /// Scaled or blurred encoder input.
    Vpss,
}
impl Kind {
    /// All kinds in table order.
    pub const ALL: [Self; 9] = [
        Self::Bin,
        Self::Comv,
        Self::NonComv,
        Self::Line,
        Self::Partial,
        Self::Persist,
        Self::Dpb,
        Self::Arp,
        Self::Vpss,
    ];
}

const fn align(value: u32, to: u32) -> u32 {
    value.next_multiple_of(to)
}
const fn dma(value: u32) -> u32 {
    align(value, DMA)
}

/// A coded size and the number of pixel pipes that share it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Shape {
    width: u32,
    height: u32,
    pipes: u32,
}
impl Shape {
    /// Check the picture against the engine. Every size below relies on
    /// these limits.
    pub const fn new(size: Size, pipes: u8) -> Result<Self> {
        let (width, height) = (size.width as u32, size.height as u32);
        if width < 96 || height < 96 || width > 8192 || height > 8192 {
            return Err(crate::Error::Invalid(Invalid::Geometry));
        }
        if width.div_ceil(16) * height.div_ceil(16) > BLOCKS {
            return Err(crate::Error::Invalid(Invalid::Geometry));
        }
        if pipes != 1 && pipes != 2 {
            return Err(crate::Error::Invalid(Invalid::Config));
        }
        Ok(Self {
            width,
            height,
            pipes: pipes as u32,
        })
    }
    /// Coded width in pixels.
    pub const fn width(self) -> u32 {
        self.width
    }
    /// Coded height in rows.
    pub const fn height(self) -> u32 {
        self.height
    }
    /// Pixel pipes.
    pub const fn pipes(self) -> u32 {
        self.pipes
    }
    const fn blocks(self, edge: u32) -> (u32, u32) {
        (self.width.div_ceil(edge), self.height.div_ceil(edge))
    }
}

// Lookup tables are indexed by the first class that contains the edge.
const fn class(edge: u32, limits: [u32; 3]) -> usize {
    if edge <= limits[0] {
        0
    } else if edge <= limits[1] {
        1
    } else if edge <= limits[2] {
        2
    } else {
        3
    }
}
const EDGE: [u32; 3] = [1280, 1920, 4096];

/// Decoder allocations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Decode {
    /// Elementary stream.
    pub codec: Codec,
    /// Coded picture.
    pub shape: Shape,
    /// Field coded H.264.
    pub interlaced: bool,
    /// Output pictures the firmware asks for. Before the first sequence
    /// use [`Self::initial`].
    pub output: u32,
    /// Sample depth above eight bits.
    pub deep: bool,
    /// References live in separate buffers since the output is linear or
    /// carries film grain.
    pub split: bool,
}
impl Decode {
    /// Output count assumed before any header was parsed.
    /// linux: `msm_vidc_output_min_count`.
    pub const fn initial(codec: Codec) -> u32 {
        match codec {
            Codec::Vp9 => 9,
            Codec::Av1 => 11,
            _ => 4,
        }
    }
    /// Reject codecs and counts outside the core before sizing anything.
    pub const fn check(self) -> Result<Self> {
        if !matches!(
            self.codec,
            Codec::H264 | Codec::Hevc | Codec::Vp9 | Codec::Av1
        ) {
            return Err(crate::Error::Unsupported(Unsupported::Codec));
        }
        if self.output == 0 || self.output > PICTURES {
            return Err(crate::Error::Invalid(Invalid::Capacity));
        }
        if self.interlaced && !matches!(self.codec, Codec::H264) {
            return Err(crate::Error::Invalid(Invalid::Parameters));
        }
        Ok(self)
    }
    /// Co-located vector sets, also sent as `HFI_PROP_COMV_BUFFER_COUNT`.
    /// AV1 trades memory for speed, less so above 4K.
    /// linux: `msm_vidc_decoder_comv_size_iris4`.
    pub const fn vectors(self) -> u32 {
        let wanted = match self.codec {
            Codec::Av1 => {
                let large = self.shape.exceeds(4096, 2176);
                self.output + if large { 3 } else { 7 }
            }
            _ => self.output,
        };
        if wanted > DELAY + 1 {
            wanted
        } else {
            DELAY + 1
        }
    }
    /// Bytes for one buffer, zero when the codec has no use for it.
    pub fn bytes(self, kind: Kind) -> Result<u32> {
        let d = self.check()?;
        Ok(match kind {
            Kind::Bin => d.bin(),
            Kind::Comv => d.vector_bytes(d.vectors()),
            Kind::NonComv => d.non_comv(),
            Kind::Line => d.line(),
            Kind::Partial if d.codec == Codec::Av1 => dma(d.surface(false)?.max(d.surface(true)?)),
            Kind::Persist => d.persist(),
            Kind::Dpb if d.split => {
                // The driver sizes small H.264 references as two whole
                // frames since the stream may turn out field coded.
                let fields = d.codec == Codec::H264 && !d.shape.exceeds(1920, 1088) && !d.deep;
                d.surface(d.deep)? << u32::from(fields)
            }
            Kind::Partial | Kind::Dpb | Kind::Arp | Kind::Vpss => 0,
        })
    }
    /// Number of buffers of one kind.
    /// linux: `msm_vidc_internal_buffer_count`, `msm_buffer_dpb_count`.
    pub fn count(self, kind: Kind) -> Result<u32> {
        Ok(match kind {
            _ if self.bytes(kind)? == 0 => 0,
            Kind::Dpb => self.output,
            _ => 1,
        })
    }
    fn surface(self, deep: bool) -> Result<u32> {
        let layout = Layout::Ubwc(if deep { Tile::Tp10 } else { Tile::Nv12 });
        Ok(Grid::calculate(layout, self.shape.width, self.shape.height)
            .map_err(|_| Invalid::Geometry)?
            .total)
    }

    fn bin(self) -> u32 {
        const FLOOR: u32 = 1280 * 736;
        let Shape {
            width,
            height,
            pipes,
        } = self.shape;
        let pixels = align(width, 16) * align(height, 16);
        // `VPX_DECODER_FRAME_BIN_*` ratios of one half and three halves
        // multiplied by two frames in flight leave one and three frames.
        let (header, residue) = match self.codec {
            Codec::H264 | Codec::Vp9 => (1, 3),
            _ => (2, 2),
        };
        if self.codec == Codec::Vp9 {
            let yuv = (pixels * 3 / 2).max(FLOOR * 3 / 2);
            // Halving first and doubling later loses an odd byte.
            let one = dma((yuv / 2 * 2) / pipes);
            let three = dma((yuv * 3 / 2 * 2) / pipes);
            return (one + three) * pipes;
        }
        let yuv = pixels.max(FLOOR) * 3 / 2;
        // The delay factor is two halves for any delay below ten frames.
        let part = |ratio: u32| dma(yuv * ratio / pipes) * pipes;
        part(header) + part(residue)
    }

    /// Motion vector memory for `n` pictures. The host tells the firmware
    /// the number, so a session can keep more than one stream needs.
    pub fn vector_bytes(self, n: u32) -> u32 {
        let (w, h) = self.shape.blocks(16);
        match self.codec {
            Codec::H264 => {
                let rows = h.div_ceil(2);
                let plane = |stride: u32| align(align(align(stride, 16) * rows, 64) * 2, 512);
                (plane(w * 128) + plane(w * 4) + 512) * n + 512
            }
            Codec::Hevc => align(w * h * 256, 512) * n + 512,
            Codec::Av1 => {
                let (sw, sh) = self.shape.blocks(64);
                let (lw, lh) = self.shape.blocks(128);
                2 * dma((sw * sh * 512).max(lw * lh * 2816)) * n
            }
            _ => 0,
        }
    }

    fn non_comv(self) -> u32 {
        const PICTURE: u32 = 32 * 2048;
        const COMMANDS: u32 = 1 << 20;
        match self.codec {
            Codec::H264 => {
                let rows = align(self.shape.height, 32).div_ceil(16);
                let slices = (rows * 48).min(1800);
                dma(slices * 128) + dma((slices * 512).min(COMMANDS)) + dma(PICTURE)
            }
            Codec::Hevc => {
                let blocks = align(self.shape.width, 64) / 16 * (align(self.shape.height, 64) / 16);
                let slices = dma(blocks * 32).min(1201);
                let vpp = (2 * align(slices, 4) * 256).min(COMMANDS);
                dma(2 * slices * 64)
                    + dma(vpp)
                    + dma(32 * 20 * 22 * 4)
                    + dma(4 * blocks)
                    + dma(PICTURE)
                    + 4096
            }
            _ => 0,
        }
    }

    fn line(self) -> u32 {
        let Shape {
            width,
            height,
            pipes,
        } = self.shape;
        let (row, column) = (class(height, EDGE), class(width, EDGE));
        let (qw, qh) = self.shape.blocks(64);
        let qp = dma(qw * qh * 128);
        match self.codec {
            Codec::H264 => {
                dma(LEFT_FE[row])
                    + (dma(OPB[row]) + dma([1280, 1920, 4096, 8192][row])) * pipes
                    + dma([310_016, 464_384, 988_672, 1_975_808][column])
                    + qp
            }
            Codec::Hevc => {
                dma(LEFT_FE[row])
                    + (dma(OPB[row])
                        + dma([2672, 3952, 8304, 16_496][row])
                        + dma([2560, 3840, 8192, 16_384][row]))
                        * pipes
                    + dma([280_832, 420_352, 894_720, 1_787_648][column])
                    + qp
            }
            Codec::Vp9 => self.line_vp9(),
            // The column that includes a linear output, which the driver
            // always assumes at this point.
            _ => {
                [905_472, 1_356_800, 2_890_752, 5_778_432][row] * pipes
                    + [450_048, 713_472, 1_800_192, 4_648_960][column]
            }
        }
    }

    fn line_vp9(self) -> u32 {
        const SHORT: [u32; 3] = [736, 1088, 2176];
        const TOP: [[u32; 4]; 2] = [
            [243_456, 365_056, 778_496, 1_556_736],
            [146_176, 207_104, 413_696, 827_136],
        ];
        const FRONT: [[u32; 4]; 2] = [
            [377_856, 535_296, 1_070_592, 2_141_184],
            [629_760, 944_640, 2_015_232, 4_030_464],
        ];
        const STREAM: [[u32; 4]; 2] = [[768, 1280, 2304, 4352], [1280, 2048, 4096, 8192]];
        const OUTPUT: [[u32; 4]; 2] = [
            [148_992, 210_432, 419_328, 837_120],
            [247_296, 370_176, 787_968, 1_574_400],
        ];
        let Shape {
            width,
            height,
            pipes,
        } = self.shape;
        let tall = usize::from(height > width);
        let limits = [EDGE, SHORT];
        let w = class(width, limits[tall]);
        let h = class(height, limits[1 - tall]);
        TOP[tall][w]
            + FRONT[tall][h]
            // Reference and output writers each own a set.
            + (STREAM[tall][h] + 2 * OUTPUT[tall][h]) * pipes
            + [30_720, 65_280, 278_528, 1_114_112][w.max(h)]
    }

    fn persist(self) -> u32 {
        const HISTOGRAM: u32 = 4096;
        const PICTURES: u32 = 32;
        match self.codec {
            Codec::H264 => dma(512 * 288 + 3328 * 66 + PICTURES * (4096 + 9728)),
            Codec::Hevc => {
                dma(1024 * 100 + 48 * 3072 + (128 * 32 + 1) * 4 + PICTURES * (4096 + 9728 + 768))
            }
            Codec::Vp9 => {
                const VECTORS: u32 = 8192_u32.div_ceil(64) * 4320_u32.div_ceil(64) * 8 * 8 * 2 * 8;
                dma(36 * 3840)
                    + dma(VECTORS) * 2
                    + dma(34)
                    + dma(3 * 128)
                    + dma(32 * 512)
                    + dma(32 * 6400)
                    + HISTOGRAM
            }
            _ => dma(768 * 2
                + 512
                + 16 * (65_536 + 3328 + 9728)
                + 16 * (1280 + 2 * 22_784)
                + HISTOGRAM
                + 512 * 16),
        }
    }
}
const LEFT_FE: [u32; 4] = [880_640, 1_320_960, 2_818_048, 5_636_096];
const OPB: [u32; 4] = [494_592, 740_352, 1_575_936, 3_148_800];

impl Shape {
    /// Larger than a reference in area or along either side.
    /// linux: `res_is_greater_than`.
    pub const fn exceeds(self, width: u32, height: u32) -> bool {
        let side = if width > height { width } else { height };
        let (w, h) = self.blocks(16);
        w * h > width.div_ceil(16) * height.div_ceil(16) || self.width > side || self.height > side
    }
    /// Smaller than a reference in area and along both sides.
    /// linux: `res_is_less_than`.
    pub const fn below(self, width: u32, height: u32) -> bool {
        let side = if width > height { width } else { height };
        let (w, h) = self.blocks(16);
        w * h < width.div_ceil(16) * height.div_ceil(16) && self.width < side && self.height < side
    }
}
