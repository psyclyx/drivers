//! Output tables, sample formats and image geometry.

use crate::regs as r;
use crate::{Error, Invalid, Result, Unsupported};
use csi2::Raw;
use hw::Reg;

/// Which front end this is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variant {
    /// `qcom,mc_tfe1080`.
    Full,
    /// `qcom,vfe-lite1080`.
    Lite,
}

/// The registers of the top interrupt block, which differ per variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Top {
    /// Revision.
    pub version: Reg<u32>,
    /// Status, enable, acknowledgement and command.
    pub irq: [Reg<u32>; 4],
    /// Debug enable the kernel sets at every start.
    pub debug: Reg<u32>,
    /// Violations of the pixel pipelines.
    pub errors: u32,
}
impl Variant {
    /// Base of the bus block (`bus_wr_base`).
    #[must_use]
    pub const fn bus(self) -> usize {
        match self {
            Self::Full => 0x1000,
            Self::Lite => 0x9800,
        }
    }
    /// A bus register.
    #[must_use]
    pub const fn at(self, rel: Reg<u32>) -> Reg<u32> {
        Reg::new(self.bus() + rel.offset)
    }
    /// A register of write master `n` (`client_base`, `client_reg_size`).
    #[must_use]
    pub const fn wm(self, n: u8, rel: Reg<u32>) -> Reg<u32> {
        Reg::new(self.bus() + 0x500 + 0x100 * n as usize + rel.offset)
    }
    /// The top block.
    #[must_use]
    pub const fn top(self) -> Top {
        match self {
            Self::Full => Top {
                version: Reg::new(0),
                irq: [
                    Reg::new(0x1dc),
                    Reg::new(0x1d4),
                    Reg::new(0x1d8),
                    Reg::new(0x1d0),
                ],
                debug: Reg::new(0x548),
                errors: 0x0f00_0004,
            },
            // The lite violations sit in the second status word, which the
            // single error mask of its table never reaches (`error_irq_mask`
            // goes to word 0). Only the bus interrupt is used here.
            Self::Lite => Top {
                version: Reg::new(0x9000),
                irq: [
                    Reg::new(0x9154),
                    Reg::new(0x9164),
                    Reg::new(0x9174),
                    Reg::new(0x9188),
                ],
                debug: Reg::new(0x93dc),
                errors: 0,
            },
        }
    }
    /// The write master behind an output, `None` when the variant lacks it.
    #[must_use]
    pub const fn row(self, p: Port) -> Option<Row> {
        // Write master, done groups, multi-context, packer set.
        let (wm, done, contexts, kind) = match (self, p) {
            (Self::Full, Port::Rdi0) => (23, 1 << 16, false, Kind::Raw),
            (Self::Full, Port::Rdi1) => (24, 1 << 17, false, Kind::Raw),
            (Self::Full, Port::Rdi2) => (25, 1 << 18, false, Kind::Raw),
            (Self::Full, Port::Rdi3) => (26, 1 << 19, false, Kind::Bus),
            (Self::Full, Port::Rdi4) => (27, 1 << 20, false, Kind::Bus),
            (Self::Lite, Port::Rdi0) => (0, 1 << 16, false, Kind::Bus),
            (Self::Lite, Port::Rdi1) => (1, 1 << 17, false, Kind::Bus),
            (Self::Lite, Port::Rdi2) => (2, 1 << 18, false, Kind::Bus),
            (Self::Lite, Port::Rdi3) => (3, 1 << 19, false, Kind::Bus),
            (Self::Full, Port::PixelRaw) => (9, 7, true, Kind::Pixel),
            (Self::Full, Port::ExposureGrid) => (10, 0x70, true, Kind::Blob(0)),
            (Self::Full, Port::ExposureHistogram) => (11, 0x70, true, Kind::Blob(10)),
            (Self::Full, Port::TintlessGrid) => (12, 0x70, true, Kind::Blob(0)),
            (Self::Full, Port::BalanceGrid) => (13, 0x70, true, Kind::Blob(0)),
            (Self::Full, Port::BalanceFilter) => (14, 0x70, true, Kind::Blob(0)),
            (Self::Full, Port::FocusHistogram) => (15, 0x70, true, Kind::Blob(10)),
            (Self::Full, Port::ShadingGrid) => (16, 0x70, true, Kind::Blob(0)),
            (Self::Full, Port::RowSums) => (17, 0x70, true, Kind::Blob(9)),
            (Self::Full, Port::ToneHistogram) => (18, 0x70, true, Kind::Blob(10)),
            (Self::Full, Port::PhaseData) => (19, 1 << 7, false, Kind::Blob(10)),
            (Self::Full, Port::FocusStatistics) => (22, 1 << 8, false, Kind::Blob(10)),
            (Self::Lite, Port::ExposureGrid) => (5, 7, false, Kind::Blob(10)),
            (Self::Lite, _) => return None,
        };
        Some(Row {
            wm,
            done,
            contexts,
            kind,
        })
    }
}

/// An output of the front end.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Port {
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
    /// Samples of the pixel path (`RAW_DUMP`).
    PixelRaw,
    /// Exposure grid (`AEC_BE`, `STATS_BG` of the lite variant).
    ExposureGrid,
    /// Exposure histogram (`AEC_BHIST`).
    ExposureHistogram,
    /// Tintless grid (`TL_BG`).
    TintlessGrid,
    /// White balance grid (`AWB_BG`).
    BalanceGrid,
    /// White balance Bayer filter (`AWB_BFW`).
    BalanceFilter,
    /// Focus histogram (`AF_BHIST`).
    FocusHistogram,
    /// Lens shading grid (`ALSC`).
    ShadingGrid,
    /// Row sums (`BAYER_RS`).
    RowSums,
    /// Tone mapping histogram (`TMC_BHIST`).
    ToneHistogram,
    /// Dual pixel phase data (`2PD`).
    PhaseData,
    /// Contrast focus statistics (`CAF`).
    FocusStatistics,
}
impl Port {
    /// Every output in table order.
    pub const ALL: [Self; 17] = [
        Self::Rdi0,
        Self::Rdi1,
        Self::Rdi2,
        Self::Rdi3,
        Self::Rdi4,
        Self::PixelRaw,
        Self::ExposureGrid,
        Self::ExposureHistogram,
        Self::TintlessGrid,
        Self::BalanceGrid,
        Self::BalanceFilter,
        Self::FocusHistogram,
        Self::ShadingGrid,
        Self::RowSums,
        Self::ToneHistogram,
        Self::PhaseData,
        Self::FocusStatistics,
    ];
    /// This output alone.
    #[must_use]
    pub const fn flag(self) -> Ports {
        Ports(1 << self as u8)
    }
}

/// A set of outputs, bit n for `Port::ALL[n]`.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Ports(pub u32);
impl Ports {
    /// No output.
    pub const NONE: Self = Self(0);
    /// Union.
    #[must_use]
    pub const fn with(self, p: Port) -> Self {
        Self(self.0 | p.flag().0)
    }
    /// Without the output.
    #[must_use]
    pub const fn without(self, p: Port) -> Self {
        Self(self.0 & !p.flag().0)
    }
    /// Contains the output.
    #[must_use]
    pub const fn has(self, p: Port) -> bool {
        self.0 & p.flag().0 != 0
    }
    /// Contains every output of `o`.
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

/// What a write master can pack (`supported_pack_formats`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// CSI-2, containers and 128-bit words, line by line.
    Raw,
    /// The same, with the unaligned width of the pixel path.
    Pixel,
    /// 128-bit words only, line by line.
    Bus,
    /// A blob of records with this packer code, frame by frame.
    Blob(u8),
}

/// One write master.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Row {
    /// Index.
    pub wm: u8,
    /// Its done bits in the decoder's buffer-done word.
    pub done: u32,
    /// Its registers are banked by hardware context.
    pub contexts: bool,
    /// Packers.
    pub kind: Kind,
}

/// How samples lie in memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Samples {
    /// CSI-2 packing done by the write master. The decoder must deliver
    /// left-aligned containers. 10, 12 and 14 bits.
    Packed(Raw),
    /// Right-aligned 16-bit containers. The decoder must deliver
    /// left-aligned containers. 10, 12, 14 and 16 bits.
    Plain16(Raw),
    /// Payload as the decoder delivers it, `bits` per sample.
    Payload {
        /// Bits per sample, 8 for bytes.
        bits: u8,
    },
}

/// Geometry of one output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Image {
    /// Lines of samples.
    Lines {
        /// Samples per line.
        width: u16,
        /// Lines.
        height: u16,
        /// Memory format.
        samples: Samples,
        /// Bytes per line. `None` takes the smallest one.
        stride: Option<u32>,
    },
    /// At most this many bytes of records.
    Blob {
        /// Buffer size.
        bytes: u32,
    },
}

const fn up(v: u32, to: u32) -> u32 {
    v.next_multiple_of(to)
}

/// Register words of one output, addresses aside.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Words {
    /// `WM_SIZE`.
    pub size: u32,
    /// `WM_STRIDE`.
    pub stride: u32,
    /// `WM_PACKER`.
    pub packer: u32,
    /// `WM_CFG`.
    pub cfg: u32,
    /// Bytes the hardware may write.
    pub bytes: u32,
}

impl Image {
    /// Register words on a write master.
    // linux: cam_vfe_bus_ver3_config_rdi_wm(), cam_vfe_bus_ver3_config_port()
    pub fn words(self, port: Port, row: Row) -> Result<Words> {
        let refuse = Error::Unsupported(Unsupported::Samples(port as u8));
        let (width, height, samples, stride) = match (self, row.kind) {
            (Self::Blob { bytes }, Kind::Blob(packer)) => {
                if bytes == 0 || bytes > 1 << 28 {
                    return Err(Invalid::Size.into());
                }
                return Ok(Words {
                    size: 0,
                    stride: 1,
                    packer: u32::from(packer),
                    cfg: 1 << 16 | 1,
                    bytes,
                });
            }
            (
                Self::Lines {
                    width,
                    height,
                    samples,
                    stride,
                },
                Kind::Raw | Kind::Pixel | Kind::Bus,
            ) => (u32::from(width), u32::from(height), samples, stride),
            _ => return Err(refuse),
        };
        if width == 0 || height == 0 {
            return Err(Invalid::Size.into());
        }
        // The raw paths feed the packer eight samples at a time.
        let fed = if row.kind == Kind::Pixel {
            width
        } else {
            up(width, 8)
        };
        // Width field, packer code, bytes per line.
        let (width, packer, line) = match (samples, row.kind) {
            (Samples::Payload { bits: 1..=32 }, Kind::Pixel) => return Err(refuse),
            (
                Samples::Payload {
                    bits: bits @ 1..=32,
                },
                _,
            ) => {
                let words = (width * u32::from(bits)).div_ceil(128);
                (words, 0, words * 16)
            }
            (Samples::Packed(raw), Kind::Raw | Kind::Pixel) => {
                let packer = match raw.bits() {
                    10 => 12,
                    12 => 13,
                    14 => 14,
                    _ => return Err(refuse),
                };
                (fed, packer, (fed * u32::from(raw.bits())).div_ceil(8))
            }
            (Samples::Plain16(raw), Kind::Raw | Kind::Pixel) => {
                let packer = match raw.bits() {
                    10 => 5,
                    12 => 6,
                    14 => 7,
                    16 => 8,
                    _ => return Err(refuse),
                };
                // Right-aligned (`pack_align_shift`).
                (fed, packer | 1 << 5, fed * 2)
            }
            _ => return Err(refuse),
        };
        let least = up(line, 16);
        let stride = stride.unwrap_or(least);
        if width > 0xffff || stride < least || !stride.is_multiple_of(16) {
            return Err(Invalid::Size.into());
        }
        let bytes = stride.checked_mul(height).ok_or(Invalid::Size)?;
        if bytes > 1 << 28 {
            return Err(Invalid::Size.into());
        }
        Ok(Words {
            size: height << 16 | width,
            stride,
            packer,
            cfg: 1,
            bytes,
        })
    }
}

/// One front end setup.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Full or lite.
    pub variant: Variant,
    /// Frame slots in the buffer, two to eight.
    pub slots: u8,
    /// Images by [`Port`] index.
    pub images: [Option<Image>; 17],
    /// Hardware context of the pixel outputs, 0 to 2.
    pub context: u8,
    /// Refuse any other revision.
    pub expected: Option<u32>,
}
impl Config {
    /// No output yet.
    #[must_use]
    pub const fn new(variant: Variant, slots: u8) -> Self {
        Self {
            variant,
            slots,
            images: [None; 17],
            context: 0,
            expected: None,
        }
    }
    /// Add an output.
    #[must_use]
    pub const fn output(mut self, p: Port, i: Image) -> Self {
        self.images[p as usize] = Some(i);
        self
    }
    /// Validate and place every output in a frame slot.
    pub fn layout(&self) -> Result<Layout> {
        if !(2..=8).contains(&self.slots) {
            return Err(Invalid::Slots(self.slots).into());
        }
        if self.context > 2 {
            return Err(Invalid::Context(self.context).into());
        }
        let mut l = Layout {
            planes: [None; 17],
            ports: Ports::NONE,
            done: 0,
            slot: 0,
            bytes: 0,
        };
        for (p, image) in Port::ALL.into_iter().zip(self.images) {
            let Some(image) = image else { continue };
            let row = self.variant.row(p).ok_or(Invalid::Port(p as u8))?;
            let words = image.words(p, row)?;
            l.planes[p as usize] = Some(Plane {
                port: p,
                row,
                words,
                offset: l.slot,
            });
            l.ports = l.ports.with(p);
            l.done |= row.done;
            // The hardware counts addresses and sizes in 256 bytes.
            l.slot += words.bytes.next_multiple_of(256) as usize;
        }
        if l.ports.is_empty() {
            return Err(Invalid::Ports(0).into());
        }
        l.bytes = l.slot * usize::from(self.slots);
        Ok(l)
    }
}

/// One output inside a frame slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plane {
    /// The output.
    pub port: Port,
    /// Its write master.
    pub row: Row,
    /// Its register words.
    pub words: Words,
    /// Byte offset in the slot.
    pub offset: usize,
}

/// The whole buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    pub(crate) planes: [Option<Plane>; 17],
    pub(crate) ports: Ports,
    /// Done bits to enable in the decoder.
    pub done: u32,
    /// Bytes of one frame slot.
    pub slot: usize,
    /// Bytes to allocate, aligned to 256.
    pub bytes: usize,
}
impl Layout {
    /// Configured outputs.
    #[must_use]
    pub const fn ports(&self) -> Ports {
        self.ports
    }
    /// The planes of a slot.
    pub fn planes(&self) -> impl Iterator<Item = Plane> + '_ {
        self.planes.iter().flatten().copied()
    }
    /// One output's plane.
    #[must_use]
    pub const fn plane(&self, p: Port) -> Option<Plane> {
        self.planes[p as usize]
    }
}

/// Address words of a buffer.
#[must_use]
pub const fn address(bus: u64) -> [u32; 2] {
    [(bus >> 8) as u32, (bus & 0xff) as u32]
}

/// Register writes of one plane of one frame, in kernel order. The enable
/// comes last.
// linux: cam_vfe_bus_ver3_update_wm() with an expanded address space, as the
// `expanded_memory` property of cam_smmu in the phone's device tree asks for
#[must_use]
pub fn frame_words(v: Variant, p: Plane, bus: u64) -> [(Reg<u32>, u32); 7] {
    let [high, low] = address(bus);
    let at = |rel| v.wm(p.row.wm, rel);
    [
        (at(r::WM_SIZE), p.words.size),
        (at(r::WM_STRIDE), p.words.stride),
        (at(r::WM_START), 0),
        (at(r::WM_ADDR), high),
        (at(r::WM_ADDR_LOW), low),
        (at(r::WM_INCREMENT), p.words.bytes >> 8),
        (at(r::WM_CFG), p.words.cfg),
    ]
}
