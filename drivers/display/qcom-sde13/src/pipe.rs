//! Source pipes with separate registers for each rectangle. Only the first
//! rectangle is used. The registers of the video pipes are those of the DMA
//! pipes, followed by color conversion and scaler. linux: sde_hw_sspp_v1.c and sde_plane.c.
use crate::{
    Error, Invalid, Result, Unsupported,
    format::{Layout, Memory, Packing},
    regs::{
        PIPE, SSPP_CDP_CNTL, SSPP_CLK_CTRL, SSPP_CREQ_LUT_0, SSPP_CREQ_LUT_1, SSPP_DANGER_LUT,
        SSPP_EXCL_REC_CTRL, SSPP_LINE_INSERTION_CTRL, SSPP_LINE_INSERTION_OUT_SIZE,
        SSPP_MULTI_REC_OP_MODE, SSPP_OUT_SIZE, SSPP_OUT_XY, SSPP_QOS_CTRL, SSPP_SAFE_LUT,
        SSPP_SRC_ADDR_SW_STATUS, SSPP_SRC_FORMAT, SSPP_SRC_OP_MODE, SSPP_SRC_SIZE,
        SSPP_SRC_UNPACK_PATTERN, SSPP_SRC_XY, SSPP_SRC_YSTRIDE0, SSPP_SRC_YSTRIDE1, SSPP_SRC0_ADDR,
        SSPP_SRC1_ADDR, SSPP_SRC2_ADDR, SSPP_SRC3_ADDR, SSPP_SW_PIX_EXT_LR, SSPP_SW_PIX_EXT_LR_ODX,
        SSPP_SW_PIX_EXT_TB, SSPP_SW_PIX_EXT_TB_ODX, SSPP_UBWC_ERROR_STATUS, SSPP_UBWC_STATIC_CTRL,
        SSPP_UBWC_STATS_ROI, VIG_CLK_CTRL,
    },
    scaler::{self, Conversion, MAX_DOWN, MAX_UP},
};
use hw::{Mmio, Reg};
use scanout::{Alpha, Blend, Layer, Rect};

/// Widest fetch, from qcom,sde-sspp-linewidth.
pub const MAX_WIDTH: u32 = 5120;

/// What a path is used for, which selects the rows of the QoS tables.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Usage {
    /// Raster no wider than high.
    Portrait,
    /// Raster wider than high.
    Landscape,
    /// No deadline.
    Offline,
}

/// Source pipe.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Pipe {
    /// DMA0.
    Dma0,
    /// DMA1.
    Dma1,
    /// DMA2.
    Dma2,
    /// DMA3.
    Dma3,
    /// DMA4.
    Dma4,
    /// DMA5.
    Dma5,
    /// VIG0, with scaler and color conversion.
    Vig0,
    /// VIG1.
    Vig1,
    /// VIG2.
    Vig2,
    /// VIG3.
    Vig3,
}

/// Number of DMA pipes, and the index of VIG0 behind them.
const DMA: usize = 6;

impl Pipe {
    /// All pipes, the DMA pipes first.
    pub const ALL: [Self; 10] = [
        Self::Dma0,
        Self::Dma1,
        Self::Dma2,
        Self::Dma3,
        Self::Dma4,
        Self::Dma5,
        Self::Vig0,
        Self::Vig1,
        Self::Vig2,
        Self::Vig3,
    ];
    /// Number of a pipe that scales and reads YUV.
    #[must_use]
    pub const fn video(self) -> Option<usize> {
        (self as usize).checked_sub(DMA)
    }
    /// A register of DMA0 at this pipe.
    #[must_use]
    pub const fn register(self, r: Reg<u32>) -> Reg<u32> {
        match self.video() {
            Some(i) => {
                Reg::new(r.offset - (SSPP_CLK_CTRL.offset - VIG_CLK_CTRL.offset)).at(i, PIPE)
            }
            None => r.at(self as usize, PIPE),
        }
    }
    /// Mixer input: type one is VIG, type zero DMA. Rectangle zero.
    /// linux: sde_hw_lm.c.
    #[must_use]
    pub const fn source(self) -> u32 {
        match self.video() {
            Some(i) => 1 << 6 | i as u32,
            None => self as u32,
        }
    }
    /// Bit in CTL_FLUSH. linux: sspp_tbl.
    #[must_use]
    pub const fn flush(self) -> u32 {
        1 << [11, 12, 24, 25, 13, 14, 0, 1, 2, 18][self as usize]
    }
    /// VBIF client. linux: qcom,sde-sspp-xin-id.
    #[must_use]
    pub const fn client(self) -> u32 {
        [1, 5, 9, 13, 14, 15, 0, 4, 8, 12][self as usize]
    }
}

/// A set of pipes, bit n for DMAn and bit 6 + n for VIGn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pipes(u16);

impl Pipes {
    /// Every DMA pipe.
    pub const ALL: Self = Self(0x3f);
    /// Every video pipe.
    pub const VIDEO: Self = Self(0x3c0);
    /// Nothing.
    pub const NONE: Self = Self(0);
    /// Add one pipe.
    #[must_use]
    pub const fn with(self, p: Pipe) -> Self {
        Self(self.0 | (1 << p as u8))
    }
    /// Members of either set.
    #[must_use]
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }
    /// Membership.
    #[must_use]
    pub const fn contains(self, p: Pipe) -> bool {
        self.0 & (1 << p as u8) != 0
    }
    /// Members in register order.
    pub fn iter(self) -> impl Iterator<Item = Pipe> {
        Pipe::ALL.into_iter().filter(move |&p| self.contains(p))
    }
    /// Their VBIF clients.
    #[must_use]
    pub fn clients(self) -> u32 {
        self.iter().fold(0, |v, p| v | 1 << p.client())
    }
    /// Mask for CTL_FETCH_PIPE_ACTIVE and CTL_PIPE_ACTIVE.
    #[must_use]
    pub const fn active(self) -> u32 {
        (self.0 & 0x3f) as u32 | (self.0 as u32 >> DMA) << 16
    }
}

/// One layer on one pipe. Only video pipes scale and read YUV.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plane<'a> {
    /// Fetching pipe.
    pub pipe: Pipe,
    /// Buffer, crop and place on screen.
    pub layer: &'a Layer,
    /// Buffer modifier.
    pub layout: Layout,
    /// Mixer stage zero through ten.
    pub stage: u8,
    /// Alpha convention.
    pub blend: Blend,
}

impl<'a> Plane<'a> {
    /// An opaque linear layer.
    #[must_use]
    pub const fn new(pipe: Pipe, layer: &'a Layer, stage: u8) -> Self {
        Self {
            pipe,
            layer,
            layout: Layout::Linear,
            stage,
            blend: Blend::OPAQUE,
        }
    }
    pub(crate) fn check(&self, bounds: Rect) -> Result<()> {
        let l = self.layer;
        let format = l.image.format;
        let (up, down) = match self.pipe.video() {
            Some(_) => (MAX_UP, MAX_DOWN),
            None if format.yuv() => return Err(Error::Unsupported(Unsupported::Pipe)),
            None => (1, 1),
        };
        l.check(bounds, up, down)
            .map_err(|e| Error::Invalid(Invalid::Layer(e)))?;
        // linux: MAX_IMG_WIDTH and MAX_IMG_HEIGHT.
        if l.image.width > 0x3fff || l.image.height > 0x3fff {
            return Err(Error::Invalid(Invalid::Layer(scanout::Invalid::Extent)));
        }
        // The device tree has no smaller limit for scaled layers.
        if l.transform.rotate || l.src.width() > MAX_WIDTH {
            return Err(Error::Unsupported(Unsupported::Pipe));
        }
        if format.yuv() {
            Conversion::calculate(l.matrix, l.range)?;
        }
        if self.blend.alpha != Alpha::Opaque && !format.alpha() {
            return Err(Error::Invalid(Invalid::Blend));
        }
        Packing::calculate(format, self.layout)?;
        Memory::calculate(&l.image, self.layout)?;
        Ok(())
    }
    /// The frame was checked before. Nothing here waits.
    pub(crate) fn program(&self, m: &impl Mmio, usage: Usage) -> Result<()> {
        let l = self.layer;
        let w = |r: Reg<u32>, v: u32| m.write(self.pipe.register(r), v);
        let packing = Packing::calculate(l.image.format, self.layout)?;
        let memory = Memory::calculate(&l.image, self.layout)?;
        let tiled = self.layout != Layout::Linear;
        // Alternative pixel extension on, as Linux always sets it.
        let mode = (1 << 31)
            | u32::from(tiled)
            | (u32::from(l.transform.reflect_x) << 13)
            | (u32::from(l.transform.reflect_y) << 14);
        w(SSPP_SRC_FORMAT, packing.format);
        w(SSPP_SRC_UNPACK_PATTERN, packing.unpack);
        w(SSPP_SRC_OP_MODE, mode);
        if tiled {
            w(SSPP_UBWC_STATIC_CTRL, packing.decoder);
        }
        w(SSPP_UBWC_ERROR_STATUS, 1 << 31);
        w(SSPP_SRC_SIZE, size(l.src));
        w(SSPP_SRC_XY, origin(l.src));
        w(SSPP_OUT_SIZE, size(l.dst));
        w(SSPP_OUT_XY, origin(l.dst));
        w(SSPP_SRC_YSTRIDE0, memory.strides[0]);
        w(SSPP_SRC_YSTRIDE1, memory.strides[1]);
        for r in [
            SSPP_UBWC_STATS_ROI,
            SSPP_SW_PIX_EXT_LR,
            SSPP_SW_PIX_EXT_TB,
            SSPP_SW_PIX_EXT_LR_ODX,
            SSPP_SW_PIX_EXT_TB_ODX,
            SSPP_EXCL_REC_CTRL,
            SSPP_LINE_INSERTION_CTRL,
            SSPP_LINE_INSERTION_OUT_SIZE,
            SSPP_SRC_ADDR_SW_STATUS,
            SSPP_MULTI_REC_OP_MODE,
        ] {
            w(r, 0);
        }
        for (r, a) in [
            SSPP_SRC0_ADDR,
            SSPP_SRC1_ADDR,
            SSPP_SRC2_ADDR,
            SSPP_SRC3_ADDR,
        ]
        .into_iter()
        .zip(memory.addresses)
        {
            w(r, a);
        }
        // Prefetch 64 lines ahead, with metadata and tiles if compressed.
        w(SSPP_CDP_CNTL, 9 | (u32::from(tiled) * 6));
        let scaled = match self.pipe.video() {
            Some(i) => scaler::program(m, i, l)?.enabled(),
            None => false,
        };
        // linux: qcom,sde-danger-lut, safe-lut and creq-lut. The realtime rows
        // for linear and tiled buffers are equal.
        let (danger, safe, low, high, enable) = match usage {
            Usage::Portrait => (0xffff, 0xff00, 0x4455_6666, 0x0011_2233, 1),
            Usage::Landscape => (0xffff, 0xfff0, 0x4455_6666, 0x0011_2233, 1),
            Usage::Offline => (0, 0xffff, 0, 0, 0),
        };
        w(SSPP_DANGER_LUT, danger);
        w(SSPP_SAFE_LUT, safe);
        // A running scaler has its own request priorities.
        let low = if scaled && usage != Usage::Offline {
            0x6666_6666
        } else {
            low
        };
        w(SSPP_CREQ_LUT_0, low);
        w(SSPP_CREQ_LUT_1, high);
        w(SSPP_QOS_CTRL, enable);
        Ok(())
    }
}
pub(crate) const fn size(r: Rect) -> u32 {
    r.width() | (r.height() << 16)
}
pub(crate) const fn origin(r: Rect) -> u32 {
    r.x1.cast_unsigned() | (r.y1.cast_unsigned() << 16)
}
/// VBIF clients behind CTL_FETCH_PIPE_ACTIVE, with VIG0 to VIG3 from bit 16.
pub(crate) fn fetching(active: u32) -> u32 {
    Pipes((active & 0x3f | (active >> 16 & 15) << DMA) as u16).clients()
}
