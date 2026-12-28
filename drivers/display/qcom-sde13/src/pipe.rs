//! DMA source pipes with separate registers for each rectangle. Only the
//! first rectangle is used. linux: sde_hw_sspp_v1.c and sde_plane.c.
use crate::{
    Error, Invalid, Result, Unsupported,
    format::{Layout, Memory, Packing},
    regs::{
        PIPE, SSPP_CDP_CNTL, SSPP_CREQ_LUT_0, SSPP_CREQ_LUT_1, SSPP_DANGER_LUT, SSPP_EXCL_REC_CTRL,
        SSPP_LINE_INSERTION_CTRL, SSPP_LINE_INSERTION_OUT_SIZE, SSPP_MULTI_REC_OP_MODE,
        SSPP_OUT_SIZE, SSPP_OUT_XY, SSPP_QOS_CTRL, SSPP_SAFE_LUT, SSPP_SRC_ADDR_SW_STATUS,
        SSPP_SRC_FORMAT, SSPP_SRC_OP_MODE, SSPP_SRC_SIZE, SSPP_SRC_UNPACK_PATTERN, SSPP_SRC_XY,
        SSPP_SRC_YSTRIDE0, SSPP_SRC_YSTRIDE1, SSPP_SRC0_ADDR, SSPP_SRC1_ADDR, SSPP_SRC2_ADDR,
        SSPP_SRC3_ADDR, SSPP_SW_PIX_EXT_LR, SSPP_SW_PIX_EXT_LR_ODX, SSPP_SW_PIX_EXT_TB,
        SSPP_SW_PIX_EXT_TB_ODX, SSPP_UBWC_ERROR_STATUS, SSPP_UBWC_STATIC_CTRL, SSPP_UBWC_STATS_ROI,
    },
};
use hw::Mmio;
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
}

impl Pipe {
    /// All pipes in register order.
    pub const ALL: [Self; 6] = [
        Self::Dma0,
        Self::Dma1,
        Self::Dma2,
        Self::Dma3,
        Self::Dma4,
        Self::Dma5,
    ];
    /// Bit in CTL_FLUSH. linux: sspp_tbl.
    #[must_use]
    pub const fn flush(self) -> u32 {
        1 << [11, 12, 24, 25, 13, 14][self as usize]
    }
    /// VBIF client. linux: qcom,sde-sspp-xin-id.
    #[must_use]
    pub const fn client(self) -> u32 {
        [1, 5, 9, 13, 14, 15][self as usize]
    }
}

/// A set of pipes, bit n for DMAn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pipes(u8);

impl Pipes {
    /// Every DMA pipe.
    pub const ALL: Self = Self(0x3f);
    /// Nothing.
    pub const NONE: Self = Self(0);
    /// Add one pipe.
    #[must_use]
    pub const fn with(self, p: Pipe) -> Self {
        Self(self.0 | (1 << p as u8))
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
        self.0 as u32
    }
}

/// One layer on one pipe, without scaling.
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
        l.check(bounds, 1, 1)
            .map_err(|e| Error::Invalid(Invalid::Layer(e)))?;
        if l.transform.rotate || l.src.width() > MAX_WIDTH {
            return Err(Error::Unsupported(Unsupported::Pipe));
        }
        if self.blend.alpha != Alpha::Opaque && !l.image.format.alpha() {
            return Err(Error::Invalid(Invalid::Blend));
        }
        Packing::calculate(l.image.format, self.layout)?;
        Memory::calculate(&l.image, self.layout)?;
        Ok(())
    }
    /// The frame was checked before. Nothing here waits.
    pub(crate) fn program(&self, m: &impl Mmio, usage: Usage) -> Result<()> {
        let l = self.layer;
        let i = self.pipe as usize;
        let w = |r: hw::Reg<u32>, v: u32| m.write(r.at(i, PIPE), v);
        let packing = Packing::calculate(l.image.format, self.layout)?;
        let memory = Memory::calculate(&l.image, self.layout)?;
        let tiled = self.layout == Layout::Ubwc;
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
        // linux: qcom,sde-danger-lut, safe-lut and creq-lut. The realtime rows
        // for linear and tiled buffers are equal.
        let (danger, safe, low, high, enable) = match usage {
            Usage::Portrait => (0xffff, 0xff00, 0x4455_6666, 0x0011_2233, 1),
            Usage::Landscape => (0xffff, 0xfff0, 0x4455_6666, 0x0011_2233, 1),
            Usage::Offline => (0, 0xffff, 0, 0, 0),
        };
        w(SSPP_DANGER_LUT, danger);
        w(SSPP_SAFE_LUT, safe);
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
    let video = (0..4)
        .filter(|i| active & (1 << (16 + i)) != 0)
        .fold(0, |v, i| v | 1 << (4 * i));
    video | Pipes(active as u8 & 0x3f).clients()
}
