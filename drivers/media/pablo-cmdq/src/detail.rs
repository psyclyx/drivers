//! Shared high-frequency plane for RGBP decomposition and MCSC recomposition.
//!
//! linux: Samsung `is-subdev-mcs.c` (`is_ischain_mcs_tag_hf`) binds
//! both ends to the same surface. `is-hw-rgbp.c` programs a reciprocal
//! pair of Q20 scaler ratios. `is-hw-djag-v3.c` applies the smaller
//! inverse ratio on both axes, so only proportional scaling can carry
//! the original samples without an additional crop or stretch.
use crate::{
    Result, Sink,
    dma::{self, Channel},
};
use hw::BusAddr;

/// A live YUV raster and a larger one-byte-per-pixel detail plane.
///
/// Use the high raster's height for a one-line C2SERV service. The
/// caller chooses both endpoint addresses and owns the surface until
/// producer and consumer have both quiesced.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detail {
    low: [u32; 2],
    high: [u32; 2],
}

impl Detail {
    /// Check the 8192-pixel line store, even YUV extents, 14-bit
    /// reader height and the 2.5× limit of the DJAG prescaler.
    /// Equal rasters bypass decomposition and have no detail plane.
    #[must_use]
    pub fn new(low: [u32; 2], high: [u32; 2]) -> Option<Self> {
        let [w, h] = low;
        let [x, y] = high;
        if !(16..=8192).contains(&w)
            || !(16..=16382).contains(&h)
            || (w | h | x | y) & 1 != 0
            || x <= w
            || x > 8192
            || y <= h
            || y > 16382
            || w * 5 < x * 2
            || w * y != x * h
        {
            return None;
        }
        Some(Self { low, high })
    }

    /// Dimensions on the live, low-frequency path.
    #[must_use]
    pub const fn low(self) -> [u32; 2] {
        self.low
    }

    /// Source dimensions and reconstructed output dimensions.
    #[must_use]
    pub const fn high(self) -> [u32; 2] {
        self.high
    }

    /// Linear 8-bit DMA stride. Both endpoints share this exact value.
    #[must_use]
    pub const fn pitch(self) -> u32 {
        self.high[0].next_multiple_of(16)
    }

    /// Total byte count including trailing row padding.
    #[must_use]
    pub const fn bytes(self) -> u32 {
        self.pitch() * self.high[1]
    }

    /// Q20 source step of the primary RGBP downscaler.
    #[must_use]
    pub const fn reduction(self) -> u32 {
        ratio(self.high[0], self.low[0])
    }

    /// Q20 source step for both the RGBP reconstruction and MCSC DJAG.
    #[must_use]
    pub const fn expansion(self) -> u32 {
        ratio(self.low[0], self.high[0])
    }

    /// Program a single linear, token-paced frame in slot zero.
    /// Bind and validate the DMA mapping before calling this function.
    ///
    /// linux: `rgbp_hw_s_wdma_init`, `is_scaler_set_hf_config`.
    /// The final generic WDMA enable writes 1 after RGBP's initial
    /// enable+stall. RDMA only has one enable bit.
    pub fn emit(self, out: &mut impl Sink, ch: Channel, end: End, address: BusAddr) -> Result<()> {
        ch.write(out, dma::COMP_CONTROL, 0)?;
        ch.write(out, dma::DATA_FORMAT, 0)?;
        out.consecutive(
            ch.reg(dma::WIDTH)?,
            &[self.high[0], self.high[1], self.pitch()],
        )?;
        if end == End::Reader {
            // Four header bits per 256 pixels, aligned to sixteen bytes.
            // At most 32 blocks fit a row. Compression stays disabled.
            ch.write(out, dma::HEADER_STRIDE, 16)?;
            ch.header(out, 0, 0, address)?;
        }
        ch.image(out, 0, 0, address)?;
        ch.write(
            out,
            dma::BUSINFO,
            match end {
                End::Writer => 4 << 4,
                End::Reader => 7 << 4,
            },
        )?;
        ch.write(out, dma::VOTF_EN, 1)?;
        ch.write(out, dma::ENABLE, 1)
    }
}

const fn ratio(input: u32, output: u32) -> u32 {
    (((input as u64) << 20) / output as u64) as u32
}

/// Role of the common DMA channel in the transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum End {
    /// RGBP decomposition writeback. Use the virtual-link cache hint.
    Writer,
    /// MCSC DJAG input. Use the last-access cache hint.
    Reader,
}
