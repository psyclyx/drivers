//! Encoder allocations. The two codecs differ in block edge and in a few
//! control records, so one description covers both.
use super::{DMA, Kind, Shape, align, dma};
use crate::{Invalid, Result, Unsupported};
use vidc_hfi::gen2::RateControl;
use video::Codec;

/// Prediction structure that decides how many pictures the encoder keeps.
/// Every field counts pictures or layers and zero disables it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct References {
    /// Consecutive bidirectional pictures.
    pub bidirectional: u8,
    /// Long-term references.
    pub long_term: u8,
    /// Temporal layers in total for forward prediction.
    pub forward_layers: u8,
    /// Temporal layers in total for hierarchical bidirectional prediction.
    pub bidirectional_layers: u8,
}
impl References {
    /// Reconstructed pictures including the current one.
    /// linux: `HFI_IRIS3_ENC_RECON_BUF_COUNT`.
    pub const fn pictures(self, codec: Codec) -> u32 {
        let layers = self.forward_layers as u32;
        let mut count = if self.bidirectional != 0 { 2 } else { 1 };
        if layers > 1 {
            count = if matches!(codec, Codec::Hevc) {
                layers.div_ceil(2)
            } else if layers < 4 {
                layers - 1
            } else {
                layers
            };
        }
        count += self.long_term as u32;
        if self.bidirectional_layers > 1 {
            count = self.bidirectional_layers as u32;
        }
        count + 1
    }
    /// Raw pictures the encoder needs before it returns one.
    /// linux: `HFI_IRIS3_ENC_MIN_INPUT_BUF_COUNT`.
    pub const fn inputs(self) -> u32 {
        if self.bidirectional_layers >= 2 {
            (1 << (self.bidirectional_layers - 1)) + 2
        } else {
            3
        }
    }
    /// Temporal layers above the base layer.
    pub const fn enhancement(self) -> u32 {
        let layers = if self.forward_layers > self.bidirectional_layers {
            self.forward_layers
        } else {
            self.bidirectional_layers
        };
        layers.saturating_sub(1) as u32
    }
    /// Bidirectional pictures the layers imply. The engine makes them only
    /// for hierarchical prediction.
    /// linux: `msm_vidc_adjust_b_frame`.
    pub const fn expected(self) -> u8 {
        match self.bidirectional_layers {
            0 | 1 => 0,
            2 => 1,
            3 => 3,
            _ => 7,
        }
    }
    const fn valid(self) -> bool {
        self.bidirectional <= 7
            && self.long_term <= 5
            && self.forward_layers <= 6
            && self.bidirectional_layers <= 6
            && (self.forward_layers == 0 || self.bidirectional_layers == 0)
    }
}

/// Encoder allocations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Encode {
    /// Elementary stream.
    pub codec: Codec,
    /// Coded picture before any rotation.
    pub shape: Shape,
    /// Bitstream policy.
    pub rate: RateControl,
    /// Entropy coding runs one frame behind the pixel pipes.
    pub staged: bool,
    /// Sample depth above eight bits.
    pub deep: bool,
    /// Input differs from the coded size.
    pub scaled: bool,
    /// Prediction structure.
    pub references: References,
}

impl Encode {
    /// Reject configurations the vendor tables do not define.
    pub const fn check(self) -> Result<Self> {
        match self.codec {
            Codec::Hevc => {}
            Codec::H264 if !self.deep => {}
            Codec::H264 => return Err(crate::Error::Unsupported(Unsupported::Format)),
            _ => return Err(crate::Error::Unsupported(Unsupported::Codec)),
        }
        if !self.references.valid() {
            return Err(crate::Error::Invalid(Invalid::Parameters));
        }
        // Lossless coding stops at 4K, `LOSSLESS_FRAME_WIDTH`.
        if matches!(self.rate, RateControl::Lossless)
            && (self.shape.width > 4096
                || self.shape.height > 4096
                || !matches!(self.codec, Codec::Hevc))
        {
            return Err(crate::Error::Invalid(Invalid::Geometry));
        }
        Ok(self)
    }
    const fn hevc(self) -> bool {
        matches!(self.codec, Codec::Hevc)
    }
    const fn edge(self) -> u32 {
        if self.hevc() { 32 } else { 16 }
    }
    // Coded size in whole blocks.
    const fn coded(self) -> (u32, u32) {
        (
            align(self.shape.width, self.edge()),
            align(self.shape.height, self.edge()),
        )
    }

    /// Bytes for one buffer, zero when the session has no use for it.
    pub const fn bytes(self, kind: Kind) -> Result<u32> {
        let e = match self.check() {
            Ok(e) => e,
            Err(error) => return Err(error),
        };
        Ok(match kind {
            Kind::Bin => e.bin(),
            Kind::Comv => e.comv(),
            Kind::NonComv => e.non_comv(),
            Kind::Line => e.line(),
            Kind::Dpb => e.picture(),
            Kind::Arp => 204_800,
            Kind::Vpss if e.scaled => e.picture(),
            Kind::Vpss | Kind::Partial | Kind::Persist => 0,
        })
    }
    /// Number of buffers of one kind.
    pub const fn count(self, kind: Kind) -> Result<u32> {
        match self.bytes(kind) {
            Err(error) => Err(error),
            Ok(0) => Ok(0),
            Ok(_) if matches!(kind, Kind::Dpb) => Ok(self.references.pictures(self.codec)),
            Ok(_) => Ok(1),
        }
    }
    /// Size of one output buffer.
    /// linux: `HFI_BUFFER_BITSTREAM_ENC`, sized for ten bits for any HEVC.
    pub const fn bitstream(self) -> Result<u32> {
        if let Err(error) = self.check() {
            return Err(error);
        }
        let area = align(self.shape.width, 32) * align(self.shape.height, 32);
        let mut bytes = area * 3;
        if area > 4096 * 2176 {
            bytes >>= 3;
        } else if area > 1280 * 720 {
            bytes >>= 2;
        }
        if matches!(self.rate, RateControl::Quality | RateControl::Off) && bytes < area * 3 / 2 {
            bytes <<= 1;
        }
        if self.hevc() {
            bytes += bytes >> 2;
        }
        Ok(align(bytes, 4096))
    }

    // SIZE_BIN_BITSTREAM_ENC, SIZE_ENC_SINGLE_PIPE and BUFFER_BIN_ENC.
    const fn bin(self) -> u32 {
        let Shape {
            width,
            height,
            pipes,
        } = self.shape;
        let (coded_width, coded_height) = self.coded();
        let area = coded_width * coded_height;
        let lossless = matches!(self.rate, RateControl::Lossless);
        let sao = 64 * (((width + 32) * (height + 32)) >> 10) + 384;
        let (one, copies) = if self.staged {
            let mut stream = if matches!(self.rate, RateControl::Quality | RateControl::Off) {
                (area * 3) >> 1
            } else {
                let mut stream = area * 3;
                if lossless {
                    stream = (stream * 3) >> 2;
                } else if area > 4096 * 2176 {
                    stream >>= 3;
                } else if area > 480 * 320 {
                    stream >>= 2;
                }
                if self.deep {
                    stream = (stream * 5) >> 2;
                }
                stream
            };
            stream = dma(stream);
            (dma(stream * 17 / 10), 3)
        } else if !self.hevc() || pipes > 1 {
            (dma(area * 3), 1)
        } else {
            // One HEVC pipe writes the stream directly and only needs the
            // line buffers of the entropy coder.
            return dma(width) + dma(height.div_ceil(32) * 80) + dma(sao) + 512;
        };
        let mut pipe = if area > 3840 * 2160 { one / pipes } else { one };
        if lossless {
            pipe <<= 1;
        }
        dma(dma(sao + dma(pipe)) * pipes) * copies + 512
    }

    // HFI_BUFFER_COMV_ENC.
    const fn comv(self) -> u32 {
        let (w, h) = self.shape.blocks(self.edge());
        let (mw, mh) = self.shape.blocks(16);
        let vectors = if self.hevc() {
            16 * (w * h * 4 + 32)
        } else {
            48 * (w * h + 32)
        };
        dma(vectors) * self.references.pictures(self.codec) + dma(mw.div_ceil(8) * 32 * mh) * 6
    }

    // HFI_BUFFER_NON_COMV_ENC with SIZE_FRAME_RC_BUF_SIZE.
    const fn non_comv(self) -> u32 {
        let (w, h) = self.shape.blocks(self.edge());
        let blocks = w * h;
        let pipes = self.shape.pipes;
        let mut rate = (256 + 16 * (14 + h.div_ceil(8))) * 11;
        if pipes > 1 {
            rate = dma(rate) * pipes;
        }
        let rate = align(rate, 512) * 6;
        let padded = h * (w + 8);
        let luts = if self.deep { 8192 } else { 0 };
        let slice = if self.hevc() { 256 } else { 0 };
        dma(256 + blocks * 16)
            + dma(20_480)
            + 2048
            + 4096
            + rate
            + dma(256 + 4 * blocks)
            + dma(256 + blocks / 8)
            + 8192 * 4 * 3
            + 256 * 13
            + dma(16 * padded.div_ceil(8)) * 2
            + dma(align(blocks * 2, 8) * 3)
            + luts
            + slice
    }

    // HFI_BUFFER_LINE_ENC_IRIS4 and the engines it sums.
    const fn line(self) -> u32 {
        let (width, height) = self.coded();
        let edge = self.edge();
        let pipes = self.shape.pipes;
        let deep = self.deep as u32;

        // Stream encoder and mode decision keep the same two records.
        let mut left = if self.hevc() {
            height / 32 * 64
        } else {
            align(height / 16 * 80, 32)
        };
        if pipes > 1 {
            left = dma(left + 512) * pipes;
        }
        let stream = dma(dma(width) + dma(left));

        let transform = dma(((1 + deep) * 3 * height).div_ceil(pipes)) * pipes
            + dma(32 * (width / edge) / pipes) * pipes
            + dma((2 + deep) * width);

        let filter = self.line_filter(width, height);
        let scaler = dma(self.line_scaler(width, height));

        // The vendor sum adds the luma share of the second writer twice
        // instead of adding luma and chroma. Both shares are equal.
        let writer = width.div_ceil(16) * 128;
        let second = {
            let rows = dma(2 * 6 * 64 * height / 8) * pipes;
            if rows > writer * 2 { rows } else { writer * 2 }
        };
        let output = dma(writer * 2 + second * 2);
        let entropy = dma(256 + 16 * (width / 16));

        2 * stream + dma(transform) + filter + scaler + output + entropy
    }

    // SIZE_FE_LB. Control records always take the ten-bit layout.
    const fn line_filter(self, width: u32, height: u32) -> u32 {
        const fn unit(size: u32, deep: bool) -> u32 {
            dma(if deep { 128 * (size + 1) } else { size * 64 })
        }
        let edge = self.edge();
        let pipes = self.shape.pipes;
        let rows = (height / edge).div_ceil(pipes);
        let columns = width / edge;
        let luma = edge / 8;
        let chroma = edge / 16;
        (unit(2, true) + unit(luma, self.deep) + unit(chroma * 2, self.deep)) * rows * pipes
            + (unit(1, true) + unit(luma + 1, self.deep) + unit(2 * (chroma + 1), self.deep))
                * columns
            + unit(1, true) * rows * pipes
            + 2 * DMA * pipes
            + unit(1, true) * columns
            + 2 * DMA
            + dma(16 * (width / 32))
            + dma(2020 * (width / 32))
    }

    // SIZE_VPSS_LINE_BUF.
    const fn line_scaler(self, width: u32, height: u32) -> u32 {
        let pipes = self.shape.pipes;
        let long = if width > height { width } else { height };
        let top = (long * 2).div_ceil(4) * 16 + 256 + long.div_ceil(4) * 16 + 256;
        let left = 8192 / 4 * 32 + 64 + (long * 2).div_ceil(4) * 32 + 64;
        left * 2 * pipes + top * 2 + (width + 1) * 8 + height * 8 * pipes
    }

    // HFI_BUFFER_DPB_ENC. Chroma metadata is counted at the luma size.
    const fn picture(self) -> u32 {
        let Shape { width, height, .. } = self.shape;
        let (stride, tile, rows) = if self.deep {
            (align(width.div_ceil(192) * 256, 128), 48, 4)
        } else {
            (align(width, 128), 32, 8)
        };
        let luma = stride * align(height, 32);
        let half = if self.deep {
            height.div_ceil(2)
        } else {
            height / 2
        };
        let chroma = stride * align(half, 32);
        let metadata = align(
            align(width.div_ceil(tile), 64) * align(height.div_ceil(rows), 16),
            4096,
        );
        if self.deep {
            align(luma, 4096) + align(chroma, 4096) + 2 * metadata
        } else {
            luma + chroma + 2 * metadata
        }
    }
}
