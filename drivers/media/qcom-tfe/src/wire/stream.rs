//! Output packing and address-generator fields. See
//! `cam_tfe_bus_acquire_rdi_wm`, `cam_tfe_bus_acquire_wm`,
//! `cam_tfe_bus_update_hfr` and `cam_tfe_bus_update_wm`.
use crate::{Invalid, Path, Port, Result, Unsupported};
use csi2::Raw;

/// Buffer representation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    /// CSI-2 packed samples.
    Mipi(Raw),
    /// Unpacked eight-bit values.
    Plain8,
    /// One sample in a 16-bit word.
    Plain16(Raw),
    /// Opaque byte payload on a raw interface. Width is in bytes.
    Bytes,
    /// Variable-length statistics, written in units of 64 bits.
    Statistics,
}
impl Format {
    /// Exact bytes occupied by a nonempty line, excluding bus padding.
    pub fn row(self, width: u16) -> Result<u32> {
        if width == 0 {
            return Err(Invalid::Geometry.into());
        }
        let width = u32::from(width);
        match self {
            Self::Mipi(raw) => raw.row_bytes(width).ok_or_else(|| Invalid::Geometry.into()),
            Self::Plain8 | Self::Bytes => Ok(width),
            Self::Plain16(_) => Ok(width * 2),
            Self::Statistics => Err(Unsupported::Format.into()),
        }
    }
    /// TFE packer selector. RDI data reaches the write master already
    /// formatted by the decoder. Pixel plain16 output uses MSB alignment.
    #[inline]
    pub fn packer(self, port: Port) -> Result<u32> {
        if port.statistics() {
            return if self == Self::Statistics {
                Ok(10)
            } else {
                Err(Unsupported::Format.into())
            };
        }
        if port.path() != Path::Camif {
            return match self {
                Self::Mipi(
                    Raw::Bits6 | Raw::Bits8 | Raw::Bits10 | Raw::Bits12 | Raw::Bits14 | Raw::Bits16,
                )
                | Self::Plain8
                | Self::Plain16(Raw::Bits10 | Raw::Bits12 | Raw::Bits14 | Raw::Bits16)
                | Self::Bytes => Ok(10),
                _ => Err(Unsupported::Format.into()),
            };
        }
        match self {
            Self::Plain8 => Ok(1),
            Self::Plain16(Raw::Bits10) => Ok(0x15),
            Self::Plain16(Raw::Bits12) => Ok(0x16),
            Self::Mipi(Raw::Bits8) if port != Port::Pdaf => Ok(1),
            Self::Mipi(Raw::Bits10) if port != Port::Pdaf => Ok(12),
            Self::Mipi(Raw::Bits12) if port != Port::Pdaf => Ok(13),
            _ => Err(Unsupported::Format.into()),
        }
    }
}

/// Write master format mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Padded fixed-length rows.
    Line,
    /// Continuous payload delimited by frame end.
    Frame,
}

/// Repeating HFR pattern. Bit zero is the first incoming frame.
/// Interrupts may coalesce at most two captured buffers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sampling {
    /// Incoming frames in a repetition, 1 through 32.
    pub period: u8,
    /// Accepted frames.
    pub frames: u32,
    /// Accepted frames that also signal completion.
    pub interrupts: u32,
}
impl Sampling {
    /// Accept and signal every frame, as in mainline `camss-vfe-480.c`.
    pub const EVERY: Self = Self {
        period: 1,
        frames: 1,
        interrupts: 1,
    };
    /// Drop period, drop mask, IRQ period and IRQ mask. The hardware
    /// period is one less than the number of pattern positions.
    pub fn words(self) -> Result<[u32; 4]> {
        if self.period == 0
            || self.period > 32
            || self.interrupts == 0
            || self.interrupts & !self.frames != 0
        {
            return Err(Invalid::Sampling.into());
        }
        let period = u32::from(self.period);
        if self.frames & !(u32::MAX >> (32 - period)) != 0 {
            return Err(Invalid::Sampling.into());
        }
        // Begin after a signaled frame to include wraparound in the test.
        let mut bit = self.interrupts.trailing_zeros();
        let mut pending = false;
        for _ in 0..period {
            bit = if bit + 1 == period { 0 } else { bit + 1 };
            let mask = 1 << bit;
            if self.frames & mask != 0 {
                if self.interrupts & mask == 0 {
                    if pending {
                        return Err(Invalid::Sampling.into());
                    }
                    pending = true;
                } else {
                    pending = false;
                }
            }
        }
        Ok([period - 1, self.frames, period - 1, self.interrupts])
    }
}

/// One output plane and stream schedule.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stream {
    /// Output port.
    pub port: Port,
    /// Memory representation.
    pub format: Format,
    /// Active samples or opaque bytes per line.
    pub width: u16,
    /// Active rows.
    pub height: u16,
    /// Padded destination stride in bytes. Statistics use this as capacity.
    pub stride: u32,
    /// Allocated rows per buffer, including trailing alignment.
    pub slice_height: u16,
    /// Horizontal start in destination samples for a pixel stripe.
    pub stripe: u16,
    /// Line or continuous mode.
    pub mode: Mode,
    /// Capture and event selection.
    pub sampling: Sampling,
}
impl Stream {
    /// Line-based output with no extra slice padding or skipped frames.
    #[must_use]
    pub const fn new(port: Port, format: Format, width: u16, height: u16, stride: u32) -> Self {
        Self {
            port,
            format,
            width,
            height,
            stride,
            slice_height: height,
            stripe: 0,
            mode: Mode::Line,
            sampling: Sampling::EVERY,
        }
    }
    /// Statistics buffer with a caller-supplied upper bound.
    #[must_use]
    pub const fn statistics(port: Port, bytes: u32) -> Self {
        Self {
            mode: Mode::Frame,
            slice_height: 1,
            ..Self::new(port, Format::Statistics, 0, 0, bytes)
        }
    }
    /// Validate all field widths and derive byte distances before MMIO.
    #[inline]
    pub fn geometry(self) -> Result<Geometry> {
        let packer = self.format.packer(self.port)?;
        let bytes = self
            .stride
            .checked_mul(u32::from(self.slice_height))
            .ok_or(Invalid::Geometry)?;
        if bytes == 0 || !self.stride.is_multiple_of(8) {
            return Err(Invalid::Geometry.into());
        }
        if self.port.statistics() {
            if self.mode != Mode::Frame
                || self.width != 0
                || self.height != 0
                || self.stripe != 0
                || self.slice_height != 1
            {
                return Err(Invalid::Geometry.into());
            }
            return Ok(Geometry {
                size: 0,
                start: 0,
                stride: self.stride,
                packer,
                config: 0x0001_0001,
                bytes,
                row: self.stride,
            });
        }
        let raw = self.port.path() != Path::Camif;
        if self.height == 0
            || self.slice_height < self.height
            || (!raw && (self.height > 4096 || self.width > 4096))
            || (raw && self.stripe != 0)
        {
            return Err(Invalid::Geometry.into());
        }
        let row = self.format.row(self.width)?;
        let start = if self.stripe == 0 {
            0
        } else {
            self.format.row(self.stripe)?
        };
        if start + row > self.stride {
            return Err(Invalid::Geometry.into());
        }
        if self.mode == Mode::Frame {
            if !raw {
                return Err(Unsupported::Format.into());
            }
            return Ok(Geometry {
                size: 0xffff,
                start: 0,
                stride: 0xffff,
                packer,
                config: 0x0001_0001,
                bytes,
                row,
            });
        }
        let width = if raw {
            row.div_ceil(8)
        } else {
            u32::from(self.width)
        };
        Ok(Geometry {
            size: (u32::from(self.height) << 16) | width,
            start: u32::from(self.stripe),
            stride: self.stride,
            packer,
            config: 1,
            bytes,
            row,
        })
    }
}

/// Validated write-master programming fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// Height above pixel width or RDI 64-bit-word count.
    pub size: u32,
    /// Stripe start.
    pub start: u32,
    /// Hardware stride. Frame-based RDI uses the 16-bit sentinel.
    pub stride: u32,
    /// Packing selector.
    pub packer: u32,
    /// Enable and operating mode.
    pub config: u32,
    /// Allocated slice bytes and frame increment.
    pub bytes: u32,
    /// Unpadded logical row bytes, or maximum statistics size.
    pub row: u32,
}
