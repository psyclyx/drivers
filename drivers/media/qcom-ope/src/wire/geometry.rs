//! Input and output arena validation and stripe register construction.
//! Linux `cam_ope_bus_rd_update` and `cam_ope_bus_wr_update`.
use super::{Alignment, Chroma, Pack, Pattern, Port, Tuning, Unpack};
use crate::{Invalid, Result, regs as r};
use csi2::Bayer;
use hw::Reg;

/// Two nonoverlapping DMA arenas entirely within the 32-bit aperture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    pub(crate) input: u32,
    input_len: u32,
    pub(crate) output: u32,
    output_len: u32,
    protected: bool,
}
impl Layout {
    /// Validate input and output address ranges once, before MMIO.
    pub fn new(input: u64, input_len: usize, output: u64, output_len: usize) -> Result<Self> {
        fn check(base: u64, len: usize) -> Result<(u32, u32)> {
            let base = u32::try_from(base).map_err(|_| Invalid::Buffer)?;
            let len = u32::try_from(len).map_err(|_| Invalid::Buffer)?;
            if len == 0 || !base.is_multiple_of(64) || base.checked_add(len - 1).is_none() {
                return Err(Invalid::Buffer.into());
            }
            Ok((base, len))
        }
        let (input, input_len) = check(input, input_len)?;
        let (output, output_len) = check(output, output_len)?;
        if input <= output + (output_len - 1) && output <= input + (input_len - 1) {
            return Err(Invalid::Overlap.into());
        }
        Ok(Self {
            input,
            input_len,
            output,
            output_len,
            protected: false,
        })
    }
    pub(crate) const fn secure(mut self) -> Self {
        self.protected = true;
        self
    }
    /// The command sets the read bus security word for protected memory.
    #[must_use]
    pub const fn is_protected(self) -> bool {
        self.protected
    }
    /// Arena lengths in bytes, input then output.
    #[must_use]
    pub const fn capacities(self) -> (u32, u32) {
        (self.input_len, self.output_len)
    }
}

/// One rectangular region of a DMA arena. Width counts storage samples,
/// including both components for interleaved chroma.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plane {
    /// First byte relative to the start of the arena.
    pub offset: u32,
    /// Samples per line.
    pub width: u16,
    /// Lines.
    pub height: u16,
    /// Distance between successive lines in bytes.
    pub stride: u32,
}
impl Plane {
    /// Describe a rectangle. Validation is packing-specific.
    #[must_use]
    pub const fn new(offset: u32, width: u16, height: u16, stride: u32) -> Self {
        Self {
            offset,
            width,
            height,
            stride,
        }
    }

    /// Exclusive byte end, including any horizontal byte displacement
    /// in `row_bytes`. A packing group may not cross into the next line.
    #[inline]
    pub fn end(self, row_bytes: u32) -> Result<u32> {
        if self.width == 0 || self.height == 0 || row_bytes == 0 || self.stride < row_bytes {
            return Err(Invalid::Geometry.into());
        }
        self.stride
            .checked_mul(u32::from(self.height - 1))
            .and_then(|v| v.checked_add(row_bytes))
            .and_then(|v| v.checked_add(self.offset))
            .ok_or(Invalid::Buffer.into())
    }
    /// Read bus image geometry. Width occupies the high halfword.
    #[must_use]
    pub const fn read_size(self) -> u32 {
        ((self.width as u32) << 16) | (self.height as u32)
    }
    /// Write bus image geometry. Height occupies the high halfword.
    #[must_use]
    pub const fn write_size(self) -> u32 {
        ((self.height as u32) << 16) | (self.width as u32)
    }
}

/// One read master.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Read {
    /// Source rectangle.
    pub plane: Plane,
    /// Storage format.
    pub unpack: Unpack,
    /// Sample alignment.
    pub alignment: Alignment,
}
impl Read {
    /// Least-significant-bit alignment.
    #[must_use]
    pub const fn new(plane: Plane, unpack: Unpack) -> Self {
        Self {
            plane,
            unpack,
            alignment: Alignment::Low,
        }
    }
    /// Exclusive end of this rectangle in the input arena.
    #[inline]
    pub fn end(self) -> Result<u32> {
        self.plane.end(
            self.unpack
                .bytes(self.plane.width)
                .ok_or(Invalid::Geometry)?,
        )
    }
}

/// One write master.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Write {
    /// Destination rectangle.
    pub plane: Plane,
    /// Storage format.
    pub pack: Pack,
    /// Sample alignment.
    pub alignment: Alignment,
    /// Horizontal placement in storage samples, on a complete packing group.
    pub x_init: u16,
}
impl Write {
    /// First horizontal position, least-significant-bit alignment.
    #[must_use]
    pub const fn new(plane: Plane, pack: Pack) -> Self {
        Self {
            plane,
            pack,
            alignment: Alignment::Low,
            x_init: 0,
        }
    }
    /// Exclusive end of this rectangle in the output arena.
    #[inline]
    pub fn end(self) -> Result<u32> {
        let width = self.pack.bytes(self.plane.width).ok_or(Invalid::Geometry)?;
        let left = if self.x_init == 0 {
            0
        } else {
            self.pack.bytes(self.x_init).ok_or(Invalid::Geometry)?
        };
        self.plane.end(left + width)
    }
}

/// CCIF stripe location in the original frame, including across
/// arbitration boundaries. Linux `OPE_STRIPE_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Location {
    /// A frame in a single stripe.
    Full = 0,
    /// Leftmost stripe.
    Left = 1,
    /// Rightmost stripe.
    Right = 2,
    /// Interior stripe.
    Middle = 3,
}
impl Location {
    /// From a global stripe index and total frame stripe count.
    pub fn at(index: usize, count: usize) -> Result<Self> {
        if count > 48 || index >= count {
            return Err(Invalid::Stripes.into());
        }
        Ok(if count == 1 {
            Self::Full
        } else if index == 0 {
            Self::Left
        } else if index + 1 == count {
            Self::Right
        } else {
            Self::Middle
        })
    }
    /// Input metadata.
    #[must_use]
    pub const fn metadata(self, p: Pattern) -> u32 {
        (p.code() << 2) | (self as u32)
    }
}

/// One hardware GO operation. Omit a master to disable it for this stripe.
/// Enabled outputs may differ from one stripe to the next.
#[derive(Debug, Clone, Copy)]
pub struct Stripe<'a> {
    /// Input mosaic or component order.
    pub pattern: Pattern,
    /// Mandatory first read master.
    pub input: Read,
    /// Optional second read master for chroma.
    pub chroma: Option<Read>,
    /// Independent write masters indexed by [`Port`].
    pub outputs: [Option<Write>; 8],
    /// Per-stripe image processing parameters.
    pub tuning: &'a [Tuning<'a>],
}
impl Stripe<'_> {
    /// Raw input with one read master.
    #[must_use]
    pub const fn raw(phase: Bayer, input: Read) -> Self {
        Self {
            pattern: Pattern::Bayer(phase),
            input,
            chroma: None,
            outputs: [None; 8],
            tuning: &[],
        }
    }
    /// Eight-bit two-plane input.
    #[must_use]
    pub const fn semiplanar(order: Chroma, luma: Plane, chroma: Plane) -> Self {
        Self {
            pattern: Pattern::YcbYcr,
            input: Read::new(luma, Unpack::Plain8),
            chroma: Some(Read::new(chroma, order.unpack())),
            outputs: [None; 8],
            tuning: &[],
        }
    }
    /// Add a write client without displacing a previous one.
    pub fn output(mut self, p: Port, w: Write) -> Result<Self> {
        if self.outputs[p as usize].replace(w).is_some() {
            return Err(Invalid::Planes.into());
        }
        Ok(self)
    }
    /// Add paired video or display luma and chroma write clients.
    pub fn semiplanar_output(
        self,
        luma_port: Port,
        order: Chroma,
        luma: Plane,
        chroma: Plane,
    ) -> Result<Self> {
        let c = match luma_port {
            Port::VideoY => Port::VideoC,
            Port::DisplayY => Port::DisplayC,
            _ => return Err(Invalid::Planes.into()),
        };
        self.output(luma_port, Write::new(luma, Pack::Plain8))?
            .output(c, Write::new(chroma, order.pack()))
    }

    /// Validate both input planes and each enabled write master.
    /// Reject overlapping output spans, including interline padding.
    pub fn validate(&self, m: Layout) -> Result<()> {
        if self.input.end()? > m.input_len {
            return Err(Invalid::Buffer.into());
        }
        if let Some(c) = self.chroma {
            if matches!(self.pattern, Pattern::Bayer(_)) {
                return Err(Invalid::Planes.into());
            }
            if c.end()? > m.input_len {
                return Err(Invalid::Buffer.into());
            }
        }
        let mut spans = [(0, 0); 8];
        let mut used = 0;
        for w in self.outputs.iter().flatten() {
            let start = w.plane.offset;
            let end = w.end()?;
            if end > m.output_len {
                return Err(Invalid::Buffer.into());
            }
            if spans[..used].iter().any(|&(a, b)| start < b && a < end) {
                return Err(Invalid::Overlap.into());
            }
            spans[used] = (start, end);
            used += 1;
        }
        if used == 0 {
            return Err(Invalid::Planes.into());
        }
        Ok(())
    }

    /// Emit the output clients first, input clients next and GO last.
    /// Caller validates this stripe and the subsampling group beforehand.
    pub(crate) fn registers(
        &self,
        m: Layout,
        position: Location,
        sampling: Option<(u32, u32)>,
        mut set: impl FnMut(Reg<u32>, u32),
    ) {
        for (i, w) in self.outputs.iter().enumerate() {
            let reg = |v: Reg<u32>| v.at(i, 0x100);
            set(reg(r::WM_CORE), u32::from(w.is_some()));
            if let Some(w) = w {
                set(reg(r::WM_ADDRESS), m.output + w.plane.offset);
                set(reg(r::WM_SIZE), w.plane.write_size());
                set(reg(r::WM_X_INIT), u32::from(w.x_init));
                set(reg(r::WM_STRIDE), w.plane.stride);
                set(reg(r::WM_PACK), w.pack.word(w.alignment));
            }
            if let Some((period, pattern)) = sampling {
                set(reg(r::WM_PERIOD), period);
                set(reg(r::WM_PATTERN), pattern);
            }
        }
        // Linux ope_bus_rd.c writes the acquire mode before the read
        // clients. Both clients share this security register.
        set(r::RD_SECURITY, u32::from(m.is_protected()));
        for (i, v) in [Some(self.input), self.chroma].into_iter().enumerate() {
            let reg = |r: Reg<u32>| r.at(i, 0xa0);
            set(reg(r::RM_CORE), u32::from(v.is_some()));
            if let Some(v) = v {
                set(reg(r::RM_META), position.metadata(self.pattern));
                set(reg(r::RM_ADDRESS), m.input + v.plane.offset);
                set(reg(r::RM_SIZE), v.plane.read_size());
                set(reg(r::RM_STRIDE), v.plane.stride);
                set(reg(r::RM_UNPACK), v.unpack.word(v.alignment));
                set(reg(r::RM_LATENCY), 4096);
            }
        }
        set(r::RD_GO, 1);
    }
}
