//! Sampling factors, MCU traversal and worst-case encoded sizes.
//! ITU-T T.81 ``A.1, A.2, A.3, B.2.2 and F.1.

use crate::{Error, Result, Tables};

/// Supported component arrangements. Chroma factors are always 1×1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sampling {
    /// Single component, one block per MCU.
    Gray,
    /// Full resolution chroma.
    Y444,
    /// Horizontal chroma decimation by two.
    Y422,
    /// Vertical chroma decimation by two.
    Y422V,
    /// Chroma decimation by two on both axes.
    Y420,
    /// Horizontal chroma decimation by four.
    Y411,
}

impl Sampling {
    /// Component count for one interleaved scan or a gray scan.
    #[inline]
    pub const fn components(self) -> usize {
        if matches!(self, Self::Gray) { 1 } else { 3 }
    }

    /// Horizontal and vertical luma sampling factors.
    #[inline]
    pub const fn factors(self) -> (u8, u8) {
        match self {
            Self::Gray | Self::Y444 => (1, 1),
            Self::Y422 => (2, 1),
            Self::Y422V => (1, 2),
            Self::Y420 => (2, 2),
            Self::Y411 => (4, 1),
        }
    }

    /// Interpret the first component's sampling byte after checking
    /// the chroma factors, if present, are 1×1.
    #[inline]
    pub const fn from_factors(components: usize, first: u8) -> Option<Self> {
        Some(match (components, first) {
            (1, 0x11) => Self::Gray,
            (3, 0x11) => Self::Y444,
            (3, 0x21) => Self::Y422,
            (3, 0x12) => Self::Y422V,
            (3, 0x22) => Self::Y420,
            (3, 0x41) => Self::Y411,
            _ => return None,
        })
    }

    /// Number of coded blocks in a minimum coded unit.
    #[inline]
    pub const fn blocks(self) -> u8 {
        let (h, v) = self.factors();
        h * v + self.components() as u8 - 1
    }

    pub(crate) const fn packed(self) -> u8 {
        let (h, v) = self.factors();
        h << 4 | v
    }
}

/// Frame and scan table selectors for one component.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Component {
    /// Distinct identifier in SOF0 and SOS.
    pub id: u8,
    /// Quantizer slot, 0 through 3.
    pub quant: u8,
    /// DC Huffman table slot, 0 or 1.
    pub dc: u8,
    /// AC Huffman table slot, 0 or 1.
    pub ac: u8,
}

impl Component {
    /// Standard luma or shared chroma table choice.
    #[inline]
    pub const fn new(id: u8, slot: u8) -> Self {
        Self {
            id,
            quant: slot,
            dc: slot,
            ac: slot,
        }
    }
}

/// Baseline JPEG frame with a single scan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Visible width in luma samples.
    pub width: u16,
    /// Visible height in luma samples.
    pub height: u16,
    /// Component count and sampling ratios.
    pub sampling: Sampling,
    /// MCUs per restart interval. Zero disables restart markers.
    pub restart: u16,
    /// Components in scan order. Only entry zero is used in gray mode.
    pub components: [Component; 3],
}

/// Location of an 8×8 block in an MCU.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Block {
    /// Zero-based index in [`Frame::components`].
    pub component: u8,
    /// Left edge in full-resolution samples, possibly inside right padding.
    pub x: u16,
    /// Top edge in full-resolution samples, possibly inside bottom padding.
    pub y: u16,
    /// Horizontal distance between consecutive samples in luma coordinates.
    pub sx: u8,
    /// Vertical distance between consecutive samples in luma coordinates.
    pub sy: u8,
}

impl Frame {
    /// Conventional Y, Cb and Cr labels and table slots. Restarts disabled.
    #[inline]
    pub const fn new(width: u16, height: u16, sampling: Sampling) -> Self {
        Self {
            width,
            height,
            sampling,
            restart: 0,
            components: [
                Component::new(1, 0),
                Component::new(2, 1),
                Component::new(3, 1),
            ],
        }
    }

    /// Active components in scan order.
    #[inline]
    pub fn active(&self) -> &[Component] {
        &self.components[..self.sampling.components()]
    }

    /// Validate dimensions, labels, selectors and referenced tables.
    pub fn validate(&self, tables: &Tables) -> Result<()> {
        if self.width == 0 || self.height == 0 {
            return Err(Error::Frame);
        }
        for (i, c) in self.active().iter().enumerate() {
            if self.components[..i].iter().any(|p| p.id == c.id) {
                return Err(Error::Frame);
            }
            if tables.quantizer(c)?.contains(&0) {
                return Err(Error::Table);
            }
            tables.dc(c)?.validate()?;
            tables.ac(c)?.validate()?;
        }
        Ok(())
    }

    /// MCU columns and rows, including edge padding.
    #[inline]
    pub const fn grid(&self) -> (u16, u16) {
        let (h, v) = self.sampling.factors();
        (
            self.width.div_ceil(8 * h as u16),
            self.height.div_ceil(8 * v as u16),
        )
    }

    /// MCU count. Each axis is at most 8192.
    #[inline]
    pub const fn mcus(&self) -> u32 {
        let (w, h) = self.grid();
        w as u32 * h as u32
    }

    /// Restart markers required between MCU intervals.
    #[inline]
    pub const fn restarts(&self) -> u32 {
        if self.restart == 0 {
            0
        } else {
            self.mcus().saturating_sub(1) / self.restart as u32
        }
    }

    /// Ceiling on scan and EOI length for any valid baseline tables and
    /// coded coefficients. The DC code has at most 16+11 bits and each
    /// of 63 AC coefficients at most 16+10 bits. Round up per block
    /// then double for byte stuffing. Add raw restart markers and EOI.
    #[inline]
    pub const fn scan_bound(&self) -> u64 {
        let blocks = self.mcus() as u64 * self.sampling.blocks() as u64;
        let bytes = (16u64 + 11 + 63 * (16 + 10)).div_ceil(8);
        blocks * 2 * bytes + 2 * self.restarts() as u64 + 2
    }

    pub(crate) fn blocks_in(
        self,
        mcu: u32,
        mut op: impl FnMut(Block, Component) -> Result<()>,
    ) -> Result<()> {
        let (h, v) = self.sampling.factors();
        let cols = u32::from(self.grid().0);
        // Each MCU axis divides 65536. Last block origins fit u16,
        // including the partial right and bottom MCU of a 65535² frame.
        let x = (mcu % cols * 8 * u32::from(h)) as u16;
        let y = (mcu / cols * 8 * u32::from(v)) as u16;
        for j in 0..v {
            for i in 0..h {
                op(
                    Block {
                        component: 0,
                        x: x + u16::from(i) * 8,
                        y: y + u16::from(j) * 8,
                        sx: 1,
                        sy: 1,
                    },
                    self.components[0],
                )?;
            }
        }
        for (component, &spec) in self.active().iter().enumerate().skip(1) {
            op(
                Block {
                    component: component as u8,
                    x,
                    y,
                    sx: h,
                    sy: v,
                },
                spec,
            )?;
        }
        Ok(())
    }
}
