//! GDC revision capabilities.
use crate::{Invalid, Result, Timeouts, regs};
use pablo_cmdq::{self as q, Masks, wire::Addressing};

/// Exact IP_VERSION words from Samsung GDC version tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Revision {
    /// 10.0, early 10-bit SBWC rate.
    V10Evt0 = 0x1000_0000,
    /// 10.1, larger maximum height.
    V10Evt1 = 0x1001_0000,
    /// 10.1.1 with 32-bit C-loader.
    V1011 = 0x1001_0001,
    /// 11.0 with 36-bit addressing and stream output.
    V11 = 0x1100_0000,
    /// 11.20 with footprint-reduced lossy compression.
    V1120 = 0x1120_0000,
}
impl Revision {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x1000_0000 => Self::V10Evt0,
            0x1001_0000 => Self::V10Evt1,
            0x1001_0001 => Self::V1011,
            0x1100_0000 => Self::V11,
            0x1120_0000 => Self::V1120,
            _ => return None,
        })
    }
}

impl Revision {
    /// Wide DMA and streaming support.
    #[inline]
    #[must_use]
    pub const fn wide(self) -> bool {
        matches!(self, Self::V11 | Self::V1120)
    }
    /// Per-channel address format.
    #[inline]
    #[must_use]
    pub const fn addressing(self) -> Addressing {
        if self.wide() {
            Addressing::Bits36
        } else {
            Addressing::Bits32
        }
    }
    /// Mode for DMA loading of register images.
    #[inline]
    #[must_use]
    pub const fn loader(self) -> Option<Addressing> {
        match self {
            Self::V10Evt0 | Self::V10Evt1 => None,
            _ => Some(self.addressing()),
        }
    }
    /// Largest frame, in pixels.
    #[inline]
    #[must_use]
    pub const fn maximum(self) -> [u32; 2] {
        [
            16384,
            if matches!(self, Self::V10Evt0) {
                8192
            } else {
                12288
            },
        ]
    }
    pub(crate) fn dimensions(self, width: u32, height: u32) -> Result<()> {
        let [w, h] = self.maximum();
        if width < 96 || width > w || height < 64 || height > h || (width | height) & 1 != 0 {
            return Err(Invalid::Geometry.into());
        }
        Ok(())
    }
}

/// Immutable hardware selection and operation bounds.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Exact version required at start.
    pub revision: Revision,
    /// Poll intervals and timeouts.
    pub timeouts: Timeouts,
}
impl Config {
    /// Samsung queue bounds for a known revision.
    #[inline]
    #[must_use]
    pub const fn new(revision: Revision) -> Self {
        Self {
            revision,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Hardware interrupt, loader and transport settings.
    #[must_use]
    pub const fn queue(self) -> q::Config {
        let auxiliary = if self.revision.wide() { 31 } else { 7 };
        q::Config {
            version: self.revision as u32,
            enabled: Masks {
                pipeline: 0x3fff_ffff,
                auxiliary,
                command: 255,
            },
            fatal: Masks {
                pipeline: q::regs::ERRORS,
                auxiliary,
                command: 0xfd,
            },
            groups: 255,
            max_frames: 1,
            addressing: self.revision.loader(),
            loader_gate: if self.revision.loader().is_some() {
                Some(regs::LOADER_RDMA)
            } else {
                None
            },
            vertical_blank: false,
            auto_clock: true,
            timeouts: self.timeouts,
        }
    }
}
