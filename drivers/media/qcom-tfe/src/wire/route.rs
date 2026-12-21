//! TFE 530 routing, input patterns and composite groups from
//! `cam_tfe530.h`, `cam_tfe_camif_resource_start`,
//! `cam_tfe_top_start` and `cam_tfe_bus_get_wm_idx`.
use crate::{Invalid, Result, Unsupported};
use csi2::Bayer;

/// Input bank in register order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Path {
    /// Pixel interface.
    Camif,
    /// Raw interface zero.
    Rdi0,
    /// Raw interface one.
    Rdi1,
    /// Raw interface two.
    Rdi2,
}
impl Path {
    /// Register bank order.
    pub const ALL: [Self; 4] = [Self::Camif, Self::Rdi0, Self::Rdi1, Self::Rdi2];
    /// Input mask.
    #[must_use]
    pub const fn flag(self) -> Paths {
        Paths(1 << self as u8)
    }
    /// Decode SOF, EOF and epoch bits of IRQ status word one.
    #[must_use]
    pub const fn events(self, status: u32) -> u8 {
        ((status >> (4 * self as u8)) & 15) as u8
    }
}
hw::flags! {
    /// Capture input selection.
    pub struct Paths(u8) {
        /// Pixel interface.
        CAMIF=0,"CAMIF";
        /// Raw interface zero.
        RDI0=1,"RDI0";
        /// Raw interface one.
        RDI1=2,"RDI1";
        /// Raw interface two.
        RDI2=3,"RDI2";
    }
}

/// Output port. RDI2 and PDAF occupy the same write master.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Port {
    /// Bayer image.
    Full,
    /// Ideal raw image.
    RawDump,
    /// Tintless Bayer grid.
    Tintless,
    /// HDR histogram.
    Histogram,
    /// AWB Bayer grid.
    Awb,
    /// Exposure grid.
    Exposure,
    /// Bayer focus statistics.
    Focus,
    /// Raw interface zero.
    Rdi0,
    /// Raw interface one.
    Rdi1,
    /// Raw interface two.
    Rdi2,
    /// Phase detection autofocus.
    Pdaf,
}
hw::flags! {
    /// Output port selection.
    pub struct Outputs(u16) {
        /// Bayer image.
        FULL=0,"FULL";
        /// Ideal raw image.
        RAW_DUMP=1,"RAW_DUMP";
        /// Tintless Bayer grid.
        TINTLESS=2,"TINTLESS";
        /// HDR histogram.
        HDR_BHIST=3,"HDR_BHIST";
        /// AWB Bayer grid.
        AWB_BG=4,"AWB_BG";
        /// Exposure grid.
        HDR_BE=5,"HDR_BE";
        /// Bayer focus statistics.
        BF=6,"BF";
        /// Raw interface zero.
        RDI0=7,"RDI0";
        /// Raw interface one.
        RDI1=8,"RDI1";
        /// Raw interface two.
        RDI2=9,"RDI2";
        /// Phase detection autofocus.
        PDAF=10,"PDAF";
    }
}

impl Port {
    /// Port selection order.
    pub const ALL: [Self; 11] = [
        Self::Full,
        Self::RawDump,
        Self::Tintless,
        Self::Histogram,
        Self::Awb,
        Self::Exposure,
        Self::Focus,
        Self::Rdi0,
        Self::Rdi1,
        Self::Rdi2,
        Self::Pdaf,
    ];
    /// Output mask.
    #[must_use]
    pub const fn flag(self) -> Outputs {
        Outputs(1 << self as u8)
    }
    /// DMA client index.
    #[must_use]
    pub const fn wm(self) -> usize {
        match self {
            Self::Pdaf => 9,
            _ => self as usize,
        }
    }
    /// Memory interface identifier for fault reporting.
    #[must_use]
    pub const fn mid(self) -> u8 {
        16 + self.wm() as u8
    }
    /// Completion group, from zero through seven.
    #[must_use]
    pub const fn group(self) -> u8 {
        [0, 1, 2, 2, 3, 3, 4, 5, 6, 7, 7][self as usize]
    }
    /// Bus register-update group.
    #[must_use]
    pub const fn rup(self) -> u8 {
        [0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 3][self as usize]
    }
    /// Physical producer. PDAF consumes CAMIF pixels while sharing
    /// register-update and completion groups with RDI2.
    #[must_use]
    pub const fn path(self) -> Path {
        match self {
            Self::Rdi0 => Path::Rdi0,
            Self::Rdi1 => Path::Rdi1,
            Self::Rdi2 => Path::Rdi2,
            _ => Path::Camif,
        }
    }
    /// Variable-length statistics output.
    #[must_use]
    pub const fn statistics(self) -> bool {
        matches!(
            self,
            Self::Tintless | Self::Histogram | Self::Awb | Self::Exposure | Self::Focus
        )
    }
    /// Linux `cam_tfe_bus_can_be_secure`. All eligible write masters
    /// on one bus must agree on the protection mode. PDAF shares WM9
    /// with RDI2, but only the RDI2 route can be protected.
    #[must_use]
    pub const fn supports_protection(self) -> bool {
        matches!(
            self,
            Self::Full | Self::RawDump | Self::Rdi0 | Self::Rdi1 | Self::Rdi2
        )
    }
}

/// Pixel pattern encoded at bit 24 of the input configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pattern {
    /// Bayer sensor phase.
    Bayer(Bayer),
    /// Y Cb Y Cr.
    YcbYcr,
    /// Y Cr Y Cb.
    YcrYcb,
    /// Cb Y Cr Y.
    CbYCrY,
    /// Cr Y Cb Y.
    CrYCbY,
}
impl Pattern {
    /// Unshifted input selector.
    #[must_use]
    pub const fn code(self) -> u32 {
        match self {
            Self::Bayer(Bayer::Rggb) => 0,
            Self::Bayer(Bayer::Grbg) => 1,
            Self::Bayer(Bayer::Bggr) => 2,
            Self::Bayer(Bayer::Gbrg) => 3,
            Self::YcbYcr => 4,
            Self::YcrYcb => 5,
            Self::CbYCrY => 6,
            Self::CrYCbY => 7,
        }
    }
}

/// Standalone or dual-frontend pixel synchronization.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Sync {
    /// Local register update.
    #[default]
    Local,
    /// Transmit updates to the other (right) zero-based TFE index.
    Master(u8),
    /// Accept updates from the other (left) zero-based TFE index.
    Slave(u8),
}
impl Sync {
    /// External register-update mode.
    #[must_use]
    pub const fn slave(self) -> bool {
        matches!(self, Self::Slave(_))
    }
    /// Enable dual completion synchronization for the active groups.
    #[must_use]
    pub const fn composite(self, groups: u8) -> [u32; 2] {
        let m = groups as u32;
        match self {
            Self::Local => [0, 0],
            Self::Master(_) => [m << 16, m],
            Self::Slave(_) => [(m << 16) | m, m],
        }
    }
    pub(crate) fn bits(self) -> Result<u32> {
        match self {
            Self::Local => Ok(0),
            Self::Master(i) | Self::Slave(i) if i < 3 => {
                Ok(((u32::from(i) + 1) << 18) | 2 | u32::from(self.slave()))
            }
            _ => Err(Unsupported::Sync.into()),
        }
    }
}

/// Sensor-specific PDAF geometry supplied as hardware crop and sampling
/// fields. A PDAF stream also needs its output geometry in [`super::Stream`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pdaf {
    /// Horizontal and vertical crop configuration.
    pub crop: [u32; 2],
    /// Line and pixel skip pattern.
    pub skip: [u32; 2],
    /// Hardware period fields.
    pub period: u32,
}

/// Pixel interface timing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Camif {
    /// Input phase.
    pub pattern: Pattern,
    /// Number of active lines in the incoming region.
    pub lines: u16,
    /// Sensor vertical blanking. Use zero for a test generator.
    pub vbi: u16,
    /// Optional phase-detection extraction.
    pub pdaf: Option<Pdaf>,
    /// Dual operation and source.
    pub sync: Sync,
}
impl Camif {
    /// Standalone sensor timing.
    #[must_use]
    pub const fn new(pattern: Pattern, lines: u16, vbi: u16) -> Self {
        Self {
            pattern,
            lines,
            vbi,
            pdaf: None,
            sync: Sync::Local,
        }
    }
    /// First epoch halfway through the requested timing, clamped to
    /// active lines. The second retains the hardware driver's line 20.
    pub fn epoch(self) -> Result<u32> {
        let end = u32::from(self.lines.checked_sub(1).ok_or(Invalid::Timing)?);
        let first = u32::midpoint(end, u32::from(self.vbi)).min(end);
        Ok((first << 16) | 0x14)
    }
    /// Core configuration with delay-line enable and RDI2 source.
    pub fn core(self) -> Result<u32> {
        Ok(self.sync.bits()? | (1 << 8) | (u32::from(self.pdaf.is_none()) << 2))
    }
    /// Pixel pattern, CAMIF enable and pixel and PDAF outputs.
    #[must_use]
    pub const fn module(self) -> u32 {
        (self.pattern.code() << 24) | 1 | (1 << 8) | ((self.pdaf.is_some() as u32) << 9)
    }
}
