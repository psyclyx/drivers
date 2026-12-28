//! What the power firmware (SCMI, Qualcomm vendor protocol) knows.
//! linux: struct uetm_config and the defines above it.
use crate::{Error, Fault, Invalid, Place, Result};
use hw::ByteSource;

/// Algorithm of the vendor protocol, "UETM". linux: SCMI_UETM_ALGO_STR.
pub const ALGORITHM: u64 = 0x5545_544d;
/// Get: number of monitors. linux: PARAM_GET_PLATFORM_CONFIG.
pub const GET_COUNT: u32 = 1;
/// Get: one record by number. linux: PARAM_GET_UETM_CONFIG.
pub const GET_RECORD: u32 = 2;
/// Set: take over the register image. linux: PARAM_SET_UETM_CONFIG.
pub const SET_CONFIG: u32 = 1;
/// Activity to start and stop. linux: START_UETM_TRACE, STOP_UETM_TRACE.
pub const TRACE: u32 = 1;
/// Packed bytes of a record.
pub const RECORD: usize = 15;

/// Where a monitor sits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// In a core.
    Core = 2,
    /// In the shared part of a cluster.
    Uncore = 4,
    /// In the matrix unit of a cluster.
    Matrix = 5,
}
impl Kind {
    /// Comparators per state. linux: UETM_CORE_CFG_NUM and siblings.
    pub const fn lanes(self) -> usize {
        match self {
            Self::Core => 1,
            Self::Uncore | Self::Matrix => 2,
        }
    }
    /// Words of the register image.
    pub const fn words(self) -> usize {
        let extra = matches!(self, Self::Uncore) as usize * 2;
        3 + 5 * 4 * self.lanes() + 4 + extra + self.lanes() + 3
    }
}
/// One monitor as the firmware describes it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Unit {
    /// Its number in all requests.
    pub index: u32,
    /// Where it sits.
    pub kind: Kind,
    /// Physical address of its registers.
    pub base: u64,
    /// Bytes to map.
    pub size: u32,
    /// Cluster.
    pub cluster: u8,
    /// Core within the cluster, for [`Kind::Core`].
    pub core: u8,
}
impl Unit {
    /// Decode a record. `None` for a kind this driver does not know.
    pub fn parse(index: u32, raw: &[u8; RECORD]) -> Option<Self> {
        Some(Self {
            index,
            kind: match raw[0] {
                2 => Kind::Core,
                4 => Kind::Uncore,
                5 => Kind::Matrix,
                _ => return None,
            },
            base: raw.u64_at(1),
            size: raw.u32_at(9),
            cluster: raw[13],
            core: raw[14],
        })
    }
    /// Check that its registers fit.
    pub const fn check(self) -> Result<Self> {
        if self.size as usize / 8 < self.kind.words()
            || self.base == 0
            || self.base & 7 != 0
            || self.base.checked_add(self.size as u64).is_none()
        {
            return Err(Error::Device(Fault::Record(self.size)));
        }
        Ok(self)
    }
    /// Whether this is the monitor of a device tree node.
    pub const fn is_at(self, place: Place) -> bool {
        match (place, self.kind) {
            (Place::Core { cluster, core }, Kind::Core) => {
                self.cluster == cluster && self.core == core
            }
            (Place::Uncore(c), Kind::Uncore) | (Place::Matrix(c), Kind::Matrix) => {
                self.cluster == c
            }
            _ => false,
        }
    }
    /// Check the length of the mapping.
    pub const fn fits(self, bytes: usize) -> Result<()> {
        if bytes / 8 < self.kind.words() {
            return Err(Error::Invalid(Invalid::Window));
        }
        Ok(())
    }
}
