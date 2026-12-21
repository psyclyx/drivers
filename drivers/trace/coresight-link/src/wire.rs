//! ATB port accounting and control fields.
use crate::{Invalid, Result};
use hw::AmbaId;

/// Port users. A static link only needs this software state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Routes(coresight::Ports<8>);
impl From<coresight::PortError> for Invalid {
    fn from(e: coresight::PortError) -> Self {
        use coresight::PortError;
        match e {
            PortError::Mask => Self::Config,
            PortError::Port(i) => Self::Port(i),
            PortError::Overflow => Self::Overflow,
            PortError::Unused => Self::Unused,
        }
    }
}
impl Routes {
    /// Accept a nonempty mask of connected inputs or outputs.
    pub fn new(allowed: u8) -> Result<Self> {
        Ok(Self(
            coresight::Ports::new(u32::from(allowed)).map_err(Invalid::from)?,
        ))
    }
    /// Active port bitmap.
    pub const fn enabled(&self) -> u8 {
        self.0.enabled() as u8
    }
    /// Reference count for one connected port.
    pub fn users(&self, port: u8) -> Result<u16> {
        Ok(self.0.users(port).map_err(Invalid::from)?)
    }
    /// True for the first active path.
    pub fn acquire(&mut self, port: u8) -> Result<bool> {
        Ok(self.0.acquire(port).map_err(Invalid::from)?)
    }
    /// True for the last active path.
    pub fn release(&mut self, port: u8) -> Result<bool> {
        Ok(self.0.release(port).map_err(Invalid::from)?)
    }
}
/// Funnel input configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Funnel {
    /// Bitmask of connected inputs.
    pub inputs: u8,
    /// Subset held open without a path reference while running.
    pub retained: u8,
    /// Four-bit minimum hold-time field.
    pub hold: u8,
    /// Input priorities, zero highest and seven lowest.
    pub priority: [u8; 8],
}

impl Funnel {
    /// linux: dynamic_funnel_enable_hw.
    #[must_use]
    pub const fn linux(inputs: u8) -> Self {
        Self {
            inputs,
            retained: 0,
            hold: 7,
            priority: [0; 8],
        }
    }
    /// linux: exynos_etm_funnel_init.
    #[must_use]
    pub const fn zuma(inputs: u8) -> Self {
        Self {
            hold: 3,
            ..Self::linux(inputs)
        }
    }
    /// Check all fields and pack the implemented input priorities.
    pub fn priorities(self) -> Result<u32> {
        if self.hold > 15 || self.inputs == 0 || self.retained & !self.inputs != 0 {
            return Err(Invalid::Config.into());
        }
        let mut value = 0;
        for (i, p) in self.priority.iter().copied().enumerate() {
            if p > 7 || (p != 0 && self.inputs & (1 << i) == 0) {
                return Err(Invalid::Config.into());
            }
            value |= u32::from(p) << (i * 3);
        }
        Ok(value)
    }
}
/// Dynamic link part IDs from the Linux AMBA match tables.
#[must_use]
pub const fn matches(id: AmbaId, funnel: bool) -> bool {
    let (a, b) = if funnel {
        (0x000b_b908, 0x000b_b9eb)
    } else {
        (0x000b_b909, 0x000b_b9ec)
    };
    id.matches(a, 0x000f_ffff) || id.matches(b, 0x000f_ffff)
}
/// A replicator passes all IDs on an active output and none on an
/// unused output. linux: dynamic_replicator_enable.
#[must_use]
pub const fn filters(ports: u8) -> [u32; 2] {
    [
        if ports & 1 != 0 { 0 } else { 0xff },
        if ports & 2 != 0 { 0 } else { 0xff },
    ]
}
