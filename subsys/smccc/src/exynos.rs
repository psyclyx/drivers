//! Samsung monitor register ABI used by PMU, display and coherent
//! interconnect drivers. linux: exynos-pd_el3.c and bookerci.c.
//!
//! The resource owner bounds and authorizes the register window.
//! Reads return a full data word in W0. For writes and masked updates
//! the same word is a signed firmware status.
use crate::{Function, Registers};

pub mod media;
/// SMC_CMD_PRIV_REG.
pub const PRIV_REG: Function = Function(0x8200_0504);
/// One register access. The action selects the meaning of W3 and W4.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Access([u32; 4]);
impl Access {
    /// Read an aligned word.
    #[must_use]
    pub const fn read(address: u32) -> Self {
        Self([address, 0, 0, 0])
    }
    /// Write an aligned word.
    #[must_use]
    pub const fn write(address: u32, value: u32) -> Self {
        Self([address, 1, value, 0])
    }
    /// Read, modify and write in the monitor.
    #[must_use]
    pub const fn update(address: u32, mask: u32, value: u32) -> Self {
        Self([address, 2, mask, value])
    }
    /// W0 through W4.
    #[must_use]
    pub const fn args(self) -> [u32; 5] {
        let [address, action, a, b] = self.0;
        [PRIV_REG.raw(), address, action, a, b]
    }
    /// Zero-extended arguments, clearing all unused registers.
    #[must_use]
    pub const fn frame(self) -> Registers {
        let [op, address, action, a, b] = self.args();
        [
            op as u64,
            address as u64,
            action as u64,
            a as u64,
            b as u64,
            0,
            0,
            0,
        ]
    }
    /// Decode an aligned register access and check unused bits.
    pub fn decode(frame: Registers) -> Option<Self> {
        let [id, address, action, a, b, 0, 0, 0] = frame else {
            return None;
        };
        if id != u64::from(PRIV_REG.raw())
            || address & 3 != 0
            || (address | a | b) > u64::from(u32::MAX)
        {
            return None;
        }
        let address = address as u32;
        match action {
            0 if a | b == 0 => Some(Self::read(address)),
            1 if b == 0 => Some(Self::write(address, a as u32)),
            2 => Some(Self::update(address, a as u32, b as u32)),
            _ => None,
        }
    }
}
