//! PMU_ALIVE bit access through exynos-pd_el3.c, set_priv_reg and
//! rmw_priv_reg. exynos-pmu-if.c uses aliases for single-bit updates.
use crate::regs::{
    CLKOUT_PAD, MIPI_CSI_PHY_CONTROL, MIPI_PHY_CONTROL, PCIE0_PHY_CONTROL, PCIE1_PHY_CONTROL,
    UFS_PHY_CONTROL, USB20_PHY_CONTROL, USB31_PHY_CONTROL,
};
use crate::{Error, Fault, Monitor, Result};
use hw::{Reg, error::BusError};
use smccc::exynos::{Access, PRIV_REG};
/// Zuma Pro PMU_ALIVE base.
pub const BASE: u32 = 0x1546_0000;
/// Samsung monitor register service.
pub const SMC_CMD_PRIV_REG: u32 = PRIV_REG.raw();
/// One monitor request with arguments x0 through x4. Remaining arguments
/// are zero. Use the typed PMU operations to submit requests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Call(Access);
impl Call {
    /// Firmware arguments including function ID.
    pub const fn args(self) -> [u32; 5] {
        self.0.args()
    }
    /// SMCCC32 call arguments. Clear unused registers.
    pub fn frame(self) -> smccc::Registers {
        self.0.frame()
    }
    /// Check the function and register space of a captured SMCCC frame.
    pub fn decode(regs: smccc::Registers) -> Option<Self> {
        let access = Access::decode(regs)?;
        (access.args()[1] & 0xffff_0000 == BASE).then_some(Self(access))
    }
    pub(crate) fn submit(self, firmware: &mut impl Monitor) -> Result<()> {
        let registers = firmware
            .invoke(self.frame())
            .map_err(|e| match e.bus_kind() {
                hw::Kind::Gone => Error::Gone,
                k => Error::Device(Fault::Transport(k)),
            })?;
        match (registers[0] as u32).cast_signed() {
            0 => Ok(()),
            code => Err(Error::Device(Fault::Firmware(code))),
        }
    }
    pub(crate) const fn store(addr: u32, value: u32) -> Self {
        Self(Access::write(addr, value))
    }
    pub(crate) const fn update(addr: u32, mask: u32, value: u32) -> Self {
        Self(Access::update(addr, mask, value))
    }
    /// PMU_ALIVE atomic bit aliases. linux: exynos_pmu_update.
    pub(crate) const fn bit(r: Reg<u32>, bit: u8, enable: bool) -> Self {
        let alias = if enable { 0xc000 } else { 0x8000 };
        Self::store((BASE + r.offset as u32) | alias, bit as u32)
    }
    pub(crate) const fn write(r: Reg<u32>, value: u32) -> Self {
        Self::store(BASE + r.offset as u32, value)
    }
}
/// Bypass a PHY isolation gate, or enable external oscillator requests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Gate {
    /// NFC clock request.
    Nfc,
    /// eUSB2.
    Usb2,
    /// PIPE3 and DisplayPort.
    Usb3,
    /// MIPI DSI.
    Display,
    /// Shared MIPI CSI.
    Camera,
    /// UFS.
    Ufs,
    /// PCI Express channel zero.
    Pcie0,
    /// PCI Express channel one.
    Pcie1,
}
impl Gate {
    /// Register and affected bit.
    pub const fn field(self) -> (Reg<u32>, u8) {
        match self {
            Self::Nfc => (CLKOUT_PAD, 16),
            Self::Usb2 => (USB20_PHY_CONTROL, 0),
            Self::Usb3 => (USB31_PHY_CONTROL, 0),
            Self::Display => (MIPI_PHY_CONTROL, 0),
            Self::Camera => (MIPI_CSI_PHY_CONTROL, 0),
            Self::Ufs => (UFS_PHY_CONTROL, 0),
            Self::Pcie0 => (PCIE0_PHY_CONTROL, 0),
            Self::Pcie1 => (PCIE1_PHY_CONTROL, 0),
        }
    }
    /// Monitor operation for an enable or disable transition.
    pub const fn request(self, enable: bool) -> Call {
        let (r, bit) = self.field();
        let address = BASE + r.offset as u32;
        match self {
            Self::Nfc | Self::Display | Self::Camera => Call::bit(r, bit, enable),
            _ => Call::update(address, 1 << bit, (enable as u32) << bit),
        }
    }
}
/// Select the bitmap word and bit of a wake line.
pub const fn wake(line: u8) -> Option<(usize, u32)> {
    if line < 96 {
        Some(((line / 32) as usize, 1 << (line % 32)))
    } else {
        None
    }
}
