//! DSI clock gating and reset retention in the shared DISP_CC_MISC word.
//! linux: dsi_ctrl_hw_22_config_clk_gating and dsi_ctrl_hw_22_phy_reset_config.
//!
//! Map the MISC word as a separate window. The owner of the display clock
//! bank must serialize these operations with both links, other register
//! users and power transitions. Bring up the register bus first.
use crate::{Result, read, regs::MISC, verify};
use hw::{Barrier, Fence, Mmio};

/// Controller index in the shared clock and reset register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Index {
    /// First controller.
    Dsi0,
    /// Second controller.
    Dsi1,
}

/// Clock paths allowed to gate automatically on this link.
#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gates {
    /// Pixel clock.
    pub pixel: bool,
    /// Byte clock.
    pub byte: bool,
    /// D-PHY clock.
    pub phy: bool,
}
impl Gates {
    /// Automatic gating off. Use before disabling branch clocks.
    pub const NONE: Self = Self {
        pixel: false,
        byte: false,
        phy: false,
    };
    /// Linux selection for a link without a forced high-speed clock.
    pub const LINUX: Self = Self {
        pixel: true,
        byte: false,
        phy: true,
    };
    fn bits(self) -> u32 {
        u32::from(self.pixel) << 5 | u32::from(self.byte) << 7 | u32::from(self.phy) << 9
    }
}

/// Live controls for a single DSI link.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Automatic clock gating.
    pub gates: Gates,
    /// The PHY must retain its lane state over a display-domain reset.
    pub reset_masked: bool,
}

/// Borrowed per-link access to the display clock controller.
pub struct Power<M> {
    regs: M,
    pub(crate) index: Index,
}
impl<M: Mmio> Power<M> {
    /// Bind the DISP_CC_MISC subwindow. No register access.
    pub const fn new(regs: M, index: Index) -> Self {
        Self { regs, index }
    }
    /// Inspect this link's controls.
    pub fn status(&self) -> Result<Status> {
        let bits = read(&self.regs, MISC)? >> (self.index as u32);
        Ok(Status {
            reset_masked: bits & 1 != 0,
            gates: Gates {
                pixel: bits & (1 << 5) != 0,
                byte: bits & (1 << 7) != 0,
                phy: bits & (1 << 9) != 0,
            },
        })
    }
    fn change(&mut self, h: &(impl Barrier + ?Sized), mask: u32, bits: u32) -> Result<()> {
        let shift = self.index as u32;
        let value = (read(&self.regs, MISC)? & !(mask << shift)) | (bits << shift);
        self.regs.write(MISC, value);
        h.fence(Fence::Full);
        verify(&self.regs, MISC, mask << shift, value)
    }
    /// Choose automatic gates with all corresponding branch clocks active.
    /// For a forced high-speed clock keep automatic gating disabled.
    pub fn gates(&mut self, h: &(impl Barrier + ?Sized), gates: Gates) -> Result<()> {
        self.change(h, (1 << 5) | (1 << 7) | (1 << 9), gates.bits())
    }
    pub(crate) fn mask_reset(&mut self, h: &(impl Barrier + ?Sized), masked: bool) -> Result<()> {
        self.change(h, 1, u32::from(masked))
    }
}
