//! Mode selection and FIFO bits from Linux `cam_csid_ppi_init_hw`
//! and `cam_csid_ppi_irq`.
use csi2::{Lanes, Phy};

/// The v1 bridge always enables all three FIFO slices. C-PHY also
/// selects data links 0 and 1. The upstream PHY and downstream
/// decoder implement individual lane mapping.
#[inline]
#[must_use]
pub const fn module(lanes: Lanes) -> u32 {
    match lanes.phy() {
        Phy::Dphy => 0x70,
        Phy::Cphy => 0x73,
    }
}

hw::flags! {
    /// Interrupt status for one bridge.
    pub struct Irq(u32) {
        /// Control reset completed.
        RESET=0,"RESET";
        /// First FIFO overflowed.
        FIFO0=1,"FIFO0";
        /// Second FIFO overflowed.
        FIFO1=2,"FIFO1";
        /// Third FIFO overflowed.
        FIFO2=3,"FIFO2";
    }
}

impl Irq {
    /// All enabled error sources.
    pub const ERRORS: Self = Self(0x0e);
    /// Bitmap in FIFO order, independent of reset.
    #[must_use]
    pub const fn overflows(self) -> u8 {
        ((self.0 & Self::ERRORS.0) >> 1) as u8
    }
}
