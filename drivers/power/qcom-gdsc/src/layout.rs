//! Where a domain keeps its registers.
use crate::regs::{BCR_BLK_ARES, GMEM_CLAMP_IO, GMEM_RESET, PWR_ON, SW_COLLAPSE};

/// Register offsets of one domain in the controller's window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Control word.
    pub gdscr: usize,
    /// Separate power status. Bit 31 of this word then tells when an
    /// enable finished. Absent, the control word does.
    /// linux: gdsc-regulator.c hw_ctrl.
    pub status: Option<usize>,
    /// Resets and isolation around the graphics core.
    pub graphics: Option<Graphics>,
    /// The word after the control word reports finished transitions.
    /// linux: gdsc.h POLL_CFG_GDSCR.
    pub complete: bool,
    /// A collapse vote outside the control word.
    /// linux: gdsc.h collapse_ctrl and collapse_mask.
    pub vote: Option<Ballot>,
}
/// Where a shared domain takes this processor's collapse vote.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ballot {
    /// Vote word. Domains can share it, and then need one owner.
    pub offset: usize,
    /// Bits set to let the domain collapse.
    pub mask: u32,
}
impl Layout {
    /// A window that holds just the control word.
    pub const SINGLE: Self = Self {
        gdscr: 0,
        status: None,
        graphics: None,
        complete: false,
        vote: None,
    };
}
/// Companion registers of the graphics core domain.
/// linux: gdsc-regulator.c with the holi tree's gdsc@599100c.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Graphics {
    /// Block reset.
    pub sw_reset: usize,
    /// Adaptive clock distribution reset.
    pub acd_reset: usize,
    /// Adaptive clock distribution reset held while the domain is off.
    pub acd_misc_reset: usize,
    /// Graphics memory isolation and reset.
    pub domain: usize,
}
impl Graphics {
    pub(crate) const fn resets(self) -> [usize; 3] {
        [self.sw_reset, self.acd_reset, self.acd_misc_reset]
    }
}
/// Is the core powered, out of reset and connected? Anything less is what
/// an interrupted transition leaves, and needs the full sequence again.
pub(crate) const fn open(gdscr: u32, resets: [u32; 3], domain: u32) -> bool {
    gdscr & SW_COLLAPSE == 0
        && gdscr & PWR_ON != 0
        && (resets[0] | resets[1] | resets[2]) & BCR_BLK_ARES == 0
        && domain & (GMEM_RESET | GMEM_CLAMP_IO) == 0
}
