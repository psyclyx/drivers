//! Secure monitor lane state for CSIPHY 1.2.5. The register model
//! remains independent so tests can compare commanded and enabled sets.

use scm::{Mode, Reply, Request};
use scm_model::endpoint::Service;
use sim::Bus;

/// Six nonoverlapping PHY fields.
#[derive(Default, Clone, Copy, Debug)]
pub struct Monitor {
    held: u64,
}
impl Monitor {
    /// Currently protected lanes.
    #[must_use]
    pub const fn held(&self) -> u64 {
        self.held
    }

    /// Accept exactly one valid source mask. A release is idempotent.
    pub fn apply(&mut self, r: &Request) -> Option<Reply> {
        if r.command.id() != 0x0200_1807 || r.mode != Mode::Standard || r.arginfo() != 2 {
            return None;
        }
        let mask = r.words()[1];
        if mask == 0 || mask >> 48 != 0 {
            return None;
        }
        let field = mask >> (mask.trailing_zeros() & !7);
        if field > 7 && field & !0x78 != 0 {
            return None;
        }
        match r.words()[0] {
            0 => self.held &= !mask,
            1 => self.held |= mask,
            _ => return None,
        }
        Some(Reply::default())
    }
}
impl Service for Monitor {
    fn reply(&mut self, _: &mut Bus, r: &Request) -> Option<Reply> {
        self.apply(r)
    }
}
