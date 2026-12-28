//! Doorbells: 64 flags that one machine sets and the other one takes.
//! linux: gh_dbl.c.
use crate::{Hypervisor, Result, hyp};

/// One side of a doorbell.
#[derive(Clone, Copy, Debug)]
pub struct Bell<H> {
    hyp: H,
    capability: u64,
}
impl<H: Hypervisor> Bell<H> {
    /// A doorbell with the number from the resource manager.
    pub const fn new(hyp: H, capability: u64) -> Self {
        Self { hyp, capability }
    }
    fn call(&self, function: u16, a: u64, b: u64) -> Result<u64> {
        let [x0, x1, ..] = self.hyp.call(function, [self.capability, a, b, 0]);
        hyp::check(x0)?;
        Ok(x1)
    }
    /// Set flags on the other side. Returns the flags from before.
    pub fn ring(&self, flags: u64) -> Result<u64> {
        self.call(hyp::BELL_SEND, flags, 0)
    }
    /// Clear flags on this side. Returns the flags from before.
    pub fn take(&self, clear: u64) -> Result<u64> {
        self.call(hyp::BELL_RECEIVE, clear, 0)
    }
    /// Clear all flags and masks on this side.
    pub fn reset(&self) -> Result<()> {
        self.call(hyp::BELL_RESET, 0, 0).map(|_| ())
    }
    /// Choose the flags that interrupt this side, and the flags that the
    /// hypervisor clears by itself at the interrupt.
    pub fn mask(&self, enable: u64, acknowledge: u64) -> Result<()> {
        self.call(hyp::BELL_MASK, enable, acknowledge).map(|_| ())
    }
}
