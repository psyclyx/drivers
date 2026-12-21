//! CoreSight claim tags for MMIO and system-register components.
//! linux: coresight_claim_device_unlocked and coresight_disclaim_device_unlocked.
use crate::{
    Fault, Invalid, Result,
    regs::{CLAIMCLR, SELF_HOSTED},
};

/// A claim register pair inside an authorized programming window.
pub trait ClaimPort {
    /// Current hardware claim mask.
    fn tags(&mut self) -> Result<u32>;
    /// Set or clear only the self-hosted bit and synchronize writes before
    /// returning. An error can occur after the write took effect.
    fn change(&mut self, set: bool) -> Result<()>;
}

#[derive(Debug, Eq, PartialEq)]
enum Phase {
    Free,
    Changing,
    Held,
}

/// One host's claim. Retain across transient access failures. A failed
/// modification may require a release, but never grants programming access.
#[derive(Debug)]
pub struct Claim(Phase);
impl Default for Claim {
    fn default() -> Self {
        Self::new()
    }
}
impl Claim {
    /// No claim held.
    pub const fn new() -> Self {
        Self(Phase::Free)
    }
    /// A request may still be visible to other agents.
    pub const fn held(&self) -> bool {
        !matches!(self.0, Phase::Free)
    }
    /// The last acquisition completed and no release write has been issued.
    /// Check the hardware tags with [`Self::verify`] before programming.
    pub const fn confirmed(&self) -> bool {
        matches!(self.0, Phase::Held)
    }
    /// Verify a confirmed local claim, rejecting competing owners.
    pub fn verify(&self, tags: u32) -> Result<()> {
        if !self.confirmed() {
            return Err(Invalid::Unclaimed.into());
        }
        if tags != SELF_HOSTED {
            return Err(Fault::Lost(tags).into());
        }
        Ok(())
    }
    /// Acquire an unclaimed component. On a race, undo only the tag just set.
    pub fn acquire(&mut self, io: &mut impl ClaimPort) -> Result<()> {
        if self.held() {
            return Err(Invalid::Held.into());
        }
        let tags = io.tags()?;
        if tags != 0 {
            return Err(Fault::Claimed(tags).into());
        }
        self.0 = Phase::Changing;
        io.change(true)?;
        let seen = io.tags()?;
        if seen != SELF_HOSTED {
            self.clear(io)?;
            return Err(Fault::Claimed(seen).into());
        }
        self.0 = Phase::Held;
        Ok(())
    }
    // A failed write or readback can leave the tag either set or clear.
    // If already clear, release is complete. Never write on conflict.
    pub(crate) fn needs_clear(&mut self, tags: u32) -> Result<bool> {
        if self.0 == Phase::Changing && tags & SELF_HOSTED == 0 {
            self.0 = Phase::Free;
        }
        if !self.held() {
            return Ok(false);
        }
        if tags != SELF_HOSTED {
            return Err(Fault::Lost(tags).into());
        }
        Ok(true)
    }
    /// Release after quiescing the component. A competing tag is preserved.
    pub fn release(&mut self, io: &mut impl ClaimPort) -> Result<()> {
        if self.held() && self.needs_clear(io.tags()?)? {
            self.clear(io)?;
        }
        Ok(())
    }
    fn clear(&mut self, io: &mut impl ClaimPort) -> Result<()> {
        self.0 = Phase::Changing;
        io.change(false)?;
        if io.tags()? & SELF_HOSTED != 0 {
            return Err(Fault::Write(CLAIMCLR.offset).into());
        }
        self.0 = Phase::Free;
        Ok(())
    }
}
