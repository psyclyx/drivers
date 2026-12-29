//! Self-hosted component ownership. linux: coresight-core.c,
//! coresight_claim_device_unlocked and coresight_disclaim_device_unlocked.
use crate::{
    Claim, ClaimPort, Error, Fault, Invalid, Result,
    regs::{ACCESS, CLAIMCLR, CLAIMSET, LAR, LSR, SELF_HOSTED},
};
use hw::{Barrier, Fence, Mmio, Reg};

/// Read a management or control word with reserved bits. Never use on
/// a data or address register where all ones is a valid value.
#[inline]
pub fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        value => Ok(value),
    }
}

/// Write a control word and check the specified stable bits. The
/// register must be readable and have a non-all-ones encoding.
#[inline]
pub fn checked(m: &impl Mmio, reg: Reg<u32>, value: u32, mask: u32) -> Result<()> {
    m.write(reg, value);
    if (read(m, reg)? ^ value) & mask != 0 {
        return Err(Fault::Write(reg.offset).into());
    }
    Ok(())
}

fn check_tags(m: &impl Mmio, expected: u32) -> Result<()> {
    let tags = read(m, CLAIMCLR)?;
    if tags != expected {
        return Err(Fault::Lost(tags).into());
    }
    Ok(())
}

// Without tags only the disappearance of the component can be seen.
fn present(m: &impl Mmio) -> Result<()> {
    read(m, LSR).map(|_| ())
}

/// Verify the self-hosted tag from an interrupt handler with a cloned
/// mapping. Only use while the owning [`Component`] holds a claim.
pub fn verify_claim(m: &impl Mmio) -> Result<()> {
    check_tags(m, SELF_HOSTED)
}

struct Registers<'a, M, B: ?Sized> {
    m: &'a M,
    h: &'a B,
}
impl<M: Mmio, B: Barrier + ?Sized> ClaimPort for Registers<'_, M, B> {
    fn tags(&mut self) -> Result<u32> {
        read(self.m, CLAIMCLR)
    }
    fn change(&mut self, set: bool) -> Result<()> {
        self.m
            .write(if set { CLAIMSET } else { CLAIMCLR }, SELF_HOSTED);
        self.h.fence(Fence::Full);
        Ok(())
    }
}
/// Self-hosted claim retained across a sequence of control operations.
pub struct Component<M> {
    regs: M,
    claim: Claim,
    tags: bool,
    host: bool,
}
impl<M: Mmio> Component<M> {
    /// Attach without touching the register window.
    pub const fn new(regs: M) -> Self {
        Self {
            regs,
            claim: Claim::new(),
            tags: true,
            host: false,
        }
    }
    /// Own the component by its exclusive mapping alone, for a block whose
    /// Linux driver never touches the claim registers. They may then be
    /// absent, so this neither reads nor writes them. Call while no claim
    /// is held.
    pub fn exclusive(&mut self) -> Result<()> {
        if self.held() {
            return Err(Invalid::Held.into());
        }
        self.tags = false;
        Ok(())
    }
    /// Mapping for identification and status reads.
    pub const fn regs(&self) -> &M {
        &self.regs
    }
    /// The local owner may still have a hardware claim.
    pub const fn held(&self) -> bool {
        self.host || self.claim.held()
    }
    /// A claim was established and its release has yet to be written.
    /// After an ambiguous claim write, only [`Self::release`] can proceed.
    /// This local state never replaces the checks in [`Self::access`].
    pub const fn confirmed(&self) -> bool {
        self.host || self.claim.confirmed()
    }
    /// Claim an idle component. If an external agent races the claim,
    /// give back only the self-hosted bit.
    pub fn claim(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        if self.held() {
            return Err(Invalid::Held.into());
        }
        if !self.tags {
            drop(Access::open(&self.regs, h, None)?);
            self.host = true;
            return Ok(());
        }
        let before = read(&self.regs, CLAIMCLR)?;
        if before != 0 {
            return Err(Fault::Claimed(before).into());
        }
        let _g = Access::open(&self.regs, h, Some(SELF_HOSTED))?;
        self.claim.acquire(&mut Registers { m: &self.regs, h })
    }
    /// Check ownership without changing lock state.
    pub fn verify(&self) -> Result<()> {
        if !self.held() {
            return Err(Invalid::Unclaimed.into());
        }
        if self.host {
            return present(&self.regs);
        }
        self.claim.verify(read(&self.regs, CLAIMCLR)?)
    }
    /// Open a short programming window. Dropping the guard closes it.
    pub fn access<'a, B: Barrier + ?Sized>(&'a mut self, h: &'a B) -> Result<Access<'a, M, B>> {
        self.verify()?;
        let g = Access::open(&self.regs, h, self.tags.then_some(SELF_HOSTED))?;
        self.verify()?;
        Ok(g)
    }
    /// Release only an uncontested self-hosted claim. The caller must
    /// first disable the trace function and complete any required flush.
    pub fn release(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        if !self.held() {
            return Ok(());
        }
        if self.host {
            present(&self.regs)?;
            self.host = false;
            return Ok(());
        }
        if !self.claim.needs_clear(read(&self.regs, CLAIMCLR)?)? {
            return Ok(());
        }
        let _g = Access::open(&self.regs, h, Some(SELF_HOSTED))?;
        self.claim.release(&mut Registers { m: &self.regs, h })
    }
}

/// Programming guard for one claimed or host-exclusive component.
#[must_use]
pub struct Access<'a, M: Mmio, B: Barrier + ?Sized> {
    m: &'a M,
    h: &'a B,
    expected: Option<u32>,
}
impl<'a, M: Mmio, B: Barrier + ?Sized> Access<'a, M, B> {
    /// Open a host-exclusive platform window with a CoreSight software lock
    /// but no implemented claim tags (for example a QDSS CSR). The caller
    /// supplies an exclusive, authorized mapping. A nonzero tag is always
    /// a conflict. Use [`Component`] on claim-capable components.
    pub fn platform(m: &'a mut M, h: &'a B) -> Result<Self> {
        let tags = read(m, CLAIMCLR)?;
        if tags != 0 {
            return Err(Fault::Claimed(tags).into());
        }
        let g = Self::open(m, h, Some(0))?;
        g.verify()?;
        Ok(g)
    }
    fn open(m: &'a M, h: &'a B, expected: Option<u32>) -> Result<Self> {
        m.write(LAR, ACCESS);
        h.fence(Fence::Full);
        let guard = Self { m, h, expected };
        if read(m, LSR)? & 3 == 3 {
            return Err(Fault::Locked.into());
        }
        Ok(guard)
    }
    /// Register aperture for this operation.
    pub const fn regs(&self) -> &M {
        self.m
    }
    /// Confirm that ownership still holds after the control writes.
    pub fn verify(&self) -> Result<()> {
        match self.expected {
            Some(tags) => check_tags(self.m, tags),
            None => present(self.m),
        }
    }
}
impl<M: Mmio, B: Barrier + ?Sized> Drop for Access<'_, M, B> {
    fn drop(&mut self) {
        self.h.fence(Fence::Full);
        self.m.write(LAR, 0);
    }
}
