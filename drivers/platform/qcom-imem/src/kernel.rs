//! Where the kernel is, for tools that read a crash dump.
//! linux: qcom_cpu_vendor_hooks.c.
use crate::{
    Result,
    error::{fits, read, write},
    regs::{SLIDE_HIGH, SLIDE_LOW, SLIDE_MAGIC, SLIDE_VALID},
};
use hw::{Barrier, Fence, Mmio};

/// The record with the distance between link and load address.
pub struct Slide<M>(M);
impl<M: Mmio> Slide<M> {
    /// Bind the node. No I/O.
    pub fn new(m: M, bytes: usize) -> Result<Self> {
        fits(bytes, 12)?;
        Ok(Self(m))
    }
    /// Store the offset, at boot and after hibernation. Anything that can
    /// read this memory then knows it. linux: store_kaslr_offset.
    pub fn publish(&self, h: &(impl Barrier + ?Sized), offset: u64) -> Result<()> {
        self.retract(h)?;
        // Halves of all ones are possible, so do not read them back.
        self.0.write(SLIDE_LOW, offset as u32);
        self.0.write(SLIDE_HIGH, (offset >> 32) as u32);
        h.fence(Fence::Full);
        write(&self.0, SLIDE_VALID, SLIDE_MAGIC)
    }
    /// Take the record back.
    pub fn retract(&self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        write(&self.0, SLIDE_VALID, 0)?;
        h.fence(Fence::Full);
        Ok(())
    }
    /// The stored offset, if there is one.
    pub fn load(&self) -> Result<Option<u64>> {
        if read(&self.0, SLIDE_VALID)? != SLIDE_MAGIC {
            return Ok(None);
        }
        let (low, high) = (self.0.read(SLIDE_LOW), self.0.read(SLIDE_HIGH));
        // Still there, so the halves are good.
        read(&self.0, SLIDE_VALID)?;
        Ok(Some(u64::from(low) | u64::from(high) << 32))
    }
}
