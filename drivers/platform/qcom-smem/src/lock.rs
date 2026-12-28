//! TCSR hardware lock. linux: qcom_hwspinlock_trylock and
//! qcom_hwspinlock_unlock. Serialize local owners externally.
use crate::{Error, Fault, Invalid, Result, Wait, regs::OWNER};
use hw::{Barrier, Bound, Fence, Hal, Mmio, wait};
/// Hardware spinlock used to serialize metadata with remote processors.
pub struct Mutex<M> {
    m: M,
    id: u32,
    bound: Bound,
}
impl<M: Mmio> Mutex<M> {
    /// Supply the **single** mapped owner register for the selected slot.
    pub fn new(m: M, id: u32, bound: Bound) -> Result<Self> {
        if id == 0 || id == u32::MAX || bound.poll.is_zero() {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(Self { m, id, bound })
    }
    /// Read the current owner. Zero denotes an available slot.
    pub fn owner(&self) -> Result<u32> {
        match self.m.read(OWNER) {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    fn claim(&self, h: &(impl Barrier + ?Sized)) -> Result<bool> {
        match self.owner()? {
            0 => (),
            id if id == self.id => return Err(Error::Device(Fault::Ownership(id))),
            _ => return Ok(false),
        }
        // The same register is both a claim and a release strobe. Only the
        // latter publishes metadata to the peer.
        h.fence(Fence::DmaWrite);
        self.m.write(OWNER, self.id);
        if self.owner()? != self.id {
            return Ok(false);
        }
        h.fence(Fence::Full);
        Ok(true)
    }
    /// Take the slot away from a processor that died holding it. Returns
    /// whether it did. Only call this once that processor is halted.
    /// linux: qcom_hwspinlock_bust.
    pub fn bust(&mut self, h: &(impl Barrier + ?Sized), owner: u32) -> Result<bool> {
        if owner == 0 || owner == self.id || owner == u32::MAX {
            return Err(Error::Invalid(Invalid::Config));
        }
        if self.owner()? != owner {
            return Ok(false);
        }
        h.fence(Fence::Full);
        self.m.write(OWNER, 0);
        Ok(true)
    }
    fn release(&self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        let id = self.owner()?;
        if id != self.id {
            return Err(Error::Device(Fault::Ownership(id)));
        }
        h.fence(Fence::Full);
        self.m.write(OWNER, 0);
        Ok(())
    }
    /// Attempt one bounded transaction. The closure must not sleep, recurse
    /// into this lock, panic or retain references to shared metadata.
    /// Release failures take precedence over the operation's result.
    pub async fn transaction<T, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        operation: impl FnOnce() -> Result<T>,
    ) -> Result<T> {
        wait::until(h, Wait::Mutex, self.bound, || match self.claim(h) {
            Ok(false) => None,
            Ok(true) => Some(Ok(())),
            Err(e) => Some(Err(e)),
        })
        .await??;
        let result = operation();
        self.release(h)?;
        result
    }
}
