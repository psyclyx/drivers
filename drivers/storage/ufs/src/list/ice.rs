//! Optional managed binding checks for the QUniPro legacy queue.
use super::TransferList;
use crate::{Fault, IssueError, Result, Unsupported, qcom::ice_error};
use hw::{DmaBuffer, Hal, Mmio};
use qcom_ice::{
    Profile,
    keys::{Manager, Update},
};

impl<M: Mmio, D: DmaBuffer> TransferList<M, D> {
    fn idle_ice(&self) -> Result<Profile> {
        let profile = self.ice.ok_or(Unsupported::Crypto)?;
        if !self.running {
            return Err(IssueError::NotRunning.into());
        }
        if self.issued != 0 || self.dev_issued {
            return Err(Fault::Busy.into());
        }
        Ok(profile)
    }

    /// Slot still awaiting reconciliation after a cancelled or failed change.
    #[must_use]
    pub const fn ice_pending(&self) -> Option<u8> {
        self.slots.pending()
    }

    /// Require explicit bindings, discarding all prior acknowledgements.
    /// This bookkeeping operation does not revoke hardware keys.
    pub fn invalidate_ice(&mut self) -> Result<()> {
        self.idle_ice()?;
        self.slots.invalidate();
        Ok(())
    }

    /// Install or evict one slot on a drained QUniPro queue. The first
    /// update selects managed validation. Re-provision all required slots
    /// after a host reset. Keep the provider and its clocks live through
    /// recovery of a cancelled request.
    pub async fn update_ice<H: Hal + ?Sized, K: Manager>(
        &mut self,
        h: &H,
        manager: &mut K,
        change: Update<K::Wrapped<'_>>,
    ) -> Result<()> {
        let profile = self.idle_ice()?;
        self.slots
            .update(h, &profile, manager, change)
            .await
            .map_err(ice_error)
    }
}
