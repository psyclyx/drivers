//! Inline encryption over hardware queues. The engine has one slot table
//! for the whole controller, so a key changes for all queues at once.
use super::HwQueue;
use crate::{
    Fault, IssueError, Result, Tag, Unsupported,
    ctrl::McqQueues,
    qcom::ice_error,
    wire::{
        upiu,
        utrd::{DataDirection, RequestHeader},
    },
};
use hw::{Barrier, DmaBuffer, Hal, Mmio, Segment};
use qcom_ice::{
    Context, Profile,
    keys::{Manager, Update},
};

impl<M: Mmio, D: DmaBuffer> HwQueue<M, D> {
    pub(crate) fn install_profile(&mut self, ice: Option<Profile>) {
        self.slots.reset();
        self.ice = ice;
    }

    /// Encrypted I/O, as
    /// [`TransferList::issue_ice`](crate::list::TransferList::issue_ice).
    #[inline]
    pub fn issue_ice<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        tag: Tag,
        lun: u8,
        cmd: &scsi::Command,
        segments: &[Segment],
        context: Context,
    ) -> Result<(), IssueError> {
        let i = self.submission(tag)?;
        let profile = self.ice.as_ref().ok_or(IssueError::Crypto)?;
        self.slots
            .check_io(profile, context, cmd.data_len, u64::MAX)
            .map_err(|_| IssueError::Crypto)?;
        let dir = DataDirection::from_scsi(cmd.direction);
        if dir == DataDirection::None
            || segments.iter().try_fold(0u32, |n, s| n.checked_add(s.len)) != Some(cmd.data_len)
        {
            return Err(IssueError::Crypto);
        }
        let request = upiu::command(
            lun,
            tag.0,
            dir.upiu_flags(),
            cmd.data_len,
            cmd.cdb.as_bytes(),
        );
        let prdt = self.ucds.prepare(i, &request, &[], segments)?;
        let header = RequestHeader {
            enable_crypto: true,
            cci: context.slot,
            dunl: context.dun as u32,
            dunu: (context.dun >> 32) as u32,
            ..RequestHeader::for_issue(dir, self.cfg.interrupt)
        };
        let utrd = self.ucds.with_header(i, header, prdt);
        self.push(b, &utrd)?;
        self.luns[i as usize] = lun;
        self.issued |= 1 << i;
        Ok(())
    }
}

impl<M: Mmio, D: DmaBuffer> McqQueues<'_, M, D> {
    fn idle_ice(&self) -> Result<Profile> {
        let first = self.queues.first().ok_or(Unsupported::Crypto)?;
        let profile = first.ice.ok_or(Unsupported::Crypto)?;
        for q in self.queues.iter() {
            if !q.running {
                return Err(IssueError::NotRunning.into());
            }
            if q.issued != 0 || q.dev_ucd.is_some() {
                return Err(Fault::Busy.into());
            }
        }
        Ok(profile)
    }

    /// Slot still awaiting reconciliation after a cancelled or failed
    /// change.
    #[must_use]
    pub fn ice_pending(&self) -> Option<u8> {
        self.queues.first().and_then(|q| q.slots.pending())
    }

    /// Require explicit bindings, discarding all prior acknowledgements.
    /// This bookkeeping operation does not revoke hardware keys.
    pub fn invalidate_ice(&mut self) -> Result<()> {
        self.idle_ice()?;
        for q in self.queues.iter_mut() {
            q.slots.invalidate();
        }
        Ok(())
    }

    /// Install or evict one slot while every queue is drained, as
    /// [`TransferList::update_ice`](crate::list::TransferList::update_ice).
    /// After a failed or dropped update no queue accepts encrypted
    /// requests until the same slot is reconciled.
    pub async fn update_ice<H: Hal + ?Sized, K: Manager>(
        &mut self,
        h: &H,
        manager: &mut K,
        change: Update<K::Wrapped<'_>>,
    ) -> Result<()> {
        let profile = self.idle_ice()?;
        let (first, rest) = self.queues.split_first_mut().ok_or(Unsupported::Crypto)?;
        for q in rest.iter_mut() {
            q.slots.invalidate();
        }
        first
            .slots
            .update(h, &profile, manager, change)
            .await
            .map_err(ice_error)?;
        for q in rest {
            q.slots.clone_from(&first.slots);
        }
        Ok(())
    }
}
