//! Key assignment on the legacy Exynos transfer list.
//!
//! linux: `ufs-pixel-crypto.c`, `ufshcd_block_io`,
//! `pixel_ufs_keyslot_program` and `pixel_ufs_keyslot_evict`.
use super::{Quirks, TransferList};
use crate::{Fault, IssueError, Result, Unsupported, error::key_service};
use gsa::kdn::{Operation, Service, Slot, Update};
use hw::{DmaBuffer, Hal, Mmio};

/// Empty until an acknowledged program. While a change is pending all
/// data dispatch stays blocked, even on an unrelated slot.
#[derive(Default)]
pub(super) struct Slots {
    live: u16,
    pub(super) pending: Option<Slot>,
}

impl Slots {
    #[inline]
    pub(super) fn allows(&self, slot: u8) -> bool {
        slot < gsa::kdn::SLOTS && self.live & (1 << slot) != 0
    }
    fn begin(&mut self, slot: Slot) -> Result<()> {
        if self.pending.is_some_and(|other| other != slot) {
            return Err(Fault::Busy.into());
        }
        self.pending = Some(slot);
        self.live &= !(1 << slot.index());
        Ok(())
    }
    fn finish(&mut self, slot: Slot, install: bool) {
        if install {
            self.live |= 1 << slot.index();
        }
        self.pending = None;
    }
}

impl<M: Mmio, D: DmaBuffer> TransferList<M, D> {
    /// Select managed slots with an empty key set, or discard every
    /// management acknowledgement after loss of secure state. Active
    /// transfers must be drained. An interrupted update still requires
    /// a new install or eviction on that slot.
    pub fn invalidate_kdn(&mut self) -> Result<()> {
        if !self.cfg.quirks.contains(Quirks::FMP_PRDT) {
            return Err(Unsupported::Crypto.into());
        }
        if self.issued != 0 || self.dev_issued {
            return Err(Fault::Busy.into());
        }
        self.kdn.get_or_insert_default().live = 0;
        Ok(())
    }

    /// Any slot left unresolved by a failed or cancelled firmware update.
    #[must_use]
    pub fn kdn_pending(&self) -> Option<Slot> {
        self.kdn.as_ref().and_then(|slots| slots.pending)
    }

    /// Program or evict one slot on an idle KDN host. The first call
    /// selects managed mode. Thereafter `issue_kdn` accepts only slots
    /// successfully programmed through this list. Preserve the list and
    /// firmware state across host-only resets.
    ///
    /// Finish any pending service reply after interruption. Re-establish
    /// or evict the same slot explicitly before issuing further I/O.
    /// A failed update is never replayed by the driver.
    pub async fn update_kdn<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        keys: &mut impl Service,
        update: Update<'_>,
    ) -> Result<()> {
        if !self.cfg.quirks.contains(Quirks::FMP_PRDT) {
            return Err(Unsupported::Crypto.into());
        }
        if !self.running {
            return Err(IssueError::NotRunning.into());
        }
        if self.issued != 0 || self.dev_issued || keys.kdn_pending() {
            return Err(Fault::Busy.into());
        }
        let slot = update.slot();
        let install = matches!(update, Update::Program(..));
        let slots = self.kdn.get_or_insert_default();
        slots.begin(slot)?;
        keys.kdn(h, Operation::Update(update))
            .await
            .map_err(key_service)?;
        slots.finish(slot, install);
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn unresolved_kdn_slot_blocks_replacement() {
    let mut slots = Slots {
        live: kani::any(),
        pending: None,
    };
    let Some(slot) = Slot::new(kani::any()) else {
        return;
    };
    let Some(other) = Slot::new(kani::any()) else {
        return;
    };
    let before = slots.allows(other.index());
    slots.begin(slot).unwrap();
    assert_eq!(slots.pending, Some(slot));
    assert!(!slots.allows(slot.index()));
    assert_eq!(slots.begin(other).is_ok(), other == slot);
    assert_eq!(slots.pending, Some(slot));
    let program = kani::any();
    slots.finish(slot, program);
    assert!(slots.pending.is_none());
    assert_eq!(slots.allows(slot.index()), program);
    if other != slot {
        assert_eq!(slots.allows(other.index()), before);
    }
}
