//! Optional managed keyslots for ICE storage hosts.
//!
//! The manager owns all wrapped-key interpretation. The table records
//! only acknowledged data-unit masks. A host changing a slot borrows
//! its drained submission path for the entire operation.
//!
//! linux: `crypto-qti-common.c` `crypto_qti_keyslot_program`,
//! `ufshcd_crypto_qti_keyslot_program` and `cqhci_crypto_qti_keyslot_program`.
use crate::{Binding, Context, Error, Fault, Invalid, Profile, Result, size_mask};
use core::future::Future;
use hw::{Hal, Kind, error::BusError};

/// Firmware or hardware key provider associated with a single ICE bank.
pub trait Manager {
    /// Provider-specific secure service failures.
    type Error: BusError;
    /// The provider's checked opaque wrapped-key handle.
    type Wrapped<'a>;
    /// Verify readiness, matching host geometry and provider-specific
    /// limits such as reserved hardware slots.
    fn available(&self, profile: &Profile, slot: u8) -> bool;
    /// Program a slot bound to the given AES-XTS-256 capability and
    /// data-unit size. On success it is ready for DMA.
    fn install<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        binding: Binding,
        wrapped: Self::Wrapped<'_>,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// Disable and erase the selected slot.
    fn remove<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        slot: u8,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
}

/// An explicit change. The wrapped handle is consumed without copying
/// key material into this crate's persistent state or logs.
pub enum Update<T> {
    /// Install a key on this host.
    Install {
        /// Logical slot selected by the storage owner.
        slot: u8,
        /// Bytes per data unit, independently checked against the host.
        data_unit: u32,
        /// Provider-specific handle.
        key: T,
    },
    /// Revoke the logical slot.
    Evict(u8),
}

/// Local record of acknowledged bindings. One table per hardware bank.
/// The initial state permits an external key manager, as before. The
/// first explicit update or invalidation opts into managed enforcement.
/// All slots start unavailable in this mode.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Slots {
    active: bool,
    masks: [u8; 256],
    pending: Option<u8>,
}

impl Slots {
    /// Start with bindings managed by the caller.
    #[must_use]
    pub const fn external() -> Self {
        Self {
            active: false,
            masks: [0; 256],
            pending: None,
        }
    }
    /// The slot left ambiguous by cancellation or provider failure.
    #[must_use]
    pub const fn pending(&self) -> Option<u8> {
        self.pending
    }
    /// Whether this owner requires an acknowledged slot for each
    /// encrypted transfer.
    #[must_use]
    pub const fn managed(&self) -> bool {
        self.active
    }
    /// Stop relying on previously installed bindings. Any incomplete
    /// update still needs reconciliation on the same logical slot.
    pub fn invalidate(&mut self) {
        self.active = true;
        self.masks.fill(0);
    }
    /// Lose volatile managed state on an engine reset. External providers
    /// restore their own keys as part of the power sequence.
    pub fn reset(&mut self) {
        if self.active {
            self.invalidate();
        }
    }
    /// Validate host capabilities, the complete DUN range, and exact
    /// correspondence between the requested and installed data-unit size.
    #[inline]
    pub fn check_io(
        &self,
        profile: &Profile,
        context: Context,
        length: u32,
        max_dun: u64,
    ) -> Result<()> {
        profile.check_io(context, length, max_dun)?;
        if self.active
            && (self.pending.is_some()
                || size_mask(context.data_unit) != Some(self.masks[usize::from(context.slot)]))
        {
            return Err(Invalid::Unbound(context.slot).into());
        }
        Ok(())
    }

    fn begin(&mut self, slot: u8) -> Result<()> {
        if let Some(old) = self.pending
            && old != slot
        {
            return Err(Invalid::Pending(old).into());
        }
        self.active = true;
        self.pending = Some(slot);
        self.masks[usize::from(slot)] = 0;
        Ok(())
    }

    fn finish(&mut self, slot: u8, mask: u8) {
        self.masks[usize::from(slot)] = mask;
        self.pending = None;
    }

    /// Apply a checked change while the caller excludes new work and has
    /// drained dependent I/O. An attempted change that fails or is dropped
    /// blocks encrypted traffic. Complete the provider's recovery, then
    /// install or evict this same slot explicitly. Nothing is replayed.
    pub async fn update<H: Hal + ?Sized, K: Manager>(
        &mut self,
        h: &H,
        profile: &Profile,
        manager: &mut K,
        change: Update<K::Wrapped<'_>>,
    ) -> Result<()> {
        let (slot, install) = match change {
            Update::Install {
                slot,
                data_unit,
                key,
            } => (slot, Some((profile.binding(slot, data_unit)?, key))),
            Update::Evict(slot) => (slot, None),
        };
        if u16::from(slot) >= profile.slots() {
            return Err(Invalid::Slot(slot).into());
        }
        if !manager.available(profile, slot) {
            return Err(Invalid::Manager(slot).into());
        }
        self.begin(slot)?;
        let mask = if let Some((binding, key)) = install {
            manager.install(h, binding, key).await.map_err(provider)?;
            binding.size_mask
        } else {
            manager.remove(h, slot).await.map_err(provider)?;
            0
        };
        self.finish(slot, mask);
        Ok(())
    }
}

fn provider(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        kind => Fault::Manager(kind).into(),
    }
}

#[cfg(kani)]
#[kani::proof]
fn same_slot_after_cancel() {
    let mut slots = Slots::external();
    let target = kani::any();
    let other = kani::any();
    let previous = kani::any();
    slots.begin(other).unwrap();
    slots.finish(other, previous);
    slots.begin(target).unwrap();
    assert_eq!(slots.pending(), Some(target));
    assert_eq!(slots.masks[usize::from(target)], 0);
    assert_eq!(slots.begin(other).is_ok(), target == other);
    assert_eq!(slots.pending(), Some(target));
    let value = kani::any();
    slots.finish(target, value);
    assert_eq!(slots.masks[usize::from(target)], value);
    if target != other {
        assert_eq!(slots.masks[usize::from(other)], previous);
    }
}
