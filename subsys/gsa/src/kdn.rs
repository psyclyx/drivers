//! Storage key distribution via the Google security processor.
//!
//! Only the secure processor interprets an ESK-wrapped storage key.
//! A separate derivation operation returns the authorized software child.
//! Keep exclusive ownership of each slot until dependent I/O completes.
//!
//! linux: `include/linux/gsa/gsa_kdn.h`, `drivers/ufs/ufs-pixel-crypto.c`
//! and `include/linux/blk-crypto.h`.
use core::future::Future;
use hw::{Hal, error::BusError};

/// Firmware reserves one of sixteen entries for the self-test slot.
pub const SLOTS: u8 = 15;
/// Maximum size of the opaque wrapped value accepted by blk-crypto.
pub const MAX_WRAPPED: usize = 128;
/// Length of the software child in bytes.
pub const SOFTWARE: usize = 32;

/// Programmable storage slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Slot(u8);

impl Slot {
    /// Exclude the reserved entry and out-of-range values.
    #[must_use]
    pub const fn new(slot: u8) -> Option<Self> {
        if slot < SLOTS { Some(Self(slot)) } else { None }
    }

    /// Wire index.
    #[must_use]
    pub const fn index(self) -> u8 {
        self.0
    }
}

/// Opaque, caller-owned wrapped bytes. Never included in diagnostics.
pub struct Wrapped<'a>(&'a [u8]);

impl<'a> Wrapped<'a> {
    /// Check transport length. Empty values are reserved for eviction.
    /// The firmware validates the format, integrity and authorization.
    #[must_use]
    pub const fn new(bytes: &'a [u8]) -> Option<Self> {
        if bytes.is_empty() || bytes.len() > MAX_WRAPPED {
            None
        } else {
            Some(Self(bytes))
        }
    }

    /// Borrow the transport payload.
    #[must_use]
    pub const fn bytes(&self) -> &'a [u8] {
        self.0
    }
}

/// A change requiring the storage host to block new work and drain I/O.
pub enum Update<'a> {
    /// Install the authorized storage key for this slot.
    Program(Slot, Wrapped<'a>),
    /// Revoke the slot by sending zero bytes.
    Evict(Slot),
}
impl Update<'_> {
    /// Storage index that must remain blocked across partial updates.
    #[must_use]
    pub const fn slot(&self) -> Slot {
        match self {
            Self::Program(slot, _) | Self::Evict(slot) => *slot,
        }
    }
}

/// A serialized mailbox operation.
pub enum Operation<'a> {
    /// Select master keys with PRDT IVs and software per-file derivation.
    /// Reset the host to apply the new mode before dispatching transfers.
    Configure,
    /// Repopulate slots from retained security-processor state.
    Restore,
    /// Install or evict one key on a drained host.
    Update(Update<'a>),
    /// Ask firmware for the software child. On success the caller is
    /// responsible for protecting and clearing the output.
    Derive(Wrapped<'a>, &'a mut [u8; SOFTWARE]),
}

/// Sole owner of the secure key distribution mailbox.
///
/// For requests involving a data buffer, hold the wake lease and DMA
/// mappings until the response has been consumed or the engine reset.
/// Finish a late reply after cancellation. A cancelled update leaves
/// the addressed storage slot unusable until reconciled.
pub trait Service {
    /// Provider-specific transport or secure-processor failure.
    type Error: BusError;
    /// Send one command and check its response.
    fn kdn<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        op: Operation<'_>,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// A key distribution command has an outstanding firmware response.
    fn kdn_pending(&self) -> bool;
    /// Wait for the previous command without reissuing it. Discard any
    /// unconsumed software output and reclaim staging memory.
    fn finish_kdn<H: Hal + ?Sized>(
        &mut self,
        h: &H,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn lengths_and_indices(index in any::<u8>(),n in 0usize..256) {
            prop_assert_eq!(Slot::new(index).map(Slot::index),(index<15).then_some(index));
            let bytes = [0u8;256];
            let value = Wrapped::new(&bytes[..n]);
            prop_assert_eq!(value.is_some(),(1..=128).contains(&n));
            if let (Some(slot),Some(wrapped))=(Slot::new(index),value){
                prop_assert_eq!(wrapped.bytes(),&bytes[..n]);
                prop_assert_eq!(Update::Program(slot,wrapped).slot(),slot);
                prop_assert_eq!(Update::Evict(slot).slot(),slot);
            }
        }
    }
}
