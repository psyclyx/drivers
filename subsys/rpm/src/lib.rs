//! Qualcomm Resource Power Manager client interface.
//!
//! ## Layers
//!
//! [`Rpm`] accepts a collection of key/value pairs on one resource in
//! one power context. The transport owns wire framing, deadlines and
//! acknowledgement handling. [`Fields`] coalesces repeated votes.
//!
//! ## Who owns what
//!
//! The platform gives each physical resource a single aggregator.
//! Clock, regulator and interconnect clients supply already aggregated
//! values. Retain the last acknowledged state separately from a proposal.
//!
//! ## Lifecycle
//!
//! Start the messaging transport first. If sleep votes are buffered,
//! flush them before entering sleep. After a firmware reset discard all
//! caches and apply the complete state again.
#![no_std]
#![forbid(unsafe_code)]
pub mod sleep;
pub use hw::error::BusError;
use hw::{Diag, Sleep};
/// Diagnostic name.
pub const DEVICE: &str = "rpm";
#[cfg(kani)]
mod proofs;
/// Firmware power context.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Set {
    /// Active state.
    Active,
    /// Sleep state.
    Sleep,
}

/// An RPM resource type and numeric instance.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Resource {
    /// Four-byte little-endian type code.
    pub kind: u32,
    /// Instance number.
    pub id: u32,
}

impl Resource {
    /// Construct using an RPM four-character resource code.
    pub const fn new(kind: [u8; 4], id: u32) -> Self {
        Self {
            kind: u32::from_le_bytes(kind),
            id,
        }
    }
}
/// Aligned firmware vote payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Value {
    /// Zero-length invalidation.
    Release,
    /// Single word parameter.
    Word(u32),
    /// Two-word parameter, e.g. bandwidth.
    Wide(u64),
}

impl Value {
    /// Length of the firmware value in bytes.
    pub const fn bytes(self) -> usize {
        match self {
            Self::Release => 0,
            Self::Word(_) => 4,
            Self::Wide(_) => 8,
        }
    }
}
/// One key/value pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vote {
    /// Little-endian resource parameter key.
    pub key: u32,
    /// Proposed value.
    pub value: Value,
}

impl Vote {
    /// Single-word parameter.
    pub const fn word(key: u32, value: u32) -> Self {
        Self {
            key,
            value: Value::Word(value),
        }
    }
    /// Two-word parameter.
    pub const fn wide(key: u32, value: u64) -> Self {
        Self {
            key,
            value: Value::Wide(value),
        }
    }
    /// Clear the vote for this key.
    pub const fn release(key: u32) -> Self {
        Self {
            key,
            value: Value::Release,
        }
    }
}
/// A non-allocating set of distinct keys in first-write order.
#[derive(Clone, Copy, Debug)]
pub struct Fields<const N: usize> {
    data: [Vote; N],
    used: usize,
}
impl<const N: usize> Default for Fields<N> {
    fn default() -> Self {
        Self::new()
    }
}
impl<const N: usize> Fields<N> {
    /// Empty set.
    pub const fn new() -> Self {
        Self {
            data: [Vote::release(0); N],
            used: 0,
        }
    }
    /// Reset for another resource.
    pub fn clear(&mut self) {
        self.used = 0;
    }
    /// Number of distinct keys.
    pub const fn len(&self) -> usize {
        self.used
    }
    /// No updates to submit.
    pub const fn is_empty(&self) -> bool {
        self.used == 0
    }
    /// All pending values.
    pub fn votes(&self) -> &[Vote] {
        &self.data[..self.used]
    }
    /// Current value for this key, including invalidation.
    pub fn get(&self, key: u32) -> Option<Value> {
        self.votes().iter().find(|v| v.key == key).map(|v| v.value)
    }
    /// Replace an existing key even in a full set. Failure preserves the set.
    pub fn insert(&mut self, vote: Vote) -> bool {
        if let Some(slot) = self.data[..self.used]
            .iter_mut()
            .find(|v| v.key == vote.key)
        {
            *slot = vote;
            return true;
        }
        if self.used == N {
            return false;
        }
        self.data[self.used] = vote;
        self.used += 1;
        true
    }
    /// Merge a complete resource update. Either every key fits or none change.
    pub fn merge(&mut self, values: &[Vote]) -> bool {
        let extra = values
            .iter()
            .enumerate()
            .filter(|(i, v)| {
                self.get(v.key).is_none() && !values[..*i].iter().any(|old| old.key == v.key)
            })
            .count();
        if extra > N - self.used {
            return false;
        }
        for &v in values {
            self.insert(v);
        }
        true
    }
}
/// Resource transport. linux: msm_rpm_send_message.
/// Active writes complete on acknowledgement. A transport that buffers
/// sleep votes takes ownership of the values before returning success.
pub trait Rpm {
    /// Adapter-specific error.
    type Error: BusError;
    /// Apply all fields in the indicated context of exactly one resource.
    fn vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        resource: Resource,
        values: &[Vote],
    ) -> impl core::future::Future<Output = Result<(), Self::Error>>;
}
impl<B: Rpm + ?Sized> Rpm for &mut B {
    type Error = B::Error;
    fn vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        resource: Resource,
        values: &[Vote],
    ) -> impl core::future::Future<Output = Result<(), Self::Error>> {
        (**self).vote(h, set, resource, values)
    }
}
