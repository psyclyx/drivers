//! System cache partition selection and ownership. Linux
//! `lwis_device_slc.c`. The caller prepares firmware handles and
//! applies each partition's memory attributes to its mappings.
use super::failure;
use crate::{Fault, Invalid, Result};
use hw::{Diag, Sleep, error::BusError};

/// Linux `MAX_NUM_PT`.
pub const MAX_PARTITIONS: usize = 16;

/// Nominal capacity and already allocated platform handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Partition<K> {
    /// Opaque handle, including any firmware generation.
    pub key: K,
    /// Returned partition ID.
    pub id: u16,
    /// Configured maximum capacity in KiB.
    pub kib: u32,
}

/// One generation of an enabled partition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Lease {
    owner: u16,
    slot: u8,
    id: u16,
    generation: u64,
    bytes: u64,
}
impl Lease {
    /// Platform partition ID.
    #[must_use]
    pub const fn id(self) -> u16 {
        self.id
    }
    /// Requested working set, in bytes.
    #[must_use]
    pub const fn bytes(self) -> u64 {
        self.bytes
    }
    /// Index in the sorted table.
    #[must_use]
    pub const fn slot(self) -> usize {
        self.slot as usize
    }
}

/// Platform service for preallocated partition handles. A request sets
/// the final state and may be repeated during recovery.
pub trait Service<K> {
    /// Provider failure.
    type Error: BusError;
    /// Enable or disable the prepared handle.
    fn set<H: Diag + Sleep + ?Sized>(
        &mut self,
        h: &H,
        key: K,
        enabled: bool,
    ) -> impl core::future::Future<Output = core::result::Result<(), Self::Error>>;
}

/// First-fit in ascending capacity order. Use byte-accurate comparisons
/// so a fractional KiB request never receives a smaller partition.
#[must_use]
pub fn select<K>(table: &[Partition<K>], busy: u16, bytes: u64) -> Option<usize> {
    if bytes == 0 {
        return None;
    }
    table
        .iter()
        .take(MAX_PARTITIONS)
        .enumerate()
        .position(|(i, p)| busy & (1u16 << i) == 0 && u64::from(p.kib) * 1024 >= bytes)
}

/// Serialized cache client. Retain it across enable and disable cycles
/// to distinguish stale releases from new allocations of the same ID.
pub struct Cache<'a, K> {
    owner: u16,
    table: &'a [Partition<K>],
    leases: [Option<Lease>; MAX_PARTITIONS],
    sizes: [Option<u64>; MAX_PARTITIONS],
    generation: u64,
    busy: u16,
    pending: Option<usize>,
}
impl<'a, K: Copy + Eq> Cache<'a, K> {
    /// Validate sorted capacities and unique provider identifiers.
    pub fn new(owner: u16, table: &'a [Partition<K>]) -> Result<Self> {
        if table.is_empty() || table.len() > MAX_PARTITIONS {
            return Err(Invalid::Partitions.into());
        }
        for (i, p) in table.iter().enumerate() {
            if p.kib == 0
                || table[..i]
                    .iter()
                    .any(|q| q.kib > p.kib || q.id == p.id || q.key == p.key)
            {
                return Err(Invalid::Partitions.into());
            }
        }
        Ok(Self {
            owner,
            table,
            leases: [None; MAX_PARTITIONS],
            sizes: [None; MAX_PARTITIONS],
            generation: 0,
            busy: 0,
            pending: None,
        })
    }
    /// Committed occupied slots.
    #[must_use]
    pub const fn busy(&self) -> u16 {
        self.busy
    }
    /// Slot to reconcile after cancellation or failure.
    #[must_use]
    pub const fn pending(&self) -> Option<usize> {
        self.pending
    }
    fn idle(&self) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        Ok(())
    }
    fn index(&self, lease: Lease) -> Result<usize> {
        let i = lease.slot();
        if self.leases[i] != Some(lease) {
            return Err(Invalid::Lease.into());
        }
        Ok(i)
    }
    /// Return the provider information for a valid lease.
    pub fn partition(&self, lease: Lease) -> Result<Partition<K>> {
        Ok(self.table[self.index(lease)?])
    }
    /// Most recent reported physical size, independent of the nominal
    /// table capacity. No report yet yields `None`.
    pub fn granted(&self, lease: Lease) -> Result<Option<u64>> {
        Ok(self.sizes[self.index(lease)?])
    }
    /// Record a provider notification for an active handle and return
    /// the affected lease. Pass only notifications for the current
    /// enable generation, after draining earlier disable notifications.
    pub fn resize(&mut self, key: K, bytes: u64) -> Option<Lease> {
        let i = self.table.iter().position(|p| p.key == key)?;
        let lease = self.leases[i]?;
        self.sizes[i] = Some(bytes);
        Some(lease)
    }
    async fn apply<P: Service<K> + ?Sized, H: Diag + Sleep + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        i: usize,
        active: bool,
    ) -> Result<()> {
        self.pending = Some(i);
        p.set(h, self.table[i].key, active)
            .await
            .map_err(|e| failure(e, Fault::Cache))?;
        self.pending = None;
        self.sizes[i] = None;
        Ok(())
    }
    /// Reserve and enable the smallest free partition covering `bytes`.
    /// Actual firmware grants can vary. Inspect notifications via `resize`.
    pub async fn acquire<P: Service<K> + ?Sized, H: Diag + Sleep + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        bytes: u64,
    ) -> Result<Lease> {
        self.idle()?;
        let i = select(self.table, self.busy, bytes).ok_or(Invalid::Allocation(bytes))?;
        let generation = self.generation.checked_add(1).ok_or(Invalid::Lease)?;
        self.apply(p, h, i, true).await?;
        let lease = Lease {
            owner: self.owner,
            slot: i as u8,
            id: self.table[i].id,
            generation,
            bytes,
        };
        self.generation = generation;
        self.busy |= 1u16 << i;
        self.leases[i] = Some(lease);
        Ok(lease)
    }
    /// Release a quiesced working set. Stale handles have no effect.
    pub async fn release<P: Service<K> + ?Sized, H: Diag + Sleep + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        lease: Lease,
    ) -> Result<()> {
        self.idle()?;
        let i = self.index(lease)?;
        self.apply(p, h, i, false).await?;
        self.leases[i] = None;
        self.busy &= !(1u16 << i);
        Ok(())
    }
    /// Reassert the previously committed state after cancellation or
    /// failure. Reconcile ambiguous lower-level RPCs first.
    pub async fn recover<P: Service<K> + ?Sized, H: Diag + Sleep + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        if let Some(i) = self.pending {
            self.apply(p, h, i, self.leases[i].is_some()).await?;
        }
        Ok(())
    }
    /// Disable all remaining leases after externally quiescing clients.
    pub async fn stop<P: Service<K> + ?Sized, H: Diag + Sleep + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        self.idle()?;
        for i in 0..self.table.len() {
            if let Some(lease) = self.leases[i] {
                self.release(p, h, lease).await?;
            }
        }
        Ok(())
    }
}
