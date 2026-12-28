//! Physical heap and VM ownership model. The monitor checks the same
//! DMA descriptors and allocation contents that firmware receives.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::time::Duration;
use hw::{BusAddr, DmaBuffer, Hal, Kind, wait::delay};
use qcom_memshare::{Key, Pool};
use qmi::memshare::{MAX_REQUEST, Request as HeapRequest};
use scm::{
    Reply, Request, Scm,
    memory::{HLOS, RW, RWX, Region},
};
use scm_model::Assignment;
use sim::{Device, Sim, SimDma};
use std::collections::{BTreeMap, BTreeSet};
/// Construct a complete remote request.
#[must_use]
pub fn packet(request: HeapRequest<'_>, transaction: u16) -> Vec<u8> {
    let mut bytes = vec![0; MAX_REQUEST];
    let n = request.write(&mut bytes, transaction).unwrap();
    bytes.truncate(n);
    bytes
}
/// Dynamically allocate poisoned physical buffers from the simulator.
pub struct Heap<'a, D> {
    sim: &'a Sim<D>,
    /// Reject the next allocation.
    pub exhausted: bool,
    /// Successful allocations and original lengths.
    pub allocated: Vec<(Key, BusAddr, usize)>,
    /// Buffers returned to the pool.
    pub returned: Vec<(Key, BusAddr)>,
}
impl<'a, D: Device> Heap<'a, D> {
    /// Bind to one simulation instance.
    pub fn new(sim: &'a Sim<D>) -> Self {
        Self {
            sim,
            exhausted: false,
            allocated: Vec::new(),
            returned: Vec::new(),
        }
    }
}
impl<D: Device> Pool for Heap<'_, D> {
    type Buffer = SimDma<D>;
    fn take(&mut self, key: Key, len: usize, align: usize) -> Option<Self::Buffer> {
        if core::mem::take(&mut self.exhausted) {
            return None;
        }
        let buffer = self.sim.alloc(len, align as u64);
        let base = buffer.bus_addr();
        self.sim.with_bus(|bus| bus.region_mut(base).fill(0xa5));
        self.allocated.push((key, base, len));
        Some(buffer)
    }
    fn put(&mut self, key: Key, buffer: Self::Buffer) {
        let base = buffer.bus_addr();
        assert!(self.allocated.contains(&(key, base, buffer.len())));
        assert!(!self.returned.contains(&(key, base)));
        self.returned.push((key, base));
    }
}
/// Fault applied to a single ownership transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Reject the SCM command before making any changes.
    Reject(u64),
    /// Fail before acceptance.
    Gone,
    /// Apply the change but lose its reply.
    Lost,
}
/// Monitor with exclusive physical extents.
pub struct Model<'a, D> {
    sim: &'a Sim<D>,
    /// Assignment history.
    pub calls: Vec<Assignment>,
    /// Each active base maps to its owning VM ID and extent.
    pub active: BTreeMap<u64, (u8, Region)>,
    /// Bases the host kept access to.
    pub shared: BTreeSet<u64>,
    /// Failure for the next assignment.
    pub fault: Option<Fault>,
    /// Delay before command acceptance.
    pub latency: Duration,
}
impl<'a, D: Device> Model<'a, D> {
    /// Begin with a host-owned pool.
    pub fn new(sim: &'a Sim<D>) -> Self {
        Self {
            sim,
            calls: Vec::new(),
            active: BTreeMap::new(),
            shared: BTreeSet::new(),
            fault: None,
            latency: Duration::ZERO,
        }
    }
    fn apply(&mut self, assignment: &Assignment) {
        let region = assignment.region;
        assert_eq!(region.base % 4096, 0);
        assert_eq!(region.size % 4096, 0);
        let (&(owner, permissions), kept) = assignment.grants.split_last().unwrap();
        // The host is the only VM that may share.
        assert!(kept.is_empty() || kept == [(u32::from(HLOS), u32::from(RW))]);
        let owner = u8::try_from(owner).unwrap();
        assert!(owner < 64);
        if owner == HLOS {
            assert_eq!(permissions, u32::from(RWX));
            let (previous, old) = self.active.remove(&region.base).unwrap();
            assert_eq!(region, old);
            let host = u64::from(self.shared.remove(&region.base)) << HLOS;
            assert_eq!(assignment.owners, 1 << previous | host);
        } else {
            assert_eq!(permissions, u32::from(RW));
            assert_eq!(assignment.owners, 1 << HLOS);
            assert!(
                self.active.values().all(
                    |(_, r)| r.end().unwrap() <= region.base || region.end().unwrap() <= r.base
                )
            );
            self.sim.with_bus(|bus| {
                let bytes = bus.region(BusAddr(region.base));
                assert!(bytes[..region.size as usize].iter().all(|v| *v == 0));
            });
            self.active.insert(region.base, (owner, region));
            if !kept.is_empty() {
                self.shared.insert(region.base);
            }
        }
    }
}
impl<D: Device> Scm for Model<'_, D> {
    type Error = Kind;
    async fn call<H: Hal + ?Sized>(&mut self, h: &H, r: &Request) -> Result<Reply, Kind> {
        if !self.latency.is_zero() {
            delay(h, self.latency).await;
        }
        let a = self.sim.with_bus(|bus| Assignment::read(bus, r));
        self.calls.push(a.clone());
        let fault = self.fault.take();
        match fault {
            Some(Fault::Reject(v)) => return Ok(Reply([v, 0, 0])),
            Some(Fault::Gone) => return Err(Kind::Gone),
            Some(Fault::Lost) | None => {}
        }
        self.apply(&a);
        if fault == Some(Fault::Lost) {
            Err(Kind::Timeout)
        } else {
            Ok(Reply::default())
        }
    }
}
