//! VM assignment monitor that reads descriptors on the simulated bus.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Hal, Kind};
use qcom_secure_buffer::Config;
use scm::{
    Reply, Request, Scm,
    memory::{Grant, Region},
    service::ASSIGN,
};
use scm_model::Assignment;
use sim::{Bus, Device, Sim};

/// One-shot behavior for the next SCM request.
#[derive(Debug, Clone, Copy)]
pub enum Failure {
    /// Transport failure before activation.
    Before(Kind),
    /// Lost reply after a successful grant.
    Lost(Kind),
    /// Return a nonzero firmware status after granting the first n
    /// sections of the request. Zero sections simulates full refusal.
    Partial(usize, u64),
}
/// Synthetic secure world tracking the assignments of a pinned list.
#[derive(Debug)]
pub struct Firmware {
    regions: Vec<Region>,
    grants: Vec<Vec<Grant>>,
    /// Commands visible at the monitor.
    pub batches: Vec<Vec<Assignment>>,
}
impl Firmware {
    /// Initialize each section with the listed owner permissions.
    pub fn new(regions: &[Region], initial: &[Grant]) -> Self {
        Self {
            regions: regions.to_vec(),
            grants: vec![initial.to_vec(); regions.len()],
            batches: Vec::new(),
        }
    }
    /// Actual grant for one section, including after a lost reply.
    pub fn grants(&self, index: usize) -> &[Grant] {
        &self.grants[index]
    }
    fn update(&mut self, bus: &Bus, r: &Request, limit: usize) {
        let batch = Assignment::batch(bus, r);
        assert!(batch.len() <= usize::from(Config::LINUX.sections));
        if batch.len() > 1 {
            assert!(batch.iter().map(|m| m.region.size).sum::<u64>() < Config::LINUX.bytes);
        }
        let mut last = None;
        for (i, map) in batch.iter().enumerate() {
            let index = self
                .regions
                .iter()
                .position(|region| *region == map.region)
                .expect("unknown extent");
            if let Some(previous) = last {
                assert_eq!(index, previous + 1);
            }
            last = Some(index);
            let owners = self.grants[index]
                .iter()
                .fold(0u64, |mask, g| mask | (1 << g.vmid));
            assert_eq!(map.owners, owners);
            if i < limit {
                self.grants[index] = map
                    .grants
                    .iter()
                    .map(|&(vmid, permissions)| Grant {
                        vmid: vmid as u8,
                        permissions: permissions as u8,
                    })
                    .collect();
            }
        }
        self.batches.push(batch);
    }
    /// Execute an assignment on the monitor side of a production SCM
    /// adapter. Pass other services through to the parent firmware model.
    pub fn reply(&mut self, bus: &Bus, r: &Request) -> Option<Reply> {
        if r.command != ASSIGN {
            return None;
        }
        self.update(bus, r, usize::MAX);
        Some(Reply::default())
    }
}
/// Direct service adapter with deterministic partial-failure injection.
pub struct Model<'a, D> {
    host: &'a Sim<D>,
    /// Actual monitor state.
    pub firmware: Firmware,
    /// Apply once on the next request.
    pub failure: Option<Failure>,
    /// Wait once before accepting the next call.
    pub delay: Duration,
}
impl<'a, D> Model<'a, D> {
    /// Bind the secure world to the simulator's bus.
    pub fn new(host: &'a Sim<D>, regions: &[Region], initial: &[Grant]) -> Self {
        Self {
            host,
            firmware: Firmware::new(regions, initial),
            failure: None,
            delay: Duration::ZERO,
        }
    }
}
impl<D: Device> Scm for Model<'_, D> {
    type Error = Kind;
    async fn call<H: Hal + ?Sized>(&mut self, h: &H, r: &Request) -> Result<Reply, Kind> {
        if !self.delay.is_zero() {
            let delay = core::mem::take(&mut self.delay);
            hw::wait::delay(h, delay).await;
        }
        let failure = self.failure.take();
        if let Some(Failure::Before(k)) = failure {
            return Err(k);
        }
        if let Some(Failure::Partial(n, status)) = failure {
            assert_ne!(status, 0);
            self.host.with_bus(|bus| self.firmware.update(bus, r, n));
            return Ok(Reply([status, 0, 0]));
        }
        let reply = self
            .host
            .with_bus(|bus| self.firmware.reply(bus, r).unwrap());
        if let Some(Failure::Lost(k)) = failure {
            return Err(k);
        }
        Ok(reply)
    }
}
