//! Simulated RMTFS remote, sector store and VM assignments.
//! The store can lose a completion after the write has taken effect.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::{mem, time::Duration};
use hw::{BusAddr, Hal, Kind, wait::delay};
use qcom_rmtfs::{Completion, Job, Operation, Sector, Sharing, Storage};
use qmi::rmtfs::{MAX_REQUEST, Request as Command, SECTOR};
use scm::{
    Reply, Request, Scm,
    memory::{HLOS, MSS_MSA, NAV, RW, Region},
};
use scm_model::Assignment;
use sim::{Device, Sim};
use std::collections::VecDeque;

/// Encode one application datagram, without a QRTR envelope.
#[must_use]
pub fn packet(request: Command<'_>, transaction: u16) -> Vec<u8> {
    let mut data = vec![0; MAX_REQUEST];
    let n = request.encode(&mut data, transaction).unwrap();
    data.truncate(n);
    data
}

/// Sector-addressed objects and completion script.
#[derive(Default)]
pub struct Disk {
    /// One array of sectors per configured volume, indexed by caller ID.
    pub volumes: Vec<Vec<Sector>>,
    /// Commands accepted by the backend.
    pub history: Vec<Job>,
    /// Scripted completions. Advance once per command, including syncs.
    pub results: VecDeque<Completion>,
    /// One-shot delay after committing a job, before acknowledging it.
    pub latency: Duration,
    /// Last job's committed outcome, available even after cancellation.
    pub completed: Option<(Job, Completion)>,
}
impl Disk {
    /// Start with zeroed sectors in each logical volume.
    #[must_use]
    pub fn new(lengths: &[usize]) -> Self {
        Self {
            volumes: lengths.iter().map(|&len| vec![[0; SECTOR]; len]).collect(),
            ..Self::default()
        }
    }
}
impl Storage for Disk {
    async fn perform<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        job: Job,
        sector: &mut Sector,
    ) -> Completion {
        self.history.push(job);
        let volume = &mut self.volumes[job.caller as usize];
        let result = self.results.pop_front().unwrap_or(Ok(()));
        if result.is_ok() {
            match job.operation {
                Operation::Read(i) => *sector = volume[i as usize],
                Operation::Write(i) => volume[i as usize] = *sector,
                Operation::Sync => (),
            }
        }
        self.completed = Some((job, result));
        let d = mem::take(&mut self.latency);
        if !d.is_zero() {
            delay(h, d).await;
        }
        result
    }
}

/// Physical assignment monitor checking both grant directions.
pub struct Model<'a, D> {
    s: &'a Sim<D>,
    region: Region,
    sharing: Sharing,
    /// Effective owner set includes the restricted remote processors.
    pub active: bool,
    /// Descriptor contents as seen by firmware.
    pub assignments: Vec<Assignment>,
    /// Pre-acceptance monitor outcomes.
    pub monitor: scm_model::Model,
    /// Drop the next successful status after applying it.
    pub lose: bool,
    /// One-shot latency before acceptance.
    pub latency: Duration,
}
impl<'a, D: Device> Model<'a, D> {
    /// Bind to the physical payload that the simulator expects.
    pub fn new(s: &'a Sim<D>, region: Region, sharing: Sharing) -> Self {
        Self {
            s,
            region,
            sharing,
            active: false,
            assignments: Vec::new(),
            monitor: scm_model::Model::default(),
            lose: false,
            latency: Duration::ZERO,
        }
    }
    fn apply(&mut self, a: &Assignment) {
        let mut ids = vec![HLOS, MSS_MSA];
        if self.sharing == Sharing::Navigation {
            ids.push(NAV);
        }
        let mask = ids.iter().fold(0u64, |n, &vm| n | (1 << vm));
        let grants = if self.active { &ids[..1] } else { &ids[..] };
        assert_eq!(a.region, self.region);
        assert_eq!(a.owners, if self.active { mask } else { 1 << HLOS });
        assert!(
            a.grants
                .iter()
                .copied()
                .eq(grants.iter().map(|&vm| (u32::from(vm), u32::from(RW))))
        );
        if !self.active {
            let mut data = vec![0x5a; self.region.size as usize];
            self.s
                .with_bus(|b| b.read(BusAddr(self.region.base), &mut data));
            assert!(data.iter().all(|&b| b == 0));
        }
        self.active = !self.active;
    }
}
impl<D: Device> Scm for Model<'_, D> {
    type Error = Kind;
    async fn call<H: Hal + ?Sized>(&mut self, h: &H, r: &Request) -> Result<Reply, Kind> {
        let d = mem::take(&mut self.latency);
        if !d.is_zero() {
            delay(h, d).await;
        }
        let assignment = self.s.with_bus(|b| Assignment::read(b, r));
        self.assignments.push(assignment.clone());
        let reply = self.monitor.call(h, r).await?;
        if reply.0[0] == 0 {
            self.apply(&assignment);
            if mem::take(&mut self.lose) {
                return Err(Kind::Timeout);
            }
        }
        Ok(reply)
    }
}
