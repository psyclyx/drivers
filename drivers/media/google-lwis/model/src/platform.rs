//! Simulated power resources, performance requests and cache partitions.
use core::time::Duration;
use google_lwis::platform::{
    dpm::{self, Vote},
    power::{self, Resource},
    slc,
};
use hw::{Diag, Instant, Kind, Sleep, wait};

/// A physical request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Call {
    /// One logical power resource.
    Power(Resource, bool),
    /// A device and QoS request.
    Qos(u16, Vote),
    /// Partition activation.
    Cache(u16, bool),
}

/// Failure plan for a single call.
#[derive(Debug, Clone, Copy)]
pub struct Fault {
    /// Zero-based attempt number.
    pub attempt: usize,
    /// Whether the device has applied the request before reporting a failure.
    pub applied: bool,
    /// Service error.
    pub kind: Kind,
}

/// One switch or vote is applied at request time and acknowledged
/// after `delay`. Dropping a pending future loses the reply.
#[derive(Debug, Default)]
pub struct Services {
    /// Service response latency.
    pub delay: Duration,
    /// All attempts in order.
    pub attempts: Vec<(Instant, Call)>,
    active: Vec<Resource>,
    cache: Vec<u16>,
    votes: Vec<(u16, Vote)>,
    failures: Vec<Fault>,
}
impl Services {
    /// Inject one service failure.
    pub fn inject(&mut self, fault: Fault) {
        self.failures.push(fault);
    }
    /// Is the resource currently requested?
    #[must_use]
    pub fn active(&self, resource: Resource) -> bool {
        self.active.contains(&resource)
    }
    /// Enabled partitions.
    #[must_use]
    pub fn partitions(&self) -> &[u16] {
        &self.cache
    }
    /// Outstanding throughput and bandwidth requests.
    #[must_use]
    pub fn votes(&self) -> &[(u16, Vote)] {
        &self.votes
    }
    fn set<T: Eq>(list: &mut Vec<T>, v: T, enabled: bool) {
        list.retain(|x| *x != v);
        if enabled {
            list.push(v);
        }
    }
    fn commit(&mut self, call: Call) {
        match call {
            Call::Power(resource, enabled) => Self::set(&mut self.active, resource, enabled),
            Call::Cache(key, enabled) => Self::set(&mut self.cache, key, enabled),
            Call::Qos(owner, vote) => {
                self.votes.retain(|&(id, old)| {
                    id != owner
                        || match (old, vote) {
                            (Vote::Minimum(a, _), Vote::Minimum(b, _)) => a != b,
                            (Vote::Bandwidth(a, _), Vote::Bandwidth(b, _)) => a != b,
                            _ => true,
                        }
                });
                let keep = match vote {
                    Vote::Minimum(_, rate) => rate.is_some(),
                    Vote::Bandwidth(_, bw) => bw != dpm::Bandwidth::IDLE,
                };
                if keep {
                    self.votes.push((owner, vote));
                }
            }
        }
    }
    async fn perform<H: Sleep + ?Sized>(&mut self, h: &H, call: Call) -> Result<(), Kind> {
        let index = self.attempts.len();
        self.attempts.push((h.now(), call));
        let fault = self.failures.iter().find(|f| f.attempt == index).copied();
        if fault.is_none_or(|f| f.applied) {
            self.commit(call);
        }
        wait::delay(h, self.delay).await;
        fault.map_or(Ok(()), |f| Err(f.kind))
    }
}
impl power::Service for Services {
    type Error = Kind;
    async fn set<H: Diag + Sleep + ?Sized>(
        &mut self,
        h: &H,
        resource: Resource,
        active: bool,
    ) -> Result<(), Kind> {
        self.perform(h, Call::Power(resource, active)).await
    }
}
impl dpm::Service for Services {
    type Error = Kind;
    async fn apply<H: Diag + Sleep + ?Sized>(
        &mut self,
        h: &H,
        owner: u16,
        vote: Vote,
    ) -> Result<(), Kind> {
        self.perform(h, Call::Qos(owner, vote)).await
    }
}
impl slc::Service<u16> for Services {
    type Error = Kind;
    async fn set<H: Diag + Sleep + ?Sized>(
        &mut self,
        h: &H,
        key: u16,
        enabled: bool,
    ) -> Result<(), Kind> {
        self.perform(h, Call::Cache(key, enabled)).await
    }
}
