//! Recover a single static process domain without resetting the transport.
//!
//! linux: drivers/char/adsprpc.c fastrpc_setup_service_locator,
//! fastrpc_pdr_notifier_cb, fastrpc_notify_users_staticpd_pdr,
//! fastrpc_mmap_remove_pdr, fastrpc_init_attach and
//! fastrpc_init_create_static_process. The service names and domain
//! paths are protocol identifiers. The host discovers the instance
//! through SERVREG and binds each listener to the corresponding service.
//!
//! The root processor and other protection domains may still be running
//! during a restart. A service state notification never proves that DMA
//! has stopped. Retain all grants and mappings until the relevant owners
//! have quiesced and [Controller::after_service_reset] succeeds.
use super::Controller;
use crate::{
    Domain, Invalid, Lease, Mapping, Operation, Pages, Phase, Result, Session, Ticket,
    error::{AUTHORITY, BUSY, STATE},
    job::Work,
};
use hw::{Barrier, DmaBuffer, Fence};
pub use qmi::servreg::notify::State as ServiceState;

/// Downstream FastRPC service names and protection domains.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Service {
    /// Audio static process on ADSP.
    Audio,
    /// Sensor process on ADSP.
    AdspSensors,
    /// Sensor process on the sensor DSP.
    SlpiSensors,
}
impl Service {
    /// Service locator lookup key.
    pub const fn lookup(self) -> &'static [u8] {
        match self {
            Self::Audio => b"avs/audio",
            Self::AdspSensors | Self::SlpiSensors => b"tms/servreg",
        }
    }
    /// Select this exact domain from the lookup results.
    pub const fn path(self) -> &'static [u8] {
        match self {
            Self::Audio => b"msm/adsp/audio_pd",
            Self::AdspSensors => b"msm/adsp/sensor_pd",
            Self::SlpiSensors => b"msm/slpi/sensor_pd",
        }
    }
    fn allows_attachment(self, domain: Domain) -> bool {
        self != Self::Audio && domain == Domain::Sensors
    }
    fn allows(self, op: Operation<'_>) -> bool {
        match op {
            Operation::Attach(domain) => self.allows_attachment(domain),
            Operation::Static { name, .. } => {
                self == Self::Audio && name.strip_suffix(&[0]).unwrap_or(name) == AUDIO
            }
            Operation::Create(_) => false,
            _ => true,
        }
    }
}
/// Name used for a downstream static audio process.
pub const AUDIO: &[u8] = b"audiopd";
impl Session {
    /// Restrict this identity to a static service. The service must be
    /// reported up before new calls can be queued. This grants no extra
    /// access. Give all users of the same process the same binding.
    #[must_use]
    pub const fn watch(mut self, service: Service) -> Self {
        self.service = Some(service);
        self
    }
    /// Monitored service, if configured before pool registration.
    pub const fn service(&self) -> Option<Service> {
        self.service
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Monitor {
    state: ServiceState,
    retiring: bool,
}
impl Monitor {
    pub(super) const EMPTY: Self = Self {
        state: ServiceState::Uninitialized,
        retiring: false,
    };
    fn report(&mut self, state: ServiceState, exposed: bool) {
        if state == ServiceState::Down && exposed {
            self.retiring = true;
        }
        self.state = state;
    }
    const fn accepting(self) -> bool {
        matches!(self.state, ServiceState::Up) && !self.retiring
    }
}
/// Service state and any remaining barriers to selective recovery.
/// Only a caller-confirmed quiescent domain can be reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Most recent service registry report.
    pub state: ServiceState,
    /// Down was seen and the old sessions have yet to be retired.
    pub retiring: bool,
    /// Confirmed attachments and created processes.
    pub attached: usize,
    /// Regions still reserved by jobs or the remote.
    pub regions: usize,
    /// All queued, outstanding and unretired jobs of these sessions.
    pub jobs: usize,
    /// Published zero-PID operations still owned by the root process.
    pub root: usize,
    /// Regions protected by the root until a secure heap release.
    pub protected: usize,
}
impl Status {
    /// New submissions are allowed, subject to normal ownership checks.
    pub const fn accepting(self) -> bool {
        Monitor {
            state: self.state,
            retiring: self.retiring,
        }
        .accepting()
    }
}
fn protected(lease: Lease) -> bool {
    matches!(
        lease,
        Lease::Protected
            | Lease::Mapped {
                mapping: Mapping::Legacy(Pages::Heap) | Mapping::Compat(Pages::Heap),
                ..
            }
    )
}
impl<D: DmaBuffer> Controller<'_, '_, D> {
    fn watched(&self, owner: usize) -> Option<Monitor> {
        self.pool.sessions[owner]
            .service
            .map(|s| self.monitors[s as usize])
    }
    pub(super) fn available(&self, owner: usize) -> Result<()> {
        if self.watched(owner).is_some_and(|m| !m.accepting()) {
            return Err(Invalid::Offline.into());
        }
        Ok(())
    }
    pub(super) fn check_operation(&self, owner: usize, op: Operation<'_>) -> Result<()> {
        let Some(service) = self.pool.sessions[owner].service else {
            return Ok(());
        };
        self.available(owner)?;
        if !service.allows(op) {
            return Err(AUTHORITY);
        }
        if let Operation::Static { heap, .. } = op {
            // Downstream shares a single static audio heap. Serialize its
            // creation and keep an existing heap pinned until PDR or SSR.
            let same = |id: usize| self.pool.sessions[id].service == Some(service);
            let opening = self.pool.slots.iter().any(|s| {
                same(s.owner)
                    && s.job.is_some_and(|j| {
                        j.phase != Phase::Complete && matches!(j.work, Work::Open(..))
                    })
            });
            if opening
                || heap.is_some()
                    && self
                        .pool
                        .regions
                        .iter()
                        .any(|m| same(m.owner) && m.lease == Lease::Persistent)
            {
                return Err(BUSY);
            }
        }
        Ok(())
    }
    pub(super) fn check_region(&self, index: usize) -> Result<()> {
        if let Some(m) = self.pool.regions.get(index)
            && matches!(m.lease, Lease::Mapped { .. })
        {
            self.available(m.owner)?;
        }
        Ok(())
    }
    /// User process requests must never retire through an old status,
    /// poll word or response after DOWN. Kernel calls use PID zero and
    /// can still complete on the surviving root.
    pub(super) fn blocked(&self, owner: usize, client: u32) -> bool {
        client != 0 && self.watched(owner).is_some_and(|m| m.retiring)
    }
    /// Apply a new notifier report to all matching clients. Down latches
    /// pending retirement if any process, job or lease remains. A later
    /// Up cannot retire old resources. An initially down service with
    /// nothing to retire can start directly on the first Up.
    /// Use [Self::after_reset] instead if the root processor went away.
    pub fn report(&mut self, service: Service, state: ServiceState) -> Result<()> {
        let current = self.status(service)?;
        self.monitors[service as usize].report(
            state,
            current.attached != 0 || current.jobs != 0 || current.regions != 0,
        );
        Ok(())
    }
    /// Snapshot the selected service before and after a notification.
    pub fn status(&self, service: Service) -> Result<Status> {
        self.running()?;
        let owned = |id: usize| self.pool.sessions[id].service == Some(service);
        if !self
            .pool
            .sessions
            .iter()
            .any(|s| s.service == Some(service))
        {
            return Err(Invalid::Session.into());
        }
        let current = self.monitors[service as usize];
        let attached = self
            .pool
            .sessions
            .iter()
            .filter(|s| s.service == Some(service) && s.domain.is_some())
            .count();
        let mut jobs = 0;
        let mut root = 0;
        for s in self.pool.slots.iter().filter(|s| owned(s.owner)) {
            if let Some(j) = s.job {
                jobs += 1;
                root += usize::from(j.waiting() && j.message.client == 0);
            }
        }
        let mut protected_count = 0;
        let mut regions = 0;
        for r in self.pool.regions.iter().filter(|r| owned(r.owner)) {
            regions += usize::from(!r.available());
            protected_count += usize::from(protected(r.lease));
        }
        Ok(Status {
            state: current.state,
            retiring: current.retiring,
            attached,
            regions,
            jobs,
            root,
            protected: protected_count,
        })
    }
    /// **Only after confirmed service reset and DMA quiescence.** The host
    /// must isolate every old alias and verify that the root relinquished
    /// the service's retained descriptors, heaps and mappings. An
    /// outstanding root call or a protected heap blocks selective recovery.
    /// Escalate to full processor recovery if either cannot retire.
    ///
    /// The callback identifies discarded tickets and their former phases.
    /// Do not reuse storage or restart clients until this method returns.
    /// An Up seen before retirement remains valid. The context sequence
    /// never rewinds, so late replies cannot release a replacement job.
    pub fn after_service_reset(
        &mut self,
        h: &(impl Barrier + ?Sized),
        service: Service,
        mut discard: impl FnMut(Ticket, Phase),
    ) -> Result<()> {
        let status = self.status(service)?;
        if !status.retiring {
            return Err(STATE);
        }
        if status.root != 0 || status.protected != 0 {
            return Err(BUSY);
        }
        let owned = |id: usize| self.pool.sessions[id].service == Some(service);
        for s in self.pool.slots.iter_mut().filter(|s| owned(s.owner)) {
            if let Some(job) = s.job {
                discard(job.ticket, job.phase);
                s.release();
            }
        }
        for r in self.pool.regions.iter_mut().filter(|r| owned(r.owner)) {
            r.reset();
        }
        h.fence(Fence::DmaRead);
        for s in self
            .pool
            .sessions
            .iter_mut()
            .filter(|s| s.service == Some(service))
        {
            s.domain = None;
        }
        self.monitors[service as usize].retiring = false;
        Ok(())
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    fn state(n: u8) -> ServiceState {
        match n & 3 {
            0 => ServiceState::Uninitialized,
            1 => ServiceState::Up,
            2 => ServiceState::EarlyDown,
            _ => ServiceState::Down,
        }
    }
    #[kani::proof]
    fn down_is_sticky() {
        let before = state(kani::any());
        let after = state(kani::any());
        let mut m = Monitor::EMPTY;
        let held = kani::any();
        m.report(before, held);
        m.report(after, held);
        assert_eq!(
            m.retiring,
            held && (before == ServiceState::Down || after == ServiceState::Down)
        );
        assert_eq!(
            m.accepting(),
            after == ServiceState::Up && (!held || before != ServiceState::Down)
        );
    }
    #[kani::proof]
    fn attachment_scope() {
        let s = if kani::any() {
            Service::Audio
        } else if kani::any() {
            Service::AdspSensors
        } else {
            Service::SlpiSensors
        };
        assert!(!s.allows_attachment(Domain::Root));
        assert!(!s.allows_attachment(Domain::User));
        assert_eq!(s.allows_attachment(Domain::Sensors), s != Service::Audio);
    }
}
