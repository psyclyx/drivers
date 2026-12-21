//! linux: batched_hyp_assign, hyp_assign_table, page_accessible.
//! A transfer changes a prefix of the section table. An interrupted
//! transfer can move that boundary forward or explicitly undo it.
use crate::{
    Batch, Config, Result,
    error::{self, SCRATCH, STATE},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, lifecycle::enter};
use scm::{
    Scm,
    memory::{self, Grant, HLOS, Region},
};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Original grants supplied by the caller.
    Attached,
    /// Applying a new VM list to the remaining sections.
    Assigning,
    /// Restoring the previous list on a committed prefix.
    Returning,
    /// Monitor call in progress or its result unknown.
    Pending,
    /// Whole physical list has the requested permissions.
    Running,
    /// Original grants restored on all sections.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Assigning => Handoff,
        Returning => Handoff,
        Pending => Handoff,
        Running => Running,
        Stopped => Stopped,
    }
}
/// Whole-batch result confirmed by an authoritative platform service.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// The assignment took effect for every section.
    Applied,
    /// No section in the batch changed owners or permissions.
    Unchanged,
}

#[derive(Clone, Copy)]
struct Transfer<'a> {
    target: &'a [Grant],
    prefix: usize,
    origin: State,
    finish: State,
}
/// A disjoint set of physical sections under a common VM policy.
/// No payload access passes through this driver.
#[must_use]
pub struct Controller<'a, D> {
    cfg: Config,
    scratch: D,
    regions: &'a [Region],
    initial: &'a [Grant],
    current: &'a [Grant],
    state: State,
    transfer: Option<Transfer<'a>>,
    pending: Option<Batch>,
}
impl<'a, D: DmaBuffer> Controller<'a, D> {
    /// Validate a pinned physical scatter list, its actual initial grants
    /// and a disjoint scratch mapping. No I/O is performed.
    pub fn new(
        scratch: D,
        regions: &'a [Region],
        initial: &'a [Grant],
        cfg: Config,
    ) -> Result<Self> {
        cfg.validate(regions)?;
        memory::owner_mask(initial).map_err(error::from_scm)?;
        let storage = Region {
            base: scratch.bus_addr().0,
            size: scratch.len() as u64,
        };
        if storage.end().is_none()
            || !scratch.bus_addr().is_aligned(64)
            || regions.iter().any(|r| storage.intersects(*r))
        {
            return Err(SCRATCH);
        }
        Ok(Self {
            cfg,
            scratch,
            regions,
            initial,
            current: initial,
            state: State::Attached,
            transfer: None,
            pending: None,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Active policy and limits.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Original section list.
    pub const fn regions(&self) -> &'a [Region] {
        self.regions
    }
    /// Current monitor call or a batch whose ownership is uncertain.
    pub const fn pending(&self) -> Option<Batch> {
        self.pending
    }
    /// Number of sections known to have the new grants during a
    /// transfer. A pending batch itself is excluded.
    pub fn confirmed_prefix(&self) -> Option<usize> {
        self.transfer
            .map(|t| self.pending.map_or(t.prefix, |b| b.start))
    }
    /// Last confirmed grants, or `None` for an invalid or unresolved index.
    pub fn grants(&self, index: usize) -> Option<&'a [Grant]> {
        if index >= self.regions.len()
            || self
                .pending
                .is_some_and(|b| index >= b.start && index < b.end)
        {
            return None;
        }
        if let Some(t) = self.transfer
            && index < t.prefix
        {
            return Some(t.target);
        }
        Some(self.current)
    }
    /// Host permissions at a physical byte address. Unknown or absent
    /// grants return zero. DMA quiescence is still a caller obligation.
    pub fn host_permissions(&self, address: u64) -> u8 {
        self.regions
            .iter()
            .position(|r| address >= r.base && address - r.base < r.size)
            .and_then(|i| self.grants(i))
            .and_then(|list| list.iter().find(|g| g.vmid == HLOS))
            .map_or(0, |g| g.permissions)
    }
    /// Whether the host holds any confirmed permission on the page
    /// containing a physical byte address.
    pub fn page_accessible(&self, address: u64) -> bool {
        self.host_permissions(address) != 0
    }
    fn plan(&mut self, h: &(impl Diag + ?Sized), target: &'a [Grant], finish: State) -> Result<()> {
        if self.transfer.is_some() {
            return Err(STATE);
        }
        memory::owner_mask(target).map_err(error::from_scm)?;
        if target.len() == self.current.len() && target.iter().all(|t| self.current.contains(t)) {
            self.current = target;
            enter(h, &mut self.state, finish);
            return Ok(());
        }
        // A grant is not started unless the previous and original lists
        // are both representable using the same descriptor allocation.
        self.cfg
            .scratch(&self.scratch, self.regions, self.current, target)?;
        self.cfg
            .scratch(&self.scratch, self.regions, self.initial, target)?;
        self.transfer = Some(Transfer {
            target,
            prefix: 0,
            origin: self.state,
            finish,
        });
        enter(h, &mut self.state, State::Assigning);
        Ok(())
    }
    /// Preflight the whole transition. On success either the target
    /// is already installed or [`Self::next_batch`] is ready to submit.
    pub fn begin(&mut self, h: &(impl Diag + ?Sized), target: &'a [Grant]) -> Result<()> {
        self.plan(h, target, State::Running)
    }
    /// Pending work if the controller is ready for another monitor call.
    pub fn next_batch(&self) -> Option<Batch> {
        let t = self.transfer?;
        if self.pending.is_some() {
            return None;
        }
        self.cfg
            .batch(self.regions, t.prefix, self.state == State::Returning)
    }
    fn advance(&mut self, h: &(impl Diag + ?Sized), outcome: Outcome) -> Result<bool> {
        let b = self.pending.ok_or(STATE)?;
        let mut t = self.transfer.ok_or(STATE)?;
        if outcome == Outcome::Applied {
            t.prefix = if b.reverse { b.start } else { b.end };
        }
        self.pending = None;
        let done = if b.reverse {
            t.prefix == 0
        } else {
            t.prefix == self.regions.len()
        };
        if done {
            self.transfer = None;
            if b.reverse {
                enter(h, &mut self.state, t.origin);
            } else {
                self.current = t.target;
                enter(h, &mut self.state, t.finish);
            }
        } else {
            self.transfer = Some(t);
            enter(
                h,
                &mut self.state,
                if b.reverse {
                    State::Returning
                } else {
                    State::Assigning
                },
            );
        }
        Ok(done)
    }
    /// Record a verified result after transport loss, cancellation or
    /// firmware error. If the platform cannot attest the entire batch,
    /// leave it quarantined. Return true when the transfer is complete.
    pub fn resolve(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        outcome: Outcome,
    ) -> Result<bool> {
        if self.pending.is_none() {
            return Err(STATE);
        }
        h.fence(Fence::Full);
        self.advance(h, outcome)
    }
    /// Submit a single batch and return true once the transition is
    /// complete. Errors after submission deliberately leave `pending()`
    /// set, as even a nonzero firmware status may denote partial changes.
    pub async fn step(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<bool> {
        let b = self.next_batch().ok_or(STATE)?;
        let t = self.transfer.ok_or(STATE)?;
        let (from, to) = if b.reverse {
            (t.target, self.current)
        } else {
            (self.current, t.target)
        };
        let mut owners = memory::owner_mask(from).map_err(error::from_scm)?;
        self.pending = Some(b);
        enter(h, &mut self.state, State::Pending);
        memory::assign(
            s,
            h,
            &mut self.scratch,
            &self.regions[b.start..b.end],
            &mut owners,
            to,
        )
        .await
        .map_err(error::from_scm)?;
        self.advance(h, Outcome::Applied)
    }
    /// Continue a prepared or interrupted operation after resolving any
    /// ambiguous call. Each successful step consumes at least one section.
    pub async fn resume(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        while self.transfer.is_some() {
            self.step(s, h).await?;
        }
        Ok(())
    }
    /// Assign the entire list to a new authorized set of VM permissions.
    pub async fn assign(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        target: &'a [Grant],
    ) -> Result<()> {
        self.begin(h, target)?;
        self.resume(s, h).await
    }
    /// Undo a partial transfer by returning the acknowledged prefix to
    /// its previous owners. An unresolved batch blocks rollback.
    pub async fn rollback(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        let t = self.transfer.ok_or(STATE)?;
        if self.pending.is_some() {
            return Err(STATE);
        }
        if t.prefix == 0 {
            self.transfer = None;
            enter(h, &mut self.state, t.origin);
            return Ok(());
        }
        enter(h, &mut self.state, State::Returning);
        self.resume(s, h).await
    }
    /// Restore the original grant list from a stable state.
    pub async fn stop(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        self.plan(h, self.initial, State::Stopped)?;
        self.resume(s, h).await
    }
    /// Reconcile after the platform has independently restored and
    /// verified every original grant and drained all monitor requests.
    pub fn after_restore(&mut self, h: &(impl Barrier + Diag + ?Sized)) {
        h.fence(Fence::Full);
        self.pending = None;
        self.transfer = None;
        self.current = self.initial;
        enter(h, &mut self.state, State::Stopped);
    }
    /// Recover descriptor memory after stopping the controller or before
    /// first use. Retain it while a continuation can still reference it.
    pub fn into_buffers(self) -> D {
        self.scratch
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    use crate::Vm;
    #[kani::proof]
    fn no_permissions_inside_uncertain_batch() {
        let cfg = Config::LINUX;
        let host = &[cfg.grant(Vm::Host)];
        let remote = &[cfg.grant(Vm::Modem)];
        let regions = &[Region {
            base: 0,
            size: 4096,
        }; 8];
        let start = kani::any::<u8>() as usize;
        let end = kani::any::<u8>() as usize;
        let i = kani::any::<u8>() as usize;
        let reverse: bool = kani::any();
        kani::assume(start < end && end <= regions.len());
        let transfer = Transfer {
            target: remote,
            prefix: if reverse { end } else { start },
            origin: State::Attached,
            finish: State::Running,
        };
        let c = Controller {
            cfg,
            scratch: hw::dma::HostDma::new([0; 1], hw::BusAddr(0)),
            regions,
            initial: host,
            current: host,
            state: State::Pending,
            transfer: Some(transfer),
            pending: Some(Batch {
                start,
                end,
                bytes: ((end - start) * 4096) as u64,
                reverse,
            }),
        };
        if i < start {
            assert_eq!(c.grants(i).unwrap()[0].vmid, Vm::Modem as u8);
        } else if i < end || i >= regions.len() {
            assert!(c.grants(i).is_none());
        } else {
            assert_eq!(c.grants(i).unwrap()[0].vmid, HLOS);
        }
    }
}
