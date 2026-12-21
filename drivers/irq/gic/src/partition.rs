//! Partition a PPI or EPPI by redistributor affinity.
//!
//! Supply the members named by the firmware partition, after resolving
//! CPU identities. In particular, the upper bits of an interrupt's flags
//! need not list every CPU in the partition. Keep the same assignments
//! through CPU hotplug and bind a new local route when a CPU comes online.
//!
//! linux: gic_populate_ppi_partitions, partition_check_cpu,
//! partition_handle_irq and partition_irq_{mask,unmask}.
use crate::{Invalid, Mmio, Range, Redistributor, Result, Trigger, wire::intid::rdist_has};
pub use arm_mpidr::Cpu;
use hw::{Diag, Sleep};

/// One device's share of a private interrupt.
#[derive(Debug)]
pub struct Partition<'a, T> {
    /// GIC routing affinities, after any platform affinity fix-up.
    pub members: &'a [Cpu],
    /// Local trigger for this partition.
    pub trigger: Trigger,
    /// Device or handler identified by the caller.
    pub owner: T,
}

/// A checked assignment of a single hardware interrupt to disjoint CPU sets.
#[derive(Debug)]
pub struct Partitions<'a, T> {
    intid: u32,
    groups: &'a [Partition<'a, T>],
}
impl<'a, T> Partitions<'a, T> {
    /// Validate a translated PPI or EPPI and the complete membership list.
    /// Omitted CPUs have no local route. Reject ambiguous assignments.
    pub fn new(intid: u32, groups: &'a [Partition<'a, T>]) -> Result<Self> {
        if !matches!(Range::of(intid), Some(Range::Ppi | Range::Eppi)) || groups.is_empty() {
            return Err(Invalid::Partition { intid }.into());
        }
        for (i, group) in groups.iter().enumerate() {
            if group.members.is_empty() {
                return Err(Invalid::Partition { intid }.into());
            }
            for (j, cpu) in group.members.iter().enumerate() {
                if group.members[..j].contains(cpu)
                    || groups[..i].iter().any(|g| g.members.contains(cpu))
                {
                    return Err(Invalid::Partition { intid }.into());
                }
            }
        }
        Ok(Self { intid, groups })
    }
    /// Look up a CPU by the packed affinity in GICR_TYPER.
    #[must_use]
    pub fn lookup(&self, affinity: u32) -> Option<&'a Partition<'a, T>> {
        self.groups
            .iter()
            .find(|g| g.members.iter().any(|c| c.packed() == affinity))
    }
    /// Resolve a local interrupt once, off the IRQ path. This only uses
    /// the redistributor's cached identity. For CPUs outside every set,
    /// return `None` and leave the hardware alone.
    pub fn bind<'r, M: Mmio>(&self, rd: &'r Redistributor<M>) -> Result<Option<Local<'r, M, T>>>
    where
        'a: 'r,
    {
        let Some(group) = self.lookup(rd.affinity()) else {
            return Ok(None);
        };
        if !rdist_has(rd.typer(), self.intid) {
            return Err(Invalid::NotHere { intid: self.intid }.into());
        }
        Ok(Some(Local {
            rd,
            intid: self.intid,
            owner: &group.owner,
            trigger: group.trigger,
        }))
    }
}

/// One redistributor's partition. Serialize changes on its owning CPU.
pub struct Local<'a, M: Mmio, T> {
    rd: &'a Redistributor<M>,
    intid: u32,
    trigger: Trigger,
    owner: &'a T,
}
impl<'a, M: Mmio, T> Local<'a, M, T> {
    /// Mask and wait for prior writes, then program and enable this PPI.
    /// An unaccepted trigger leaves the interrupt masked. Retry after
    /// cancellation before allowing the source to signal.
    pub async fn enable<H: Sleep + Diag + ?Sized>(&self, hal: &H, priority: u8) -> Result<()> {
        self.mask(hal).await?;
        let intid = self.intid;
        if !self.rd.set_trigger(intid, self.trigger)? {
            return Err(Invalid::TriggerNotAccepted { intid }.into());
        }
        self.rd.set_priority(intid, priority)?;
        self.rd.enable(intid)
    }
    /// Mask only this CPU's instance and wait for completion.
    pub async fn mask<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        self.rd.mask(hal, self.intid).await
    }
    /// Look up an acknowledged INTID in constant time without I/O. The
    /// caller still acknowledges the source and completes EOI on this PE.
    #[inline]
    #[must_use]
    pub fn dispatch(&self, acknowledged: u32) -> Option<&'a T> {
        (acknowledged == self.intid).then_some(self.owner)
    }
}
