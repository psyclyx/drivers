//! Completion transfers. Validate all returned records against host
//! state before changing any ownership. Linux reference is put_args.
use crate::{
    Buffers, Completion, Error, Fault, Lease, Mapping, Mode, Pages, Phase, Region, Result, Slot,
    Ticket, Value,
    error::STATE,
    job::{Job, Work},
};
use fastrpc::{Layout, RELEASES};
use hw::{Barrier, DmaBuffer, Fence};
const RELEASE: Error = Error::Device(Fault::Release);
const ALIAS: Error = Error::Device(Fault::Alias);
pub(crate) fn release_list<D: DmaBuffer>(
    slot: &Slot<'_, D>,
    regions: &[Region<D>],
    layout: Layout,
) -> Result<[Option<usize>; RELEASES]> {
    let mut list = [None; RELEASES];
    for i in 0..RELEASES {
        let fd = slot.data.read_u64_le(layout.releases() + i * 8);
        if fd == 0 {
            break;
        }
        let descriptor = i32::try_from(fd).map_err(|_| RELEASE)?;
        let index = regions
            .iter()
            .position(|m| m.owner == slot.owner && m.fd == Some(descriptor) && m.retained)
            .ok_or(RELEASE)?;
        if list[..i].contains(&Some(index)) {
            return Err(RELEASE);
        }
        list[i] = Some(index);
    }
    Ok(list)
}
pub(crate) const fn range(mapping: Mapping) -> bool {
    !matches!(
        mapping,
        Mapping::Memory {
            mode: Mode::Deferred | Mode::Descriptor,
            ..
        }
    )
}
pub(crate) fn check_alias<D: DmaBuffer>(
    regions: &[Region<D>],
    index: usize,
    mapping: Mapping,
    alias: u64,
) -> Result<()> {
    if !range(mapping) {
        return Ok(());
    }
    if alias == 0 {
        return Err(ALIAS);
    }
    let region = &regions[index];
    let end = alias.checked_add(region.bytes()).ok_or(ALIAS)?;
    for m in regions.iter().filter(|m| m.owner == region.owner) {
        if let Lease::Mapped {
            mapping: other,
            alias: start,
        } = m.lease
            && range(other)
        {
            let limit = start.checked_add(m.bytes()).ok_or(ALIAS)?;
            if alias < limit && start < end {
                return Err(ALIAS);
            }
        }
    }
    Ok(())
}
fn value<D: DmaBuffer>(slot: &Slot<'_, D>, regions: &[Region<D>], job: &Job) -> Result<Value> {
    let scalars = job.layout.scalars();
    Ok(match job.work {
        Work::Invoke | Work::CpuInfo => Value::Done,
        Work::Capabilities(n) => Value::Capabilities(n),
        Work::Open(domain, _) => Value::Attached(domain),
        Work::Release => Value::Released,
        Work::Map(i, mapping) => {
            let alias = slot.data.read_u64_le(slot.inline(scalars, 8)?);
            check_alias(regions, i, mapping, alias)?;
            Value::Mapped(alias)
        }
        Work::Unmap(..) => Value::Unmapped,
        Work::ReleaseHeap(_) => Value::Heap(slot.data.read_u8(slot.inline(scalars, 1)?)),
    })
}
impl<D: DmaBuffer> Buffers<'_, '_, D> {
    fn apply(&mut self, owner: usize, work: Work, value: Value) {
        match work {
            Work::Open(domain, heap) => {
                self.sessions[owner].domain = Some(domain);
                if let Some((i, persistent)) = heap {
                    self.regions[i].lease = if persistent {
                        Lease::Persistent
                    } else {
                        Lease::Process
                    };
                }
            }
            Work::Release => {
                self.sessions[owner].domain = None;
                for memory in self.regions.iter_mut().filter(|m| m.owner == owner) {
                    if memory.retained || memory.lease == Lease::Process {
                        memory.acquire();
                        memory.lease = Lease::Free;
                        memory.retained = false;
                    }
                }
            }
            Work::Map(i, mapping) => {
                if let Value::Mapped(alias) = value {
                    self.regions[i].lease = Lease::Mapped { mapping, alias };
                }
            }
            Work::Unmap(i, mapping) => {
                self.regions[i].lease = if matches!(
                    mapping,
                    Mapping::Legacy(Pages::Heap) | Mapping::Compat(Pages::Heap)
                ) {
                    Lease::Protected
                } else {
                    Lease::Free
                };
            }
            Work::ReleaseHeap(i) => self.regions[i].lease = Lease::Free,
            Work::Invoke | Work::Capabilities(_) | Work::CpuInfo => (),
        }
    }
    pub(crate) fn complete(
        &mut self,
        h: &(impl Barrier + ?Sized),
        ticket: Ticket,
        status: i32,
    ) -> Result<Completion> {
        let slot = &self.slots[ticket.index];
        let job = slot
            .job
            .as_ref()
            .filter(|j| j.ticket == ticket && j.waiting())
            .ok_or(STATE)?;
        slot.data.sync_for_cpu(0, job.extent);
        h.fence(Fence::DmaRead);
        slot.verify(job.layout)?;
        let releases = release_list(slot, self.regions, job.layout)?;
        let value = if status == 0 {
            Some(value(slot, self.regions, job)?)
        } else {
            None
        };
        let owner = slot.owner;
        let work = job.work;
        for index in releases.into_iter().flatten() {
            let m = &mut self.regions[index];
            m.retained = false;
            if m.claim != Some(ticket) {
                m.acquire();
            }
        }
        if let Some(v) = value {
            self.apply(owner, work, v);
        }
        for m in self.regions.iter_mut().filter(|m| m.claim == Some(ticket)) {
            if !m.retained && matches!(m.lease, Lease::Free | Lease::Mapped { .. }) {
                m.acquire();
            }
        }
        h.fence(Fence::DmaRead);
        let completion = Completion {
            ticket,
            status,
            value,
        };
        let job = self.slots[ticket.index].job.as_mut().ok_or(STATE)?;
        job.phase = Phase::Complete;
        job.complete = Some(completion);
        Ok(completion)
    }
}
