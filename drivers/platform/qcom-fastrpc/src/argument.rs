//! Caller-owned private records and the separate firmware-visible workspace.
//!
//! linux: get_args, put_args, fastrpc_get_meta_size. Copied arguments
//! are independent. Use registered subranges to express overlap.
use crate::{
    Lease, Phase, Region, Result, Session, Ticket,
    error::{ARG, BUSY, FD, MEMORY, METADATA, RANGE, SPACE, STATE, command},
    job::Job,
    memory::mapping,
    request::{Prepared, Transfer},
};
use fastrpc::{
    ALIGN, Argument, Context, Descriptor, Invocation, Layout, Page, Protocol, Scalars, Space,
};
use hw::{Barrier, DmaBuffer, DmaBytes, Fence};
#[derive(Clone, Copy, Debug)]
pub(crate) enum Location {
    Empty,
    Inline(usize),
    Shared(usize, usize),
}
/// Private, host-only record. Allocate one per argument supported by
/// a slot. Firmware never supplies an output offset or copy length.
#[derive(Clone, Copy, Debug)]
pub struct Record {
    pub(crate) descriptor: Option<Descriptor>,
    pub(crate) location: Location,
}
impl Record {
    /// Empty storage element.
    pub const EMPTY: Self = Self {
        descriptor: None,
        location: Location::Empty,
    };
    pub(crate) fn inline(
        layout: Layout,
        index: usize,
        arena: Page,
        alias: u64,
        cursor: &mut usize,
        size: usize,
    ) -> Result<Self> {
        let (arg, page, location) = if size == 0 {
            (Argument::EMPTY, None, Location::Empty)
        } else {
            let start = cursor.checked_next_multiple_of(ALIGN).ok_or(SPACE)?;
            let end = start
                .checked_add(size)
                .filter(|end| *end as u64 <= arena.size())
                .ok_or(SPACE)?;
            let (arg, page) =
                Argument::buffer(arena, alias, start as u64, size as u64).map_err(command)?;
            *cursor = end;
            (arg, Some(page), Location::Inline(start))
        };
        let descriptor = layout.descriptor(index, arg, page).map_err(command)?;
        Ok(Self {
            descriptor: Some(descriptor),
            location,
        })
    }
    pub(crate) fn shared<D: DmaBuffer>(
        layout: Layout,
        index: usize,
        region: &Region<D>,
        span: crate::Span,
        bank: Space,
        handle: bool,
    ) -> Result<Self> {
        if region.busy() || !matches!(region.lease, Lease::Free | Lease::Mapped { .. }) {
            return Err(BUSY);
        }
        let pages = region.page(bank)?;
        let (argument, page) = if handle {
            let offset = u32::try_from(span.offset).map_err(|_| RANGE)?;
            let bytes = u32::try_from(span.bytes).map_err(|_| RANGE)?;
            (
                Argument::Handle {
                    fd: region.fd.ok_or(FD)?,
                    offset,
                    bytes,
                },
                pages,
            )
        } else {
            Argument::buffer(pages, region.alias, span.offset as u64, span.bytes as u64)
                .map_err(command)?
        };
        let descriptor = layout
            .descriptor(index, argument, Some(page))
            .map_err(command)?;
        Ok(Self {
            descriptor: Some(descriptor),
            location: Location::Shared(span.region, span.offset),
        })
    }
    pub(crate) fn size(self) -> usize {
        self.descriptor.map_or(0, |d| d.argument().size() as usize)
    }
}
/// One pinned metadata and inline-data allocation plus private scratch.
/// A slot belongs to one registered session for the whole channel lifetime.
#[must_use]
pub struct Slot<'a, D> {
    pub(crate) owner: usize,
    pub(crate) data: D,
    pub(crate) job: Option<Job>,
    pub(crate) records: &'a mut [Record],
}
/// Local construction parameters. No descriptor or claim is live until
/// all bounds and transfer-class checks have succeeded.
pub(crate) struct Plan<'a, D> {
    pub(crate) protocol: Protocol,
    pub(crate) session: &'a Session,
    pub(crate) thread: u32,
    pub(crate) regions: &'a [Region<D>],
    pub(crate) ticket: Ticket,
    pub(crate) polling: bool,
}
impl<'a, D: DmaBuffer> Slot<'a, D> {
    /// Associate the workspace with a host session index.
    pub fn new(owner: usize, data: D, records: &'a mut [Record]) -> Self {
        records.fill(Record::EMPTY);
        Self {
            owner,
            data,
            job: None,
            records,
        }
    }
    /// Pending ticket and phase when occupied.
    pub fn state(&self) -> Option<(Ticket, Phase)> {
        self.job.map(|job| (job.ticket, job.phase))
    }
    /// Return both the shared allocation and private records while idle.
    // Failed recovery returns the complete owner, including its DMA loans.
    #[allow(clippy::result_large_err)]
    pub fn into_buffers(self) -> core::result::Result<(D, &'a mut [Record]), Self> {
        if self.job.is_some() {
            Err(self)
        } else {
            Ok((self.data, self.records))
        }
    }
    fn build(
        &mut self,
        plan: &Plan<'_, D>,
        prepared: &Prepared<'_>,
        layout: Layout,
        arena: Page,
    ) -> Result<usize> {
        let count = layout.scalars().count();
        let records = self.records.get_mut(..count).ok_or(SPACE)?;
        let mut used = layout.metadata();
        if used > self.data.len() {
            return Err(SPACE);
        }
        let alias = self.data.bus_addr().0;
        for (i, record) in records.iter_mut().enumerate() {
            let transfer = prepared.transfer(i)?;
            *record = match transfer {
                Transfer::Copy(b) => Record::inline(layout, i, arena, alias, &mut used, b.len())?,
                Transfer::Output(n) => Record::inline(layout, i, arena, alias, &mut used, n)?,
                Transfer::Shared(span) | Transfer::Handle(span) => {
                    let region = plan
                        .regions
                        .get(span.region)
                        .filter(|m| m.owner == self.owner)
                        .ok_or(MEMORY)?;
                    Record::shared(
                        layout,
                        i,
                        region,
                        span,
                        plan.session.identity.space,
                        matches!(transfer, Transfer::Handle(_)),
                    )?
                }
            };
        }
        Ok(used)
    }
    fn write(&mut self, layout: Layout, prepared: &Prepared<'_>, extent: usize) -> Result<()> {
        self.data.zero(0, extent);
        for (i, record) in self.records[..layout.scalars().count()].iter().enumerate() {
            let descriptor = record.descriptor.ok_or(ARG)?;
            let pos = descriptor.offsets(layout).map_err(command)?;
            self.data
                .write_bytes(pos.argument, &descriptor.argument().bytes());
            self.data.write_bytes(pos.list, &descriptor.list());
            self.data.write_bytes(pos.page, &descriptor.page_bytes());
            if let Location::Inline(start) = record.location
                && let Transfer::Copy(bytes) = prepared.transfer(i)?
            {
                self.data.write_bytes(start, bytes);
            }
        }
        Ok(())
    }
    pub(crate) fn prepare(&mut self, plan: &Plan<'_, D>, prepared: &Prepared<'_>) -> Result<Job> {
        let arena = mapping(&self.data, plan.session.identity.space)?;
        let layout = Layout::new(plan.protocol, prepared.scalars);
        let used = self.build(plan, prepared, layout, arena)?;
        let extent = arena.span(0, used as u64).map_err(command)?.size() as usize;
        let message = Invocation {
            client: prepared.client,
            thread: plan.thread,
            context: plan.ticket.context,
            handle: prepared.handle,
            scalars: prepared.scalars,
            payload: layout.advertised(arena, used).map_err(command)?,
        };
        message.validate(plan.protocol).map_err(command)?;
        self.write(layout, prepared, extent)?;
        Ok(Job {
            ticket: plan.ticket,
            message,
            layout,
            work: prepared.work,
            extent,
            phase: Phase::Queued,
            early: 0,
            wake: None,
            complete: None,
            poll: plan.polling,
        })
    }
    pub(crate) fn claim(&mut self, regions: &mut [Region<D>], job: Job) {
        if let Some(i) = job.work.region() {
            regions[i].claim = Some(job.ticket);
        }
        for record in &self.records[..job.layout.scalars().count()] {
            if let Location::Shared(i, _) = record.location {
                regions[i].claim = Some(job.ticket);
            }
        }
        self.job = Some(job);
    }
    pub(crate) fn publish(&self, h: &(impl Barrier + ?Sized), regions: &[Region<D>], job: &Job) {
        if !matches!(
            job.work,
            crate::job::Work::Unmap(..) | crate::job::Work::ReleaseHeap(_)
        ) {
            for region in regions.iter().filter(|m| m.claim == Some(job.ticket)) {
                region.publish();
            }
        }
        self.data.sync_for_device(0, job.extent);
        h.fence(Fence::DmaWrite);
    }
    // The endpoint declined the packet. Return synchronized buffers
    // to host ownership, so the queued call can be cancelled or retried.
    pub(crate) fn withdraw(&self, h: &(impl Barrier + ?Sized), regions: &[Region<D>], job: &Job) {
        if !matches!(
            job.work,
            crate::job::Work::Unmap(..) | crate::job::Work::ReleaseHeap(_)
        ) {
            for region in regions.iter().filter(|m| m.claim == Some(job.ticket)) {
                region.acquire();
            }
        }
        self.data.sync_for_cpu(0, job.extent);
        h.fence(Fence::DmaRead);
    }
    pub(crate) fn published(&mut self, regions: &mut [Region<D>]) -> Result<()> {
        let job = self.job.as_mut().ok_or(STATE)?;
        job.phase = Phase::Sent;
        let s = job.layout.scalars();
        for record in &self.records[s.buffers()..s.count()] {
            if let Location::Shared(i, _) = record.location {
                regions[i].retained = true;
            }
        }
        Ok(())
    }
    pub(crate) fn marker(&self, h: &(impl Barrier + ?Sized), offset: usize) -> u32 {
        self.data.sync_for_cpu(offset, 4);
        h.fence(Fence::DmaRead);
        self.data.read_u32_le(offset)
    }
    pub(crate) fn verify(&self, layout: Layout) -> Result<()> {
        let metadata = DmaBytes(&self.data);
        for (i, record) in self.records[..layout.scalars().count()].iter().enumerate() {
            let observed = layout.read(&metadata, i).map_err(|_| METADATA)?;
            if record.descriptor != Some(observed) {
                return Err(METADATA);
            }
        }
        Ok(())
    }
    pub(crate) fn output(&self, scalars: Scalars, index: usize) -> Result<Record> {
        if index >= scalars.get(Scalars::OUTPUTS) as usize {
            return Err(ARG);
        }
        self.records
            .get(scalars.get(Scalars::INPUTS) as usize + index)
            .copied()
            .ok_or(ARG)
    }
    pub(crate) fn inline(&self, scalars: Scalars, size: usize) -> Result<usize> {
        let record = self.output(scalars, 0)?;
        match record.location {
            Location::Inline(offset) if record.size() == size => Ok(offset),
            _ => Err(METADATA),
        }
    }
    pub(crate) fn clear(&mut self) {
        if let Some(job) = self.job.take() {
            self.records[..job.layout.scalars().count()].fill(Record::EMPTY);
        }
    }
    pub(crate) fn release(&mut self) {
        if let Some(job) = self.job {
            self.data.sync_for_cpu(0, job.extent);
        }
        self.clear();
    }
    pub(crate) fn expected(&self, context: Context) -> Option<&Job> {
        self.job
            .as_ref()
            .filter(|j| j.waiting() && j.ticket.context.matches(context))
    }
}
