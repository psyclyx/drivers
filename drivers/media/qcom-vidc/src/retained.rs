//! In VP9 split-output mode a decoder can hold reference pictures
//! across an output port reconfiguration. See Linux
//! `msm_comm_release_dpb_only_buffers` and `handle_session_flush`.
//! Keep the old IOVAs and cache lines isolated until their own FBDs.
use crate::{Fault, Group, Invalid, Memory, Result};
use hw::Segment;
use vidc_hfi::{FillDone, Flags, Region, Status};
use video::{Arena, Cursor, Span};

struct Hold {
    data: Group,
    extra: Group,
    leased: u64,
}

/// Bounded backlog of prior DPB pools. Each pool pins the entire
/// interval from the first DPB to the end of its metadata.
#[derive(Default)]
pub(crate) struct Retired([Option<Hold>; 8]);

pub(crate) fn validate(
    data: Group,
    extra: Group,
    mask: u64,
    done: FillDone,
    status: Status,
) -> Result<usize> {
    let i = data.index(done.address.data).ok_or(Fault::Lease)?;
    let x = extra.region(i).unwrap_or_default();
    if mask & (1 << i) == 0
        || !Span::new(done.offset, done.filled).fits(done.capacity)
        || done.capacity > data.bytes
        || done.tag != 0
        || !status.ok()
        || done.address.extra != 0 && done.address.extra != x.addr
        || done.flags.contains(Flags::EXTRA) && done.address.extra == 0
    {
        return Err(Fault::Lease.into());
    }
    Ok(i)
}
impl Retired {
    pub(crate) fn count(&self) -> u32 {
        self.0.iter().flatten().map(|s| s.leased.count_ones()).sum()
    }
    pub(crate) fn keep(&mut self, plan: &Memory, leased: u64) -> Result<()> {
        let data = plan.dpb;
        let extra = plan.dpb_extra;
        let slot = self
            .0
            .iter_mut()
            .find(|s| s.is_none())
            .ok_or(Invalid::Capacity)?;
        *slot = Some(Hold {
            data,
            extra,
            leased,
        });
        Ok(())
    }
    pub(crate) fn complete(
        &mut self,
        done: FillDone,
        status: Status,
    ) -> Result<Option<[Region; 2]>> {
        for slot in &mut self.0 {
            let Some(h) = slot else { continue };
            if h.data.index(done.address.data).is_none() {
                continue;
            }
            let i = validate(h.data, h.extra, h.leased, done, status)?;
            let areas = [
                h.data.region(i).ok_or(Fault::Lease)?,
                h.extra.region(i).unwrap_or_default(),
            ];
            h.leased &= !(1 << i);
            if h.leased == 0 {
                *slot = None;
            }
            return Ok(Some(areas));
        }
        Ok(None)
    }
    // A protected picture and its ordinary metadata can be in
    // different arenas. Both spans remain unavailable until firmware
    // returns the last retained picture in the generation.
    fn first(&self, arena: Arena, range: Span) -> Option<Span> {
        self.0
            .iter()
            .flatten()
            .flat_map(|h| [h.data, h.extra])
            .filter_map(|g| g.span(arena))
            .filter(|s| s.overlaps(range))
            .min_by_key(|s| s.offset)
    }
    pub(crate) fn available(
        &self,
        arena: Arena,
        mut start: u32,
        end: u32,
        mut visit: impl FnMut(usize, usize),
    ) {
        while start < end {
            if let Some(h) = self.first(arena, Span::new(start, end - start)) {
                if h.offset > start {
                    visit(start as usize, (h.offset - start) as usize);
                }
                start = h.offset + h.len;
            } else {
                visit(start as usize, (end - start) as usize);
                break;
            }
        }
    }
}

/// Plan around holes that can remain active after a flush.
pub(crate) struct Partition<'a> {
    cursor: Cursor,
    arena: Arena,
    held: Option<&'a Retired>,
}
impl<'a> Partition<'a> {
    pub(crate) fn new(arena: Arena, held: Option<&'a Retired>) -> Self {
        Self {
            cursor: arena.cursor(),
            arena,
            held,
        }
    }
    pub(crate) const fn used(&self) -> u32 {
        self.cursor.used()
    }
    pub(crate) fn take(&mut self, n: u32, alignment: u32) -> video::Result<Segment> {
        let (next, seg) = reserve(self.cursor, self.arena.base(), n, alignment, |range| {
            self.held.and_then(|set| set.first(self.arena, range))
        })?;
        self.cursor = next;
        Ok(seg)
    }
}
/// Return the first free aligned segment. Every reported conflict must
/// intersect the probe and lie within its arena, guaranteeing progress.
pub(crate) fn reserve(
    mut next: Cursor,
    base: u32,
    n: u32,
    alignment: u32,
    first: impl Fn(Span) -> Option<Span>,
) -> video::Result<(Cursor, Segment)> {
    loop {
        let mut probe = next;
        let seg = probe.take(n, alignment)?;
        let range = Span::new(seg.addr.0 as u32 - base, seg.len);
        if let Some(skip) = first(range) {
            next.take(skip.offset + skip.len - next.used(), 1)?;
        } else {
            return Ok((probe, seg));
        }
    }
}
