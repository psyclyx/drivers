//! Dynamic firmware buffer requirements, reservations and registrations.
//!
//! AR50 Lite asks the firmware for internal sizes. The private arena
//! places persistent groups first so a decoder can replace scratch and
//! display surfaces without disturbing long-lived state. Linux references
//! are `msm_comm_try_get_buff_req`, `msm_comm_set_scratch_buffers` and
//! `msm_comm_queue_dpb_only_buffers` in `msm_vidc_common.c`.
use crate::retained::{Partition, Retired};
use crate::{Class, Fault, Invalid, Result, Setup, Unsupported, Work, Workspace, transport::Batch};
use hw::{Barrier, DmaBuffer};
use vidc_hfi::{
    Address, Buffer, Command, Frame, Region, Registration, Requirement, Requirements, property,
};
use video::{Arena, Port, Span};

/// Region used for one category of codec-private memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Group {
    /// Firmware category.
    pub kind: Buffer,
    /// Actual payload bytes of each member.
    pub bytes: u32,
    /// Number of members.
    pub count: u8,
    base: u32,
    stride: u32,
}
impl Group {
    pub(crate) const fn empty(kind: Buffer) -> Self {
        Self {
            kind,
            bytes: 0,
            count: 0,
            base: 0,
            stride: 0,
        }
    }
    fn allocate(cursor: &mut Partition<'_>, kind: Buffer, r: Need) -> Result<Self> {
        if r.bytes == 0 || r.count == 0 {
            return Ok(Self::empty(kind));
        }
        let stride = r
            .bytes
            .max(r.region)
            .checked_next_multiple_of(r.alignment)
            .ok_or(Invalid::Workspace)?;
        let total = stride
            .checked_mul(u32::from(r.count))
            .ok_or(Invalid::Workspace)?;
        let segment = cursor
            .take(total, r.alignment)
            .map_err(|_| Invalid::Workspace)?;
        Ok(Self {
            kind,
            bytes: r.bytes,
            count: r.count,
            base: segment.addr.0 as u32,
            stride,
        })
    }
    /// One member's wire address and capacity.
    pub fn region(self, index: usize) -> Option<Region> {
        if index >= usize::from(self.count) {
            return None;
        }
        let addr = self
            .base
            .checked_add(self.stride.checked_mul(index as u32)?)?;
        Some(Region {
            addr,
            len: self.bytes,
        })
    }
    pub(crate) fn span(self, arena: Arena) -> Option<Span> {
        let start = arena.offset(self.base)?;
        let n = self.stride.checked_mul(u32::from(self.count))?;
        let range = Span::new(start, n);
        (n != 0 && range.fits(arena.bytes())).then_some(range)
    }
    pub(crate) fn index(self, addr: u32) -> Option<usize> {
        let delta = addr.checked_sub(self.base)?;
        if self.stride == 0 || !delta.is_multiple_of(self.stride) {
            return None;
        }
        let index = delta / self.stride;
        (index < u32::from(self.count)).then_some(index as usize)
    }
}
/// Client-facing minimum and paired metadata.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PortPlan {
    /// Required capacity in bytes for a single submitted frame.
    pub bytes: u32,
    /// Alignment for the frame IOVA.
    pub alignment: u32,
    /// Negotiated count.
    pub count: u8,
    /// One optional metadata area per queue slot.
    pub metadata: Group,
}
/// One complete validated allocation plan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Memory {
    /// Source requirements.
    pub input: PortPlan,
    /// Client destination requirements.
    pub output: PortPlan,
    /// Primary references for split-output decoding.
    pub dpb: Group,
    /// Reference metadata in split-output mode.
    pub dpb_extra: Group,
    /// Persistent and scratch buffers, in registration order.
    pub internal: [Group; 6],
    /// End of persistent state in the private arena.
    pub persistent: u32,
    /// Ordinary bytes used, including gaps for absolute alignment.
    pub used: u32,
    /// Per-context private bytes used in a secure session.
    pub protected_used: Option<Work<u32>>,
}
#[derive(Clone, Copy)]
struct Need {
    bytes: u32,
    region: u32,
    count: u8,
    alignment: u32,
}
fn find(req: Requirements<'_>, kind: Buffer, contiguous: bool) -> Result<Need> {
    let mut result = Need {
        bytes: 0,
        region: 0,
        count: 0,
        alignment: 4096,
    };
    if let Some(r) = req.entries().find(|r| r.kind == kind) {
        if r.contiguous && !contiguous {
            return Err(Unsupported::Feature.into());
        }
        if r.count() > 64 || r.alignment != 0 && !r.alignment.is_power_of_two() {
            return Err(Fault::Requirements.into());
        }
        result = Need {
            bytes: r.bytes,
            region: r.region,
            count: r.count() as u8,
            alignment: r.alignment.max(4096),
        };
        if kind.internal() && result.count != 0 && result.bytes == 0 {
            return Err(Fault::Requirements.into());
        }
    }
    Ok(result)
}
fn client(plan: Need, minimum: u32, count: u8, metadata: Group) -> Result<PortPlan> {
    if plan.count > count {
        return Err(Invalid::Capacity.into());
    }
    let bytes = minimum.max(plan.bytes).max(plan.region);
    Ok(PortPlan {
        bytes,
        alignment: plan.alignment,
        count,
        metadata,
    })
}
impl Memory {
    /// Compute a plan with up to 64 slots per port. The allocator must
    /// guarantee the requested physical contiguity when `contiguous` is set.
    /// Supply the old plan and the announced DPB minimum during refresh.
    /// Pass a [`Workspace`] with protected windows for a secure stream,
    /// or a single [`Arena`] for an ordinary stream.
    pub fn plan(
        s: Setup,
        arena: impl Into<Workspace>,
        requirements: Requirements<'_>,
        slots: usize,
        contiguous: bool,
        old: Option<&Self>,
        dpb_floor: u32,
    ) -> Result<Self> {
        let empty = Retired::default();
        Self::layout(
            s,
            arena.into(),
            requirements,
            slots,
            contiguous,
            old.map(|m| (m, &empty)),
            dpb_floor,
        )
    }
    pub(crate) fn layout(
        s: Setup,
        workspace: Workspace,
        requirements: Requirements<'_>,
        slots: usize,
        contiguous: bool,
        old: Option<(&Self, &Retired)>,
        dpb_floor: u32,
    ) -> Result<Self> {
        let arena = workspace.private;
        if workspace.protected.is_some() {
            workspace.check()?;
            s.check_protected()?;
        }
        let [input_bytes, output_bytes] = s.capacities()?;
        if arena.base() == 0
            || !(1..=64).contains(&slots)
            || slots < usize::from(s.input_count.max(s.output_count))
        {
            return Err(Invalid::Capacity.into());
        }
        let get = |kind| find(requirements, kind, contiguous);
        let partition = |v| Partition::new(v, old.map(|p| p.1));
        let mut cursor = partition(arena);
        let mut protected = workspace.protected.map(|work| work.map(partition));
        let mut internal = [Group::empty(Buffer::Scratch); 6];
        let mut persistent = 0;
        for (i, kind) in [
            Buffer::Persist,
            Buffer::Persist1,
            Buffer::Scratch,
            Buffer::Scratch1,
            Buffer::Scratch2,
            Buffer::Recon,
        ]
        .into_iter()
        .enumerate()
        {
            let mut need = get(kind)?;
            // The firmware keeps the persistent buffers it has, whatever it
            // now says about their size. linux: msm_vidc_common.c
            // reuse_internal_buffers.
            if let Some((previous, _)) = old
                && i < 2
                && previous.internal[i].count != 0
            {
                let group = previous.internal[i];
                need.bytes = group.bytes;
                need.region = group.stride;
                need.count = group.count;
            }
            if need.count == 0 {
                internal[i] = Group::empty(kind);
            } else {
                let target = if let Some(work) = &mut protected {
                    let class =
                        Class::for_buffer(kind, s.mode().decoding())?.ok_or(Fault::Requirements)?;
                    work.get_mut(class)
                } else {
                    &mut cursor
                };
                internal[i] = Group::allocate(target, kind, need)?;
            }
            if i == 1 {
                persistent = cursor.used();
            }
        }
        if old.is_some_and(|(previous, _)| {
            previous.protected_used.is_some() != protected.is_some()
                || previous.internal[..2] != internal[..2]
                || previous.persistent != persistent
        }) {
            // Continuing with relocated persistent state would corrupt references.
            return Err(Unsupported::Feature.into());
        }
        let mut dpb = Group::empty(Buffer::Output);
        let mut dpb_extra = Group::empty(Buffer::ExtraOutput);
        let mut out = get(s.output())?;
        if dpb_floor > 50 {
            return Err(Fault::Requirements.into());
        }
        if s.secondary() {
            let mut need = get(Buffer::Output)?;
            need.bytes = need
                .bytes
                .max(s.pixel.reference().surface(s.size, false)?.allocation);
            need.count = need.count.max(dpb_floor as u8).max(s.minimum_counts()[1]);
            if need.count > 50 {
                return Err(Fault::Requirements.into());
            }
            let images = protected
                .as_mut()
                .map_or(&mut cursor, |work| &mut work.pixel);
            dpb = Group::allocate(images, Buffer::Output, need)?;
            let mut extra = get(Buffer::ExtraOutput)?;
            if extra.count > need.count {
                return Err(Fault::Requirements.into());
            }
            extra.count = need.count;
            extra.bytes = s.extra_size(Port::Output, extra.bytes);
            dpb_extra = Group::allocate(&mut cursor, Buffer::ExtraOutput, extra)?;
        } else if s.mode().decoding() {
            out.count = out.count.max(dpb_floor as u8);
        }
        let metadata = |cursor: &mut Partition<'_>, kind: Buffer, port: Port| -> Result<Group> {
            let mut need = get(kind)?;
            if need.count as usize > slots {
                return Err(Invalid::Capacity.into());
            }
            need.bytes = s.extra_size(port, need.bytes);
            need.count = slots as u8;
            Group::allocate(cursor, kind, need)
        };
        // Secure encoder inputs have one plane, even if the common
        // requirements table advertises optional source metadata.
        let meta_in = if s.mode().decoding() || protected.is_some() {
            Group::empty(Buffer::ExtraInput)
        } else {
            metadata(&mut cursor, Buffer::ExtraInput, Port::Input)?
        };
        let kind = if s.secondary() {
            Buffer::ExtraOutput2
        } else {
            Buffer::ExtraOutput
        };
        let meta_out = metadata(&mut cursor, kind, Port::Output)?;
        // Packets are not flushed for a new size, and the firmware only ever
        // reads as many places as there are buffers. The client has to go on
        // with those. linux: msm_vidc.c changes only the capture side.
        let input = match old {
            Some((previous, _)) => PortPlan {
                metadata: meta_in,
                ..previous.input
            },
            None => client(get(Buffer::Input)?, input_bytes, s.input_count, meta_in)?,
        };
        let output = client(out, output_bytes, s.output_count, meta_out)?;
        Ok(Self {
            input,
            output,
            internal,
            dpb,
            dpb_extra,
            persistent,
            used: cursor.used(),
            protected_used: protected.map(|work| work.map(|p| p.used())),
        })
    }
    /// Requirements for one client queue.
    pub const fn port(&self, p: Port) -> PortPlan {
        match p {
            Port::Input => self.input,
            Port::Output => self.output,
        }
    }

    pub(crate) fn registrations(
        &self,
        keep_persistent: bool,
    ) -> impl Iterator<Item = (Buffer, Region)> + '_ {
        self.internal[if keep_persistent { 2 } else { 0 }..]
            .iter()
            .flat_map(|&g| {
                (0..g.count).filter_map(move |i| g.region(i.into()).map(|r| (g.kind, r)))
            })
    }
    pub(crate) fn buffers<B: Barrier + ?Sized, D: DmaBuffer>(
        &self,
        batch: &mut Batch<'_, D, B>,
        sid: u32,
        refresh: bool,
        release: bool,
    ) -> Result<u16> {
        let mut count = 0u16;
        if !release {
            // The least that a buffer of the client has. linux:
            // msm_vidc.c start_streaming.
            let client = if self.dpb.count != 0 {
                Buffer::Output2
            } else {
                Buffer::Output
            };
            batch.emit(Command::Set {
                sid,
                key: property::PARAM_BUFFER_SIZE_MINIMUM,
                value: &[client as u32, self.output.bytes],
            })?;
        }
        for (kind, r) in self.registrations(refresh) {
            let address = Address {
                data: r.addr,
                extra: 0,
            };
            let registration = Registration {
                kind,
                bytes: r.len,
                extra_bytes: 0,
                addresses: core::slice::from_ref(&address),
            };
            batch.emit(if release {
                Command::Unregister {
                    sid,
                    registration,
                    response: true,
                }
            } else {
                Command::Register { sid, registration }
            })?;
            count += 1;
        }
        if !release && self.dpb.count != 0 {
            batch.emit(Command::Set {
                sid,
                key: property::PARAM_BUFFER_SIZE_MINIMUM,
                value: &[Buffer::Output as u32, self.dpb.bytes],
            })?;
        }
        Ok(count)
    }
    pub(crate) fn references<B: Barrier + ?Sized, D: DmaBuffer>(
        &self,
        batch: &mut Batch<'_, D, B>,
        sid: u32,
        pending: u64,
    ) -> Result<u64> {
        let mut mask = pending;
        for i in 0..usize::from(self.dpb.count) {
            if mask & (1 << i) != 0 {
                continue;
            }
            let data = self.dpb.region(i).ok_or(Invalid::Mapping)?;
            let extra = self.dpb_extra.region(i).unwrap_or_default();
            batch.emit(Command::Fill {
                sid,
                secondary: false,
                frame: Frame {
                    data,
                    extra,
                    ..Frame::default()
                },
            })?;
            mask |= 1 << i;
        }
        Ok(mask)
    }
}

impl Group {
    fn covers(self, r: Requirement) -> bool {
        if r.bytes > self.bytes || r.region > self.stride || r.count() > u32::from(self.count) {
            return false;
        }
        r.alignment == 0
            || self.base.is_multiple_of(r.alignment)
                && (self.count < 2 || self.stride.is_multiple_of(r.alignment))
    }
}
impl PortPlan {
    /// Naturally aligned range for one negotiated queue slot. Reserve the
    /// returned span through the video client. This also works with a
    /// more strictly aligned requirement than the arena's base page.
    pub fn slot(self, arena: Arena, index: u8) -> Result<Span> {
        if index >= self.count || self.bytes == 0 || !self.alignment.is_power_of_two() {
            return Err(Invalid::Mapping.into());
        }
        let skip = arena.base().wrapping_neg() & (self.alignment - 1);
        let stride = self
            .bytes
            .checked_next_multiple_of(self.alignment)
            .ok_or(Invalid::Mapping)?;
        let offset = stride
            .checked_mul(u32::from(index))
            .and_then(|n| n.checked_add(skip))
            .ok_or(Invalid::Mapping)?;
        let span = Span::new(offset, self.bytes);
        if !span.fits(arena.bytes()) {
            return Err(Invalid::Mapping.into());
        }
        Ok(span)
    }
    fn covers(self, r: Requirement) -> bool {
        r.bytes <= self.bytes
            && r.region <= self.bytes
            && r.count() <= u32::from(self.count)
            && r.alignment <= self.alignment
    }
}
impl Memory {
    /// Validate the explicit sequence requirement even when firmware
    /// reports that existing buffers suffice. Secondary decoders supply
    /// both the primary reference and the secondary client queues.
    pub(crate) fn covers(&self, s: Setup, contiguous: bool, r: Requirement) -> bool {
        if r.contiguous && !contiguous || r.alignment != 0 && !r.alignment.is_power_of_two() {
            return false;
        }
        match r.kind {
            Buffer::Input => self.input.covers(r),
            Buffer::Output if s.secondary() => self.dpb.covers(r),
            Buffer::Output | Buffer::Output2 => r.kind == s.output() && self.output.covers(r),
            Buffer::ExtraInput => self.input.metadata.covers(r),
            Buffer::ExtraOutput if s.secondary() => self.dpb_extra.covers(r),
            Buffer::ExtraOutput | Buffer::ExtraOutput2 => {
                r.kind == self.output.metadata.kind && self.output.metadata.covers(r)
            }
            _ => self
                .internal
                .iter()
                .any(|g| g.kind == r.kind && g.covers(r)),
        }
    }
}
