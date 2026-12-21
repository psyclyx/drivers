//! Linux aoc.c aoc_create_dma_buf_heaps / aoc_set_dma_buf_as_ring
//! and ion_physical_heap.c. Allocation alignment is relative to each
//! pool's origin. Only the page-rounded extent is passed to AoC.
use super::{Client, Operation, Phase, STATE};
use crate::{
    Controller, Error, Invalid, Result, Unsupported,
    heap::{Area, Layout, PAGE},
    mapped::{Mapped, Storage},
};
use aoc_command::control::{AAUDIO_CAPTURE, AAUDIO_PLAYBACK, OFFLOAD, OFFLOAD_BYTES, Region};
use hw::{Barrier, DmaBuffer, Mmio, Segment, dma::View};
use ipc::{Cyclic, cyclic::Flow};

const FULL: Error = Error::Invalid(Invalid::Capacity);
const MEMORY: Error = Error::Invalid(Invalid::Memory);
const LENGTH: Error = Error::Invalid(Invalid::Length);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Target {
    Sensor,
    Audio {
        index: u16,
        flow: Flow,
        storage: Storage,
    },
}
/// Acknowledged allocation. Copies identify one grant within one
/// controller boot. They do not keep it alive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Allocation {
    generation: u64,
    target: Target,
    region: Region,
    buffer: Segment,
    offset: usize,
    reserved: u32,
    bytes: u32,
}
impl Allocation {
    /// Generation of the service directory that accepted the grant.
    pub const fn generation(self) -> u64 {
        self.generation
    }
    /// Handle, AoC address and granted size for use by the service.
    pub const fn region(self) -> Region {
        self.region
    }
    /// Host-facing DMA extent. Check the grant with the client and
    /// synchronize external writers before accessing this range.
    pub const fn buffer(self) -> Segment {
        self.buffer
    }
    /// Byte offset from the original carveout base.
    pub const fn offset(self) -> usize {
        self.offset
    }
    /// Bytes reserved in the pool, including alignment padding.
    pub const fn reserved(self) -> u32 {
        self.reserved
    }

    fn end(self) -> u64 {
        self.buffer.addr.0 + u64::from(self.reserved)
    }
}
/// Caller-owned allocation record. One per simultaneous grant.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Slot(pub(super) Option<Allocation>);
impl Slot {
    /// Vacant storage.
    pub const EMPTY: Self = Self(None);
}

fn sizes(bytes: u32, alignment: u32) -> Result<(u32, u32)> {
    if bytes == 0 {
        return Err(LENGTH);
    }
    let size = bytes.checked_next_multiple_of(PAGE).ok_or(LENGTH)?;
    let reserved = size.checked_next_multiple_of(alignment).ok_or(LENGTH)?;
    Ok((size, reserved))
}
/// First fit in a pool. A ring must start at its fixed origin.
fn free(pool: Segment, len: u32, slots: &[Slot], fixed: bool) -> Result<u32> {
    let mut base = pool.addr.0;
    loop {
        let end = base
            .checked_add(u64::from(len))
            .filter(|v| *v <= pool.end())
            .ok_or(FULL)?;
        let collision = slots
            .iter()
            .filter_map(|s| s.0)
            .find(|a| base < a.end() && a.buffer.addr.0 < end);
        match collision {
            None => return u32::try_from(base - pool.addr.0).map_err(|_| MEMORY),
            Some(_) if fixed => return Err(FULL),
            Some(a) => base = a.end(),
        }
    }
}
impl Client<'_> {
    fn plan(&mut self, target: Target, pool: Segment, offset: usize, bytes: u32) -> Result<()> {
        self.idle()?;
        let heaps = self.heaps.ok_or(MEMORY)?;
        let slot = self.slots.iter().position(|s| s.0.is_none()).ok_or(FULL)?;
        let (size, reserved) = sizes(bytes, self.cfg.alignment)?;
        let start = free(pool, reserved, self.slots, target != Target::Sensor)?;
        let offset = offset.checked_add(start as usize).ok_or(MEMORY)?;
        let region = Region {
            base: heaps.address(offset)?,
            size,
            handle: self.handle.checked_add(1).ok_or(FULL)?,
        };
        if !region.valid() || !region.base.is_multiple_of(PAGE) {
            return Err(MEMORY);
        }
        let buffer = Segment::new(pool.addr.offset(u64::from(start)), size);
        let allocation = Allocation {
            generation: self.generation,
            target,
            region,
            buffer,
            offset,
            reserved,
            bytes,
        };
        self.queue(Operation::Grant {
            slot,
            allocation,
            mapped: true,
        })?;
        self.handle = region.handle;
        Ok(())
    }
    /// Reserve the first free sensor-direct extent. The allocation will
    /// become available after the corresponding map acknowledgment.
    pub fn begin_sensor(&mut self, bytes: u32) -> Result<()> {
        let window = self.heaps.ok_or(MEMORY)?.window(Area::Sensor);
        self.plan(Target::Sensor, window.buffer, window.offset, bytes)
    }
    /// Grant a stopped, exclusively owned service ring using its actual
    /// payload geometry. Use the names in [aoc_command::control].
    /// Choose Heap for capture and playback, or Service
    /// for the offload output pool. Do not change its descriptor, map the
    /// same memory elsewhere or run the stream until the map completes.
    pub fn begin_audio<M: Mmio, B: DmaBuffer, H: Barrier + ?Sized>(
        &mut self,
        c: &mut Controller<M, B>,
        h: &H,
        index: u16,
        flow: Flow,
        storage: Storage,
    ) -> Result<()> {
        self.idle()?;
        self.verify(c)?;
        let layout = self.heaps.ok_or(MEMORY)?;
        let name = match (flow, storage) {
            (Flow::Output, Storage::Heap) => AAUDIO_PLAYBACK,
            (Flow::Input, Storage::Heap) => AAUDIO_CAPTURE,
            (Flow::Output, Storage::Service) => OFFLOAD,
            (Flow::Input, Storage::Service) => {
                return Err(Error::Unsupported(Unsupported::Direction));
            }
        };
        if c.service(index)?.name() != name.as_bytes() {
            return Err(Error::Unsupported(Unsupported::Protocol));
        }
        let ring = c.mapped(h, index, flow, storage)?;
        let snap = ring.snapshot()?;
        let pool = match storage {
            Storage::Service if snap.buffer.len > OFFLOAD_BYTES => return Err(LENGTH),
            Storage::Service => snap.buffer,
            Storage::Heap => audio(layout, flow),
        };
        self.plan(
            Target::Audio {
                index,
                flow,
                storage,
            },
            pool,
            ring.offset(),
            snap.buffer.len,
        )
    }
    /// Stop all users, including the sensor or audio producer, before
    /// beginning release. Keep the storage pinned until acknowledgment.
    pub fn begin_unmap(&mut self, allocation: Allocation) -> Result<()> {
        self.idle()?;
        let slot = self.find(allocation)?;
        self.queue(Operation::Grant {
            slot,
            allocation,
            mapped: false,
        })
    }
    fn find(&self, a: Allocation) -> Result<usize> {
        self.slots.iter().position(|s| s.0 == Some(a)).ok_or(STATE)
    }
    fn granted(&self, a: Allocation) -> Result<()> {
        let slot = self.find(a)?;
        if self.phase() == Phase::Uncertain
            || matches!(self.operation(),Some(Operation::Grant{slot:i,..}) if i==slot)
        {
            return Err(STATE);
        }
        Ok(())
    }
    /// Borrow an acknowledged sensor grant. Follow the consuming
    /// protocol's synchronization rules for the lifetime of the view.
    pub fn sensor<'a, M: Mmio, B: DmaBuffer>(
        &self,
        c: &'a mut Controller<M, B>,
        a: Allocation,
    ) -> Result<View<'a, B>> {
        self.verify(c)?;
        self.granted(a)?;
        if a.target != Target::Sensor {
            return Err(STATE);
        }
        let origin = self.heaps.ok_or(MEMORY)?.window(Area::Sensor).offset;
        c.sensor(a.offset - origin, a.region.size as usize)
    }
    /// Reopen the same accepted ring, checking for descriptor movement.
    pub fn ring<'a, M: Mmio, B: DmaBuffer, H: Barrier + ?Sized>(
        &self,
        c: &'a mut Controller<M, B>,
        h: &'a H,
        a: Allocation,
    ) -> Result<Mapped<'a, B, H>> {
        self.verify(c)?;
        self.granted(a)?;
        let Target::Audio {
            index,
            flow,
            storage,
        } = a.target
        else {
            return Err(STATE);
        };
        let ring = c.mapped(h, index, flow, storage)?;
        let snap = ring.snapshot()?;
        if ring.offset() != a.offset
            || snap.buffer.addr != a.buffer.addr
            || snap.buffer.len != a.bytes
        {
            return Err(MEMORY);
        }
        Ok(ring)
    }
}
fn audio(layout: Layout, flow: Flow) -> Segment {
    layout
        .window(match flow {
            Flow::Input => Area::Capture,
            Flow::Output => Area::Playback,
        })
        .buffer
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn checked_allocation_rounding() {
        let bytes: u32 = kani::any();
        let alignment = 16 * 1024;
        if let Ok((size, reserved)) = sizes(bytes, alignment) {
            assert!(bytes != 0 && bytes <= size && size <= reserved);
            assert!(size.is_multiple_of(PAGE));
            assert!(reserved.is_multiple_of(alignment));
            assert!(size - bytes < PAGE && reserved - size < alignment);
        } else {
            assert!(bytes == 0 || bytes > u32::MAX - (alignment - 1));
        }
    }
    #[kani::proof]
    #[kani::unwind(4)]
    fn first_fit_skips_existing_grant() {
        let count: u8 = kani::any();
        let start: u8 = kani::any();
        let extent: u8 = kani::any();
        kani::assume(extent > 0 && count > 0 && start.checked_add(count).is_some());
        let pool = Segment::new(hw::BusAddr(4096), 255);
        let existing = Allocation {
            generation: 1,
            target: Target::Sensor,
            region: Region {
                handle: 1,
                size: u32::from(count),
                base: u32::from(start),
            },
            buffer: Segment::new(pool.addr.offset(u64::from(start)), u32::from(count)),
            offset: usize::from(start),
            reserved: u32::from(count),
            bytes: u32::from(count),
        };
        let slots = [Slot(Some(existing))];
        let fixed: bool = kani::any();
        if let Ok(offset) = free(pool, u32::from(extent), &slots, fixed) {
            assert!(offset + u32::from(extent) <= pool.len);
            assert!(
                offset + u32::from(extent) <= u32::from(start)
                    || offset >= u32::from(start + count)
            );
            assert!(!fixed || offset == 0);
        } else {
            assert!(
                extent > start
                    && (fixed
                        || u32::from(start) + u32::from(count) + u32::from(extent) > pool.len)
            );
        }
    }
}
