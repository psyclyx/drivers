//! Exclusive access to mapped service payloads. Firmware owns the
//! opposite counter. Linux aoc_ipc_core.c and aoc.c,
//! aoc_get_heap_base_phys_addr and aoc_service_ring_base_phys_addr.
//!
//! The caller authorizes access, serializes any CPU mappings with this
//! lease and initializes every byte before output publication. Separate
//! DMA writers must complete and synchronize their transfers first.
use crate::{
    Error, Fault, Invalid, Kind, Result, Unsupported,
    directory::{Directory, Region},
    heap::{Area, Layout},
    port::{self, Position},
};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Segment};
use ipc::{
    Cyclic,
    cyclic::{Flow, Snapshot},
    spans,
};

const REGION: Error = Error::Device(Fault::Region);
const LENGTH: Error = Error::Invalid(Invalid::Length);
const DIRECTION: Error = Error::Unsupported(Unsupported::Direction);
const COUNTER: Error = Error::Device(Fault::Counter);

/// Select the backing store specified by the service ABI.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Storage {
    /// The service's own payload, including mapped decoder offload.
    Service,
    /// Dedicated playback or capture reservation, indexed by service
    /// counters. Requires [crate::Controller::reserve_heaps].
    Heap,
}
/// One direction, exclusively borrowed. Counts refer to the service
/// even when the payload resides in a separate heap.
pub struct Mapped<'a, B, H: ?Sized> {
    mem: &'a mut B,
    h: &'a H,
    ipc: usize,
    region: Region,
    flow: Flow,
    offset: usize,
    generation: u64,
    index: u16,
}
fn exclusive(mem: &impl DmaBuffer, dir: Directory, index: u16, flow: Flow) -> Result<Region> {
    let service = dir.get(mem, index)?;
    if service.kind != Kind::Ring {
        return Err(Error::Unsupported(Unsupported::Protocol));
    }
    let target = match flow {
        Flow::Input => service.up,
        Flow::Output => service.down,
    }
    .ok_or(DIRECTION)?;
    dir.exclusive(mem, service, target)
}
impl<'a, B: DmaBuffer, H: Barrier + ?Sized> Mapped<'a, B, H> {
    pub(crate) fn new(
        mem: &'a mut B,
        h: &'a H,
        directory: Directory,
        index: u16,
        flow: Flow,
        generation: u64,
        heaps: Option<Layout>,
    ) -> Result<Self> {
        let region = exclusive(mem, directory, index, flow)?;
        let offset = match heaps {
            None => region.base,
            Some(layout) => {
                let area = match flow {
                    Flow::Input => Area::Capture,
                    Flow::Output => Area::Playback,
                };
                let window = layout.window(area);
                if region.size > window.buffer.len {
                    return Err(LENGTH);
                }
                window.offset
            }
        };
        Ok(Self {
            mem,
            h,
            ipc: directory.base,
            region,
            generation,
            index,
            flow,
            offset,
        })
    }
    /// Offset of the first payload byte in the caller's carveout.
    pub const fn offset(&self) -> usize {
        self.offset
    }
    /// Copy from a cyclic input mapping at a physical ring offset.
    /// This does not acknowledge bytes or move the consumer. The
    /// caller specifies a completed interval. The interval can wrap once.
    /// An observed producer update during the copy conservatively reports
    /// [`Fault::Overwrite`]. Discard the destination on error.
    pub fn read_input(&self, offset: u32, dst: &mut [u8]) -> Result<()> {
        if self.flow != Flow::Input {
            return Err(DIRECTION);
        }
        let [a, b] = spans(self.region.bytes(), offset as usize, dst.len()).ok_or(LENGTH)?;
        let before = self.snapshot()?;
        let n = a.len();
        self.read(a.start, &mut dst[..n]);
        self.read(b.start, &mut dst[n..]);
        self.h.fence(Fence::DmaRead);
        let after = self.snapshot()?;
        if after != before {
            return Err(Error::Device(Fault::Overwrite));
        }
        Ok(())
    }
    fn read(&self, offset: usize, dst: &mut [u8]) {
        if !dst.is_empty() {
            self.mem.sync_for_cpu(self.offset + offset, dst.len());
            self.mem.read_bytes(self.offset + offset, dst);
        }
    }
    /// Fill a slice without advancing the producer. Clean both fragments
    /// before returning, including on deferred or abandoned publication.
    /// `skip` is relative to the observed write cursor. External
    /// producers can instead fill the same interval in a properly
    /// synchronized mapping.
    pub fn write_output(&mut self, seen: Snapshot, skip: u32, src: &[u8]) -> Result<()> {
        if self.flow != Flow::Output {
            return Err(DIRECTION);
        }
        let start = seen.advanced(skip).ok_or(LENGTH)?;
        if src.len() > start.writable().ok_or(LENGTH)? as usize {
            return Err(LENGTH);
        }
        if !self.snapshot()?.follows(seen) {
            return Err(COUNTER);
        }
        let [a, b] = spans(self.region.bytes(), start.cursor as usize, src.len()).ok_or(LENGTH)?;
        self.write(a.start, &src[..a.len()]);
        self.write(b.start, &src[a.len()..]);
        Ok(())
    }
    fn write(&mut self, offset: usize, src: &[u8]) {
        if !src.is_empty() {
            let base = self.offset + offset;
            self.mem.write_bytes(base, src);
            self.mem.sync_for_device(base, src.len());
        }
    }
}
impl<B: DmaBuffer, H: Barrier + ?Sized> Cyclic for Mapped<'_, B, H> {
    type Error = Error;
    fn snapshot(&self) -> Result<Snapshot> {
        port::live(self.mem, self.h, self.ipc)?;
        let r = self.region;
        self.mem.sync_for_cpu(r.header, 12);
        if self.mem.read_u32_le(r.header) as usize != r.base - self.ipc
            || self.mem.read_u32_le(r.header + 4) != r.size
            || self.mem.read_u32_le(r.header + 8) != r.slots
        {
            return Err(REGION);
        }
        let p = port::position(self.mem, self.h, Kind::Ring, r, self.flow == Flow::Input)?;
        let s = Snapshot {
            channel: u32::from(self.index),
            generation: self.generation,
            flow: self.flow,
            buffer: Segment::new(BusAddr(self.mem.bus_addr().0 + self.offset as u64), r.size),
            tx: p.tx,
            rx: p.rx,
            cursor: p.cursor,
        };
        s.valid().then_some(s).ok_or(COUNTER)
    }
    fn publish(&mut self, seen: Snapshot, bytes: u32) -> Result<()> {
        if self.flow != Flow::Output {
            return Err(DIRECTION);
        }
        if !self.snapshot()?.follows(seen) {
            return Err(COUNTER);
        }
        seen.advanced(bytes).ok_or(LENGTH)?;
        if bytes == 0 {
            return Ok(());
        }
        let parts =
            spans(self.region.bytes(), seen.cursor as usize, bytes as usize).ok_or(LENGTH)?;
        for part in parts {
            if !part.is_empty() {
                self.mem
                    .sync_for_device(self.offset + part.start, part.len());
            }
        }
        self.h.fence(Fence::DmaWrite);
        let p = Position {
            tx: seen.tx,
            rx: seen.rx,
            cursor: seen.cursor,
        };
        port::publish(self.mem, self.h, self.region, p, bytes, false);
        self.h.fence(Fence::DmaWrite);
        Ok(())
    }
}
