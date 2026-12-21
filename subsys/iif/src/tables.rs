//! Coherent table access. CPU wait-table writes precede command
//! publication. Host signals commit error metadata before the progress word.
use crate::{Definition, Invalid, Mask, Point, Progress, Result, Sample, TABLE_BYTES, abi::ENTRY};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Segment};

/// Two nonoverlapping coherent or uncached DMA regions.
pub struct Tables<W, S> {
    wait: W,
    signal: S,
    addresses: [Segment; 2],
}

fn address(d: &impl DmaBuffer) -> Result<Segment> {
    let a = d.bus_addr();
    if a.0 == 0
        || !a.is_aligned(ENTRY as u64)
        || d.len() < TABLE_BYTES
        || a.0.checked_add(TABLE_BYTES as u64).is_none()
    {
        return Err(Invalid::Mapping.into());
    }
    Ok(Segment::new(a, TABLE_BYTES as u32))
}
#[inline]
pub(crate) const fn offset(id: u16) -> usize {
    id as usize * ENTRY
}
impl<W: DmaBuffer, S: DmaBuffer> Tables<W, S> {
    /// Validate mappings without changing any table entries.
    pub fn new(wait: W, signal: S) -> Result<Self> {
        let a = address(&wait)?;
        let b = address(&signal)?;
        if a.addr.0 < b.end() && b.addr.0 < a.end() {
            return Err(Invalid::Mapping.into());
        }
        Ok(Self {
            wait,
            signal,
            addresses: [a, b],
        })
    }
    /// Wait and signal table extents, in that order.
    pub const fn mappings(&self) -> [Segment; 2] {
        self.addresses
    }
    /// Return both regions. They must remain pinned while hardware uses them.
    pub fn into_buffers(self) -> (W, S) {
        (self.wait, self.signal)
    }
    pub(crate) const fn identity(&self) -> [BusAddr; 2] {
        [self.addresses[0].addr, self.addresses[1].addr]
    }
    pub(crate) fn initialize<B: Barrier + ?Sized>(&mut self, b: &B, id: u16, def: Definition) {
        let (wait, signal) = Sample::initial_words(def);
        let pos = offset(id);
        self.wait.write_bytes(pos, &wait);
        self.wait.sync_for_device(pos, ENTRY);
        self.signal.write_bytes(pos, &signal);
        self.signal.sync_for_device(pos, ENTRY);
        b.fence(Fence::DmaWrite);
    }
    pub(crate) fn waiting(&mut self, id: u16, ips: Mask) {
        let pos = offset(id);
        self.wait.write_u8(pos, ips.0);
        self.wait.sync_for_device(pos, 1);
    }
    pub(crate) fn point<B: Barrier + ?Sized>(&mut self, b: &B, id: u16, index: usize, p: Point) {
        let pos = offset(id) + 2 + 2 * index;
        self.wait.write_bytes(pos, &[p.start, p.count]);
        self.wait.sync_for_device(pos, 2);
        b.fence(Fence::DmaWrite);
    }
    pub(crate) fn sample<B: Barrier + ?Sized>(&self, b: &B, id: u16) -> [u8; ENTRY] {
        let pos = offset(id);
        self.signal.sync_for_cpu(pos, ENTRY);
        let mut raw = [0; ENTRY];
        self.signal.read_bytes(pos, &mut raw[..2]);
        b.fence(Fence::DmaRead);
        self.signal.read_bytes(pos + 2, &mut raw[2..]);
        raw
    }
    pub(crate) fn publish<B: Barrier + ?Sized>(&mut self, b: &B, id: u16, value: Sample) {
        let pos = offset(id);
        if let Some(failure) = value.error {
            self.signal.write_u8(pos + 4, failure as u8);
            self.signal.sync_for_device(pos + 4, 1);
            b.fence(Fence::DmaWrite);
            self.signal.write_u8(pos + 2, 1);
            self.signal.sync_for_device(pos + 2, 1);
            b.fence(Fence::DmaWrite);
        }
        match value.progress {
            Progress::Remaining(n) => {
                self.signal.write_u16_le(pos, n);
                self.signal.sync_for_device(pos, 2);
            }
            Progress::Timeline(n) => {
                self.signal.write_u8(pos, n);
                self.signal.sync_for_device(pos, 1);
            }
        }
        b.fence(Fence::DmaWrite);
    }
}
