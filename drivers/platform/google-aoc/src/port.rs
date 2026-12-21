//! Service endpoints. linux: aoc_ipc_core.c and aoc_service_core.c.
//! One side owns tx/wp and the other owns rx/rp. Queue slot selection
//! uses the count. A ring uses its separate byte cursor because the
//! capacity need not divide 2^32.
use crate::{
    Error, Fault, Invalid, Kind, Result, Service, Unsupported,
    directory::{self, PREFIX, Region},
    error::bus,
};
use gs_mailbox::Mailbox;
use hw::{Barrier, DmaBuffer, Fence, Mmio};
use ipc::{Occupancy, Packet, Stream, spans};

const TX: usize = 12;
const RX: usize = 16;
const WP: usize = 20;
const RP: usize = 24;
const LENGTH: Error = Error::Invalid(Invalid::Length);
const DIRECTION: Error = Error::Unsupported(Unsupported::Direction);
const COUNTER: Error = Error::Device(Fault::Counter);

/// Current counters and the local byte cursor.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Position {
    /// Monotonic wrapping producer count, in bytes or slots.
    pub tx: u32,
    /// Monotonic wrapping consumer count, in the same units.
    pub rx: u32,
    /// Consumer pointer on input and producer pointer on output.
    pub cursor: u32,
}
impl Position {
    /// Number of outstanding bytes or slots including overwritten input.
    pub const fn pending(self) -> u32 {
        self.tx.wrapping_sub(self.rx)
    }
}
/// Advance without overflowing even when a subsequent resynchronization
/// must account for an entire u32 of lost bytes.
pub(crate) fn advance(pos: u32, n: u32, size: u32) -> u32 {
    let n = if n < size { n } else { n % size };
    let left = size - pos;
    if n >= left { n - left } else { pos + n }
}
#[inline]
pub(crate) fn live(mem: &impl DmaBuffer, h: &(impl Barrier + ?Sized), base: usize) -> Result<()> {
    if !directory::ready(mem, base) {
        return Err(Error::Device(Fault::Boot));
    }
    h.fence(Fence::DmaRead);
    Ok(())
}
#[inline]
pub(crate) fn position(
    mem: &impl DmaBuffer,
    h: &(impl Barrier + ?Sized),
    kind: Kind,
    r: Region,
    input: bool,
) -> Result<Position> {
    let b = r.header;
    mem.sync_for_cpu(b + TX, 16);
    let tx = mem.read_u32_le(b + TX);
    let rx = mem.read_u32_le(b + RX);
    let cursor = mem.read_u32_le(b + if input { RP } else { WP });
    let p = Position { tx, rx, cursor };
    if cursor >= r.size || kind == Kind::Queue && p.pending() > r.slots {
        return Err(COUNTER);
    }
    h.fence(Fence::DmaRead);
    Ok(p)
}
#[inline]
pub(crate) fn publish(
    mem: &mut impl DmaBuffer,
    h: &(impl Barrier + ?Sized),
    r: Region,
    p: Position,
    n: u32,
    input: bool,
) {
    let (ptr, counter, old) = if input {
        (RP, RX, p.rx)
    } else {
        (WP, TX, p.tx)
    };
    if input {
        h.fence(Fence::Full);
    }
    mem.write_u32_le(r.header + ptr, advance(p.cursor, n, r.size));
    mem.sync_for_device(r.header + ptr, 4);
    // The remote may start reusing memory the instant this count changes.
    h.fence(Fence::DmaWrite);
    mem.write_u32_le(r.header + counter, old.wrapping_add(n));
    mem.sync_for_device(r.header + counter, 4);
}
/// One exclusive service lease. Notify failures can occur after queue
/// publication. Treat a lost mailbox as a transport reset and never
/// blindly retry a potentially committed message.
pub struct Port<'a, B, M, H: ?Sized> {
    pub(crate) generation: u64,
    pub(crate) mem: &'a mut B,
    pub(crate) service: Service,
    pub(crate) base: usize,
    pub(crate) mailbox: &'a Mailbox<M>,
    pub(crate) mask: u16,
    pub(crate) h: &'a H,
}
impl<B: DmaBuffer, M: Mmio, H: Barrier + ?Sized> Port<'_, B, M, H> {
    /// Service descriptor at open time.
    pub const fn service(&self) -> &Service {
        &self.service
    }
    #[inline]
    fn check(&self, kind: Kind) -> Result<()> {
        if self.service.kind != kind {
            return Err(Error::Unsupported(Unsupported::Protocol));
        }
        self.live()
    }
    #[inline]
    fn live(&self) -> Result<()> {
        live(self.mem, self.h, self.base)
    }
    #[inline]
    fn position(&self, r: Region, input: bool) -> Result<Position> {
        position(self.mem, self.h, self.service.kind, r, input)
    }
    /// Snapshot the firmware producer and local consumer.
    #[inline]
    pub fn input(&self) -> Result<Position> {
        self.live()?;
        self.position(self.service.up.ok_or(DIRECTION)?, true)
    }
    /// Snapshot the local producer and firmware consumer.
    #[inline]
    pub fn output(&self) -> Result<Position> {
        self.live()?;
        self.position(self.service.down.ok_or(DIRECTION)?, false)
    }
    /// Align the producer at the start of a stopped playback ring.
    /// linux: aoc_ring_reset_write_pointer in aoc_ipc_core.c advances
    /// through one full ring when already at offset zero. No doorbell
    /// is sent. Complete the firmware flush or prepare command before
    /// resuming playback. The consumer's counters remain untouched.
    #[inline]
    pub fn reset_write_pointer(&mut self) -> Result<u32> {
        self.check(Kind::Ring)?;
        let r = self.service.down.ok_or(DIRECTION)?;
        let p = self.position(r, false)?;
        let skip = r.size - p.cursor;
        publish(self.mem, self.h, r, p, skip, false);
        self.h.fence(Fence::DmaWrite);
        Ok(skip)
    }
    /// Explicit doorbell for a shared-buffer protocol.
    #[inline]
    pub fn notify(&self) -> Result<()> {
        self.mailbox.notify(self.h, self.mask).map_err(bus)
    }
    #[inline]
    fn consume(&mut self, r: Region, p: Position, n: u32) -> Result<()> {
        publish(self.mem, self.h, r, p, n, true);
        if self.service.kind == Kind::Queue && p.pending() == r.slots {
            self.notify()?;
        }
        Ok(())
    }
    #[inline]
    fn produce(&mut self, r: Region, p: Position, n: u32) -> Result<()> {
        publish(self.mem, self.h, r, p, n, false);
        if self.service.kind == Kind::Queue || self.service.push {
            self.notify()?;
        }
        Ok(())
    }
    /// Discard all queued input except the newest `keep` bytes (ring) or
    /// slots (queue). Returns the count skipped, including overwritten data.
    #[inline]
    pub fn discard(&mut self, keep: u32) -> Result<u32> {
        if self.service.kind == Kind::Buffer {
            return Err(Error::Unsupported(Unsupported::Protocol));
        }
        let r = self.service.up.ok_or(DIRECTION)?;
        let p = self.input()?;
        let keep = if self.service.kind == Kind::Ring {
            keep.min(r.size)
        } else {
            keep
        };
        let n = p.pending().saturating_sub(keep);
        if n != 0 {
            self.consume(r, p, n)?;
        }
        Ok(n)
    }
    #[inline]
    fn read(&self, base: usize, dst: &mut [u8]) {
        self.mem.sync_for_cpu(base, dst.len());
        self.mem.read_bytes(base, dst);
    }
    #[inline]
    fn write(&mut self, base: usize, src: &[u8]) {
        self.mem.write_bytes(base, src);
        self.mem.sync_for_device(base, src.len());
    }
    /// Read a range of a named firmware buffer. Clients coordinate
    /// ownership, for example via a separate control service.
    #[inline]
    pub fn read_buffer(&self, offset: usize, dst: &mut [u8]) -> Result<()> {
        self.check(Kind::Buffer)?;
        let r = self.service.up.ok_or(DIRECTION)?;
        if offset > r.bytes() || dst.len() > r.bytes() - offset {
            return Err(LENGTH);
        }
        self.read(r.base + offset, dst);
        Ok(())
    }
    /// Update part of a named host buffer, without signaling.
    #[inline]
    pub fn write_buffer(&mut self, offset: usize, src: &[u8]) -> Result<()> {
        self.check(Kind::Buffer)?;
        let r = self.service.down.ok_or(DIRECTION)?;
        if offset > r.bytes() || src.len() > r.bytes() - offset {
            return Err(LENGTH);
        }
        self.write(r.base + offset, src);
        self.h.fence(Fence::DmaWrite);
        Ok(())
    }
    #[inline]
    fn ring_write(&mut self, bytes: &[u8], overwrite: bool) -> Result<usize> {
        self.check(Kind::Ring)?;
        let r = self.service.down.ok_or(DIRECTION)?;
        let p = self.position(r, false)?;
        let space = if overwrite {
            r.size
        } else {
            r.size.saturating_sub(p.pending())
        };
        let n = bytes.len().min(space as usize);
        if n == 0 {
            return Ok(0);
        }
        let [first, second] = spans(r.bytes(), p.cursor as usize, n).ok_or(COUNTER)?;
        self.write(r.base + first.start, &bytes[..first.len()]);
        if !second.is_empty() {
            self.write(r.base, &bytes[first.len()..n]);
        }
        self.produce(r, p, n as u32)?;
        Ok(n)
    }
    /// Overwrite unconsumed output when the firmware protocol explicitly
    /// permits it. Up to one ring's worth of data per call.
    #[inline]
    pub fn overwrite(&mut self, bytes: &[u8]) -> Result<usize> {
        self.ring_write(bytes, true)
    }
}
impl<B: DmaBuffer, M: Mmio, H: Barrier + ?Sized> Packet for Port<'_, B, M, H> {
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        Some(self.generation)
    }
    #[inline]
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool> {
        self.check(Kind::Queue)?;
        let r = self.service.down.ok_or(DIRECTION)?;
        if bytes.len() > r.size as usize - PREFIX || bytes.len() > u16::MAX as usize {
            return Err(LENGTH);
        }
        let p = self.position(r, false)?;
        if p.pending() == r.slots {
            return Ok(false);
        }
        let slot = r.base + (p.tx % r.slots) as usize * r.size as usize;
        let mut header = [0; PREFIX];
        header[..2].copy_from_slice(&(bytes.len() as u16).to_le_bytes());
        self.mem.write_bytes(slot, &header);
        self.mem.write_bytes(slot + PREFIX, bytes);
        self.mem.sync_for_device(slot, PREFIX + bytes.len());
        self.produce(r, p, 1)?;
        Ok(true)
    }
    #[inline]
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>> {
        self.check(Kind::Queue)?;
        let r = self.service.up.ok_or(DIRECTION)?;
        let p = self.position(r, true)?;
        if p.pending() == 0 {
            return Ok(None);
        }
        let slot = r.base + (p.rx % r.slots) as usize * r.size as usize;
        self.mem.sync_for_cpu(slot, PREFIX);
        let n = usize::from(self.mem.read_u16_le(slot));
        if n > r.size as usize - PREFIX {
            return Err(Error::Device(Fault::Length));
        }
        if n > bytes.len() {
            return Err(LENGTH);
        }
        self.read(slot + PREFIX, &mut bytes[..n]);
        self.consume(r, p, 1)?;
        Ok(Some(n))
    }
}
impl<B: DmaBuffer, M: Mmio, H: Barrier + ?Sized> Stream for Port<'_, B, M, H> {
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        Some(self.generation)
    }
    #[inline]
    fn occupancy(&mut self) -> Result<Occupancy> {
        self.check(Kind::Ring)?;
        let mut o = Occupancy::default();
        if let Some(r) = self.service.up {
            let n = self.position(r, true)?.pending();
            o.lost = n.saturating_sub(r.size);
            o.readable = n.min(r.size) as usize;
        }
        if let Some(r) = self.service.down {
            o.writable = r.size.saturating_sub(self.position(r, false)?.pending()) as usize;
        }
        Ok(o)
    }
    #[inline]
    fn try_read(&mut self, bytes: &mut [u8]) -> Result<usize> {
        self.check(Kind::Ring)?;
        let r = self.service.up.ok_or(DIRECTION)?;
        let p = self.position(r, true)?;
        let lost = p.pending().saturating_sub(r.size);
        let n = bytes.len().min(p.pending().min(r.size) as usize);
        if n == 0 {
            return Ok(0);
        }
        let cursor = advance(p.cursor, lost, r.size);
        let [first, second] = spans(r.bytes(), cursor as usize, n).ok_or(COUNTER)?;
        self.read(r.base + first.start, &mut bytes[..first.len()]);
        if !second.is_empty() {
            self.read(r.base, &mut bytes[first.len()..n]);
        }
        // A producer may lap the consumer while the CPU is copying. Leave
        // input uncommitted when the copied bytes may straddle generations.
        self.h.fence(Fence::DmaRead);
        self.mem.sync_for_cpu(r.header + TX, 4);
        let tx = self.mem.read_u32_le(r.header + TX);
        if tx.wrapping_sub(p.rx.wrapping_add(lost)) > r.size {
            return Err(Error::Device(Fault::Overwrite));
        }
        self.consume(r, p, lost + n as u32)?;
        Ok(n)
    }
    #[inline]
    fn try_write(&mut self, bytes: &[u8]) -> Result<usize> {
        self.ring_write(bytes, false)
    }
}
