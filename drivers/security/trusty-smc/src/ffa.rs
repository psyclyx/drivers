//! FF-A 1.0 memory region descriptor and fragmented transfers.
//! linux: trusty/arm_ffa.h and trusty.c trusty_init_mem_object,
//! trusty_transfer_memory, trusty_reclaim_memory.
use crate::{Error, Fault, Invalid, Result, Unsupported, error::bus};
use hw::{Barrier, DmaBuffer, Fence, Segment};
use smccc::{Function, Kind, Monitor, Registers, Width, owner};
use trusty::{Id, PAGE, Transfer};
/// One receiver, one composite memory region and its header.
pub const HEADER: u32 = 64;
/// One constituent or one receiver descriptor.
pub const RECORD: u32 = 16;
/// FF-A negotiation version.
pub const VERSION_1_0: u32 = 1 << 16;
/// FF-A v1.0 operations used by Trusty.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum Op {
    /// Error response.
    Error = 0x60,
    /// Success response.
    Success = 0x61,
    /// Version negotiation.
    Version = 0x63,
    /// Feature discovery.
    Features = 0x64,
    /// Map physical buffers via SMC64.
    Map = 0x66,
    /// Remove physical mappings.
    Unmap = 0x67,
    /// Discover sender ID.
    IdGet = 0x69,
    /// Exclusive loan.
    Lend = 0x72,
    /// Share with accessible sender.
    Share = 0x73,
    /// Recover ownership.
    Reclaim = 0x77,
    /// Fragment receipt with cookie.
    FragRx = 0x7a,
    /// Next fragment.
    FragTx = 0x7b,
}
impl Op {
    /// All functions are fast calls. Only RXTX_MAP needs 64-bit arguments.
    pub const fn id(self) -> Function {
        let width = if matches!(self, Self::Map) {
            Width::Smc64
        } else {
            Width::Smc32
        };
        let Some(id) = Function::new(Kind::Fast, width, owner::STANDARD, self as u16) else {
            unreachable!()
        };
        id
    }
    fn send(self, monitor: &mut impl Monitor, args: [u64; 3]) -> Result<Registers> {
        let [a, b, c] = args;
        let r = monitor
            .invoke(self.id().frame([a, b, c, 0, 0, 0, 0]))
            .map_err(bus)?;
        if r[0] as u32 == Op::Error.id().raw() {
            return Err(Error::Device(Fault::Ffa(r[2] as i32)));
        }
        Ok(r)
    }
    fn ok(self, m: &mut impl Monitor, args: [u64; 3]) -> Result<Registers> {
        let r = self.send(m, args)?;
        if r[0] as u32 != Op::Success.id().raw() {
            return Err(Error::Device(Fault::Protocol));
        }
        Ok(r)
    }
}
/// Endpoint IDs, one sender and one receiver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Endpoints {
    /// ID_GET reply.
    pub sender: u16,
    /// Secure partition.
    pub receiver: u16,
}
/// Compute descriptor size including the composite header.
pub const fn size(count: u32) -> Option<u32> {
    if count == 0 || count > (u32::MAX - HEADER) / RECORD {
        None
    } else {
        Some(HEADER + RECORD * count)
    }
}
/// Bytes from the current transfer left to put into this mailbox.
pub const fn fragment(total: u32, offset: u32) -> Option<u32> {
    if total <= HEADER
        || !total.is_multiple_of(RECORD)
        || offset >= total
        || !offset.is_multiple_of(PAGE)
    {
        return None;
    }
    let left = total - offset;
    Some(if left > PAGE { PAGE } else { left })
}
/// Whether the range consists of complete, physically addressed pages.
pub const fn valid(seg: Segment) -> bool {
    seg.len != 0
        && seg.len.is_multiple_of(PAGE)
        && seg.addr.0.is_multiple_of(PAGE as u64)
        && seg.addr.0.checked_add(seg.len as u64).is_some()
}
fn overlap(a: Segment, b: Segment) -> bool {
    a.addr.0 < b.end() && b.addr.0 < a.end()
}
fn mailbox(d: &impl DmaBuffer) -> Result<Segment> {
    let s = Segment::new(d.bus_addr(), PAGE);
    if d.len() < PAGE as usize || !valid(s) {
        return Err(Error::Invalid(Invalid::Mailbox));
    }
    Ok(s)
}
fn clear(b: &mut impl DmaBuffer) {
    b.zero(0, PAGE as usize);
    b.sync_for_device(0, PAGE as usize);
}
pub(crate) fn init(
    m: &mut impl Monitor,
    h: &(impl Barrier + ?Sized),
    tx: &mut impl DmaBuffer,
    rx: &mut impl DmaBuffer,
    receiver: u16,
) -> Result<Endpoints> {
    let send_page = mailbox(tx)?;
    let recv_page = mailbox(rx)?;
    if overlap(send_page, recv_page) {
        return Err(Error::Invalid(Invalid::Mailbox));
    }
    let version = Op::Version.send(m, [u64::from(VERSION_1_0), 0, 0])?[0] as u32;
    if version >> 16 != 1 {
        return Err(Error::Unsupported(Unsupported::Ffa(version)));
    }
    Op::Features.ok(m, [u64::from(Op::Share.id().raw()), 0, 0])?;
    let sender = Op::IdGet.ok(m, [0; 3])?[2] as u16;
    if sender == receiver {
        return Err(Error::Device(Fault::Protocol));
    }

    clear(tx);
    clear(rx);
    h.fence(Fence::DmaWrite);
    Op::Map.ok(m, [send_page.addr.0, recv_page.addr.0, 1])?;
    Ok(Endpoints { sender, receiver })
}
pub(crate) fn unmap(
    m: &mut impl Monitor,
    h: &(impl Barrier + ?Sized),
    rx: &impl DmaBuffer,
) -> Result<()> {
    Op::Unmap.ok(m, [0; 3])?;
    h.fence(Fence::DmaRead);
    rx.sync_for_cpu(0, PAGE as usize);
    Ok(())
}
fn counts(segments: &[Segment], t: Segment, r: Segment) -> Result<(u32, u32)> {
    let bad = Error::Invalid(Invalid::Region);
    let count = u32::try_from(segments.len()).map_err(|_| bad)?;
    let total = size(count).ok_or(bad)?;
    let mut pages = 0u32;
    let mut high = 0u64;
    for (i, &s) in segments.iter().enumerate() {
        if !valid(s)
            || overlap(t, s)
            || overlap(r, s)
            || (s.addr.0 < high && segments[..i].iter().any(|&p| overlap(p, s)))
        {
            return Err(bad);
        }
        high = high.max(s.end());
        pages = pages.checked_add(s.len / PAGE).ok_or(bad)?;
    }
    Ok((total, pages))
}
fn header(d: &mut impl DmaBuffer, ids: Endpoints, x: Transfer, pages: u32, count: u32) {
    d.zero(0, HEADER as usize);
    d.write_u16_le(0, ids.sender);
    d.write_u8(2, x.cache.attributes().1 | if x.inner { 3 } else { 0 });
    d.write_u64_le(16, x.tag);
    d.write_u32_le(28, 1);
    d.write_u16_le(32, ids.receiver);
    d.write_u8(34, if x.read_only { 1 } else { 2 });
    d.write_u32_le(36, 48);
    d.write_u32_le(48, pages);
    d.write_u32_le(52, count);
}
fn join(r: Registers, i: usize) -> Id {
    Id(u64::from(r[i] as u32) | (u64::from(r[i + 1] as u32) << 32))
}
fn words(id: Id, bytes: u32) -> [u64; 3] {
    id.args(bytes).map(u64::from)
}
pub(crate) fn share(
    m: &mut impl Monitor,
    h: &(impl Barrier + ?Sized),
    tx: &mut impl DmaBuffer,
    rx: &impl DmaBuffer,
    ids: Endpoints,
    segments: &[Segment],
    x: Transfer,
) -> Result<Id> {
    let (total, pages) = counts(segments, mailbox(tx)?, mailbox(rx)?)?;
    header(tx, ids, x, pages, segments.len() as u32);
    let mut it = segments.iter();
    let mut offset = 0;
    let mut cookie = Id(0);
    while let Some(n) = fragment(total, offset) {
        let first = offset == 0;
        let mut pos = if first { HEADER as usize } else { 0 };
        while pos < n as usize {
            let s = it.next().ok_or(Error::Invalid(Invalid::Region))?;
            tx.write_u64_le(pos, s.addr.0);
            tx.write_u32_le(pos + 8, s.len / PAGE);
            tx.write_u32_le(pos + 12, 0);
            pos += RECORD as usize;
        }
        tx.sync_for_device(0, n as usize);
        h.fence(Fence::DmaWrite);
        let reply = if first {
            let op = if x.lend { Op::Lend } else { Op::Share };
            op.send(m, [u64::from(total), u64::from(n), 0])
        } else {
            Op::FragTx.send(m, words(cookie, n))
        };
        h.fence(Fence::DmaRead);
        tx.sync_for_cpu(0, n as usize);
        let reply = reply?;
        let result = reply[0] as u32;
        offset += n;
        if result == Op::Success.id().raw() && offset == total {
            return Ok(join(reply, 2));
        }
        if result != Op::FragRx.id().raw() || offset >= total || reply[3] as u32 != offset {
            return Err(Error::Device(Fault::Ownership));
        }
        let next = join(reply, 1);
        if !first && cookie != next {
            return Err(Error::Device(Fault::Ownership));
        }
        cookie = next;
    }
    Err(Error::Device(Fault::Ownership))
}
pub(crate) fn reclaim(m: &mut impl Monitor, h: &(impl Barrier + ?Sized), id: Id) -> Result<()> {
    h.fence(Fence::DmaWrite);
    Op::Reclaim.ok(m, words(id, 0))?;
    h.fence(Fence::DmaRead);
    Ok(())
}
