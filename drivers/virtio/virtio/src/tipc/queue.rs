//! Message pages indexed by the ordinary split-ring free list.
use super::{
    bus,
    ctrl::{BUFFER, LIMIT, STATE},
    table::Ring,
    wire::{HEADER, Header, OBJECT, Object},
};
use crate::{
    Features, Segment,
    error::{Error, Fault, Invalid, Result},
    ring::{NotifyMode, NotifyReg, NotifyTarget, QueueOptions, Virtqueue, split::SplitQueue},
};
use hw::{Barrier, BusAddr, DmaBuffer, Fence};
use trusty::{Id, Transfer, Trusty, pages};
/// One split queue and a full page allocation per descriptor. Only
/// buffers selected by the discovered queue size are shared.
pub struct Buffers<D, const N: usize> {
    /// Page-aligned ring, exactly [`Ring::bytes`] bytes.
    pub ring: D,
    /// For each active descriptor, exactly [`super::table::Info::message_bytes`]
    /// bytes. Protect TX mappings against writes from the secure endpoint.
    pub messages: [D; N],
}
// This queue uses kick_prepare after each submission. The driver consumes
// the result in a serialized worker which owns the monitor conduit.
struct Deferred;
impl NotifyTarget for Deferred {
    fn publish(&self, _: usize, _: NotifyMode, _: u16, _: u32) {
        unreachable!("secure notifications are deferred")
    }
}
pub(super) struct Queue<D, const N: usize> {
    q: SplitQueue<D, Deferred, u16, N>,
    bufs: [D; N],
    ids: [Option<Id>; N],
    ring: Option<Id>,
    api: u32,
    pub(super) need_kick: bool,
}
pub(super) const BAD: Error = Error::Device(Fault::TrustyMessage);
fn share(
    d: &mut impl DmaBuffer,
    t: &mut impl Trusty,
    h: &(impl Barrier + ?Sized),
    slot: &mut Option<Id>,
    ro: bool,
) -> Result<Id> {
    if let Some(id) = *slot {
        return Ok(id);
    }
    let region = pages(d).ok_or(BUFFER)?;
    let id = t
        .share(
            h,
            &region,
            Transfer {
                read_only: ro,
                ..Transfer::SHARED
            },
        )
        .map_err(bus)?;
    *slot = Some(id);
    Ok(id)
}
fn reclaim(
    d: &impl DmaBuffer,
    t: &mut impl Trusty,
    h: &(impl Barrier + ?Sized),
    slot: &mut Option<Id>,
) -> Result<()> {
    if let Some(id) = *slot {
        t.reclaim(h, id).map_err(bus)?;
        d.sync_for_cpu(0, d.len());
        *slot = None;
    }
    Ok(())
}
impl<D: DmaBuffer, const N: usize> Queue<D, N> {
    pub(super) fn new(
        mut bufs: Buffers<D, N>,
        desc: Ring,
        index: u16,
        features: Features,
        bytes: usize,
        align: u32,
    ) -> Result<Self> {
        let used = desc.count as usize;
        if used > N {
            return Err(LIMIT);
        }
        if Some(bufs.ring.len()) != desc.bytes() || pages(&bufs.ring).is_none() {
            return Err(BUFFER);
        }
        for b in &mut bufs.messages[..used] {
            if b.len() != bytes
                || pages(b).is_none()
                || align > 0 && !b.bus_addr().is_aligned(u64::from(align))
            {
                return Err(BUFFER);
            }
            b.zero(0, b.len());
            b.sync_for_device(0, b.len());
        }
        // SplitQueue initializes and synchronizes the used extent.
        // Protect the rest of the shared page too.
        let start = crate::ring::layout::SplitLayout::size(desc.count, desc.align as usize);
        let pad = bufs.ring.len() - start;
        bufs.ring.zero(start, pad);
        bufs.ring.sync_for_device(start, pad);
        let q = SplitQueue::new(
            desc.count,
            bufs.ring,
            desc.align as usize,
            NotifyReg::new(Deferred, 0, index, false),
            QueueOptions::from_features(features),
        )?;
        Ok(Self {
            q,
            bufs: bufs.messages,
            ids: [None; N],
            ring: None,
            api: 0,
            need_kick: false,
        })
    }
    pub(super) fn into_buffers(self) -> Buffers<D, N> {
        Buffers {
            ring: self.q.into_buffers().0,
            messages: self.bufs,
        }
    }
    pub(super) fn bind(&mut self, t: &mut impl Trusty, h: &(impl Barrier + ?Sized)) -> Result<Id> {
        self.api = t.api();
        let id = share(self.q.buffer_mut(), t, h, &mut self.ring, false)?;
        let ro = self.q.index() == 1;
        for i in 0..self.size() as usize {
            share(&mut self.bufs[i], t, h, &mut self.ids[i], ro)?;
        }
        Ok(id.compat(self.api))
    }
    pub(super) fn release(
        &mut self,
        t: &mut impl Trusty,
        h: &(impl Barrier + ?Sized),
    ) -> Result<()> {
        for i in (0..self.size() as usize).rev() {
            reclaim(&self.bufs[i], t, h, &mut self.ids[i])?;
        }
        reclaim(self.q.buffer(), t, h, &mut self.ring)?;
        self.need_kick = false;
        Ok(())
    }
    pub(super) fn size(&self) -> u16 {
        self.q.size()
    }
    #[inline]
    fn descriptor(&self, i: u16, length: usize) -> Result<Segment> {
        let id = self.ids[i as usize].ok_or(STATE)?.compat(self.api);
        Ok(Segment::new(BusAddr(id.0), length as u32))
    }
    #[inline]
    pub(super) fn recycle(&mut self, h: &(impl Barrier + ?Sized), i: u16) -> Result<()> {
        let d = &self.bufs[i as usize];
        let seg = self.descriptor(i, d.len())?;
        d.sync_for_device(0, d.len());
        self.q.add(h, &[], &[seg], i)?;
        self.need_kick |= self.q.kick_prepare(h);
        Ok(())
    }
    pub(super) fn post(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        for i in 0..self.size() {
            self.recycle(h, i)?;
        }
        Ok(())
    }
    #[inline]
    fn used(&mut self, h: &(impl Barrier + ?Sized)) -> Result<Option<(u16, u32)>> {
        if let Some(v) = self.q.poll_used(h) {
            return Ok(Some((v.token, v.len)));
        }
        if let Some(broken) = self.q.fault() {
            return Err(broken.into());
        }
        Ok(None)
    }
    #[inline]
    pub(super) fn reap(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        for _ in 0..self.size() {
            let Some((i, _)) = self.used(h)? else { break };
            let d = &self.bufs[i as usize];
            d.sync_for_cpu(0, d.len());
        }
        Ok(())
    }
    #[inline]
    pub(super) fn transmit(
        &mut self,
        h: &(impl Barrier + ?Sized),
        hdr: Header,
        data: &[u8],
        objects: &[Object],
    ) -> Result<bool> {
        if let Some(broken) = self.q.fault() {
            return Err(broken.into());
        }
        let Some(slot) = self.q.next_slot() else {
            return Ok(false);
        };
        let n = hdr.size();
        let seg = self.descriptor(slot.0, n)?;
        let d = &mut self.bufs[slot.0 as usize];
        if n > d.len() || hdr.payload() != Some(data.len()) || hdr.count as usize != objects.len() {
            return Err(Error::Invalid(Invalid::TrustyLimit));
        }
        d.write_bytes(0, &hdr.bytes());
        d.write_bytes(HEADER, data);
        let mut off = HEADER + data.len();
        for obj in objects {
            d.write_bytes(off, &obj.bytes());
            off += OBJECT;
        }
        d.sync_for_device(0, n);
        // Single-buffer chains use exactly the head selected above.
        self.q.add(h, &[seg], &[], slot.0)?;
        self.need_kick |= self.q.kick_prepare(h);
        Ok(true)
    }
    #[inline]
    pub(super) fn receive(
        &mut self,
        h: &(impl Barrier + ?Sized),
    ) -> Result<Option<(u16, Option<Header>)>> {
        let Some((i, len)) = self.used(h)? else {
            return Ok(None);
        };
        let msg = &self.bufs[i as usize];
        let n = len as usize;
        if n < HEADER || n > msg.len() {
            return Ok(Some((i, None)));
        }
        h.fence(Fence::DmaRead);
        msg.sync_for_cpu(0, HEADER);
        let mut bytes = [0; HEADER];
        msg.read_bytes(0, &mut bytes);
        Ok(Some((i, Header::read(&bytes, n))))
    }
    /// Copy a checked, CPU-owned frame without its header. If a destination
    /// is short the frame remains on the channel's receive list.
    #[inline]
    pub(super) fn copy(
        &self,
        i: u16,
        hdr: Header,
        out: &mut [u8],
        objects: &mut [Object],
    ) -> Result<usize> {
        let n = hdr.payload().ok_or(BAD)?;
        let count = hdr.count as usize;
        if out.len() < n {
            return Err(Invalid::BufferTooSmall {
                need: n,
                have: out.len(),
            }
            .into());
        }
        if objects.len() < count {
            return Err(Invalid::TrustyObject.into());
        }
        let d = &self.bufs[i as usize];
        // The endpoint can retain this frame across later monitor calls.
        // Acquire the payload only when its consumer is ready.
        d.sync_for_cpu(HEADER, hdr.len as usize);
        d.read_bytes(HEADER, &mut out[..n]);
        let mut off = HEADER + n;
        for o in &mut objects[..count] {
            let mut bytes = [0; OBJECT];
            d.read_bytes(off, &mut bytes);
            *o = Object::read(&bytes);
            off += OBJECT;
        }
        Ok(n)
    }
}
