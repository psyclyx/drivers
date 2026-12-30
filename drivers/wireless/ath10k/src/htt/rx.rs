//! WCN3990 receive address ring, pool and coherent allocation index.
//!
//! linux: __ath10k_htt_rx_ring_fill_n, ath10k_htt_rx_pop_paddr64_list,
//! ath10k_htt_rx_amsdu_pop, ath10k_htt_rx_h_rx_offload.
use super::{
    receive::{Attention, Info},
    wire::{self, Address, Ordered, Sequential, offset},
};
use crate::{
    Fault, Invalid, Profile, Result,
    ce::check,
    error::{Flaw, MEMORY, STATE},
};
use hw::{Barrier, BusAddr, ByteSource, ConstShift, DescRing, DmaBuffer, DmaBytes, Fence, Segment};

/// The target advertises full reorder via WMI. With it enabled, a
/// completion can name any posted address. Older firmware returns
/// MPDU counts in strict consumption order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reorder {
    /// Host-managed ordering, RX_IND.
    Host,
    /// Firmware-managed ordering, RX_IN_ORD_PADDR_IND.
    Firmware,
}

/// Posted pool parameters. The first `entries * 8` bytes contain
/// little-endian addresses. The following `fill` slots each include
/// the hardware descriptor, MAC snapshot and payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// Power-of-two address ring depth, 128 through 2048.
    pub entries: u16,
    /// Number of posted receive buffers.
    pub fill: u16,
    /// The indication format expected from firmware.
    pub reorder: Reorder,
}
impl Layout {
    /// Dual-MAC SNOC profile.
    pub const LINUX: Self = Self {
        entries: 2048,
        fill: 2047,
        reorder: Reorder::Firmware,
    };
    /// Size of the combined address ring and pool.
    #[must_use]
    pub const fn bytes(self) -> usize {
        self.bytes_for(Profile::Ath10k)
    }
    /// Required address table and payload pool for the selected ABI.
    #[must_use]
    pub const fn bytes_for(self, profile: Profile) -> usize {
        self.entries as usize * 8 + self.fill as usize * profile.slot_bytes()
    }
    /// Steering needs physical-address indications. With more than one
    /// receive CE a sequence of counts cannot identify the returned slots.
    #[must_use]
    pub const fn valid_for(self, profile: Profile) -> bool {
        self.valid()
            && profile.valid()
            && !matches!(
                (self.reorder, profile),
                (Reorder::Host, Profile::Adrastea { steering: true, .. })
            )
    }
    /// Validate power-of-two ring size and nonempty, nonfull pool.
    #[must_use]
    pub const fn valid(self) -> bool {
        self.entries.is_power_of_two()
            && self.entries >= 128
            && self.entries <= 2048
            && self.fill > 0
            && self.fill < self.entries
    }
}

/// Maximum chain length for the 14-bit MSDU length field.
const PARTS: usize = 9;
/// An acquired MSDU. The callback borrows the payload segments until
/// it returns. Copy any retained packet into caller-owned storage.
pub struct Received<'a, D> {
    /// Parsed descriptor, including aggregate status.
    info: Info,
    pub(super) profile: Profile,
    pool: &'a D,
    parts: [Segment; PARTS],
}
impl<D: DmaBuffer> Received<'_, D> {
    pub(super) fn decode_signal(&self, section: usize) -> Result<super::radio::Signal> {
        let slot = (self.parts[0].addr.0 - self.pool.bus_addr().0) as usize
            - self.profile.payload_offset();
        super::radio::Signal::decode(&DmaBytes(self.pool), slot + section)
    }
    /// Immutable parsed metadata, including aggregate status.
    pub const fn info(&self) -> Info {
        self.info
    }
    /// Received bytes in bus order, excluding the hardware descriptor.
    /// Failed integrity and length checks suppress the payload.
    pub fn segments(&self) -> &[Segment] {
        if self.info.attention.failed() {
            return &[];
        }
        &self.parts[..=usize::from(self.info.chained)]
    }

    /// Copy into caller memory. The whole required extent is checked
    /// before the first byte is written.
    #[inline]
    pub fn copy<'b>(&self, output: &'b mut [u8]) -> Result<&'b [u8]> {
        if self.info.attention.failed() {
            return Err(Fault::Packet(Flaw::Damaged(self.info.attention.0)).into());
        }
        let dst = output
            .get_mut(..usize::from(self.info.len))
            .ok_or(Invalid::Space)?;
        let mut n = 0;
        for segment in self.segments() {
            let off = (segment.addr.0 - self.pool.bus_addr().0) as usize;
            let end = n + segment.len as usize;
            self.pool.read_bytes(off, &mut dst[n..end]);
            n = end;
        }
        Ok(dst)
    }
}

/// An A-MSDU of an ordered list that was not delivered. Its buffers are in
/// the ring again.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Dropped {
    /// The first check that failed.
    pub flaw: Flaw,
    /// How many MSDUs it had in the list.
    pub msdus: u16,
}

/// Device-write ring with a private producer index. The target reads
/// the index from coherent memory, so publication uses the same fence
/// as an MMIO tail.
pub struct Rx<D> {
    layout: Layout,
    profile: Profile,
    ring: DescRing<D, ConstShift<3>>,
    index: D,
    sequential: u16,
    armed: bool,
    confused: bool,
}

impl<D: DmaBuffer> Rx<D> {
    /// Validate the memory and ring layout without publishing it.
    pub fn new(pool: D, index: D, layout: Layout) -> Result<Self> {
        Self::with_profile(pool, index, layout, Profile::Ath10k)
    }
    /// Attach buffers for the selected firmware's receive geometry.
    pub fn with_profile(pool: D, index: D, layout: Layout, profile: Profile) -> Result<Self> {
        if !layout.valid_for(profile) {
            return Err(Invalid::Ring.into());
        }
        let base = check(&pool, layout.bytes_for(profile), 8)?;
        let word = check(&index, 4, 4)?;
        if base.0 < word.0 + 4 && word.0 < base.0 + layout.bytes_for(profile) as u64 {
            return Err(MEMORY);
        }
        let ring = DescRing::new(pool, u32::from(layout.entries), ConstShift, 8)
            .map_err(|_| Invalid::Ring)?;
        Ok(Self {
            layout,
            profile,
            ring,
            index,
            sequential: 0,
            armed: false,
            confused: false,
        })
    }
    /// Firmware ABI bound at construction.
    pub const fn profile(&self) -> Profile {
        self.profile
    }
    /// Immutable ring dimensions.
    pub const fn layout(&self) -> Layout {
        self.layout
    }
    /// Current allocation index.
    pub const fn tail(&self) -> u16 {
        self.ring.tail().0 as u16
    }
    /// Firmware has lost synchronization with posted buffers. A reset
    /// is required before rearming.
    pub const fn confused(&self) -> bool {
        self.confused
    }
    /// Address of the combined pool and the allocation word.
    pub fn addresses(&self) -> (BusAddr, BusAddr) {
        (self.ring.bus_addr(), self.index.bus_addr())
    }
    /// The address list and pool, then the allocation index.
    pub fn into_buffers(self) -> (D, D) {
        (self.ring.into_buffer(), self.index)
    }

    #[inline]
    fn off(&self, slot: u16) -> usize {
        self.ring.len_bytes() + usize::from(slot) * self.profile.slot_bytes()
    }
    #[inline]
    fn slot(&self, addr: BusAddr) -> Result<u16> {
        let start = self.ring.buffer().bus_addr_at(self.off(0));
        let off = addr.0.checked_sub(start.0).ok_or(Fault::Address(addr.0))?;
        let stride = self.profile.slot_bytes() as u64;
        if !off.is_multiple_of(stride) || off / stride >= u64::from(self.layout.fill) {
            return Err(Fault::Address(addr.0).into());
        }
        Ok((off / stride) as u16)
    }
    #[inline]
    fn next(&self, slot: u16) -> u16 {
        if slot + 1 == self.layout.fill {
            0
        } else {
            slot + 1
        }
    }
    #[inline]
    fn post(&mut self, slot: u16) -> Result<()> {
        let off = self.off(slot);
        let b = self.ring.buffer_mut();
        // Clear the ownership flag and the compact header length.
        b.write_u64_le(off, 0);
        b.sync_for_device(off, self.profile.slot_bytes());
        let addr = b.bus_addr_at(off);
        self.ring.push(&addr.0.to_le_bytes()).ok_or(Invalid::Ring)?;
        Ok(())
    }
    #[inline]
    fn publish(&mut self, h: &(impl Barrier + ?Sized)) {
        if !self.ring.needs_doorbell() {
            return;
        }
        let tail = self.ring.tail().0;
        self.ring.ring_doorbell_with(h, || {
            self.index.write_u32_le(0, tail);
            self.index.sync_for_device(0, 4);
        });
    }

    /// Post the initial allocation and return the 64-bit RX_RING_CFG.
    /// The target may read the list after this command is sent.
    pub fn arm(&mut self, h: &(impl Barrier + ?Sized)) -> Result<[u8; 48]> {
        if self.armed || self.confused {
            return Err(STATE);
        }
        self.ring.reset();
        self.ring.zero();
        for slot in 0..self.layout.fill {
            self.post(slot)?;
        }
        self.publish(h);
        self.armed = true;
        self.command()
    }
    /// Regenerate the command when backpressure delayed transmission.
    pub fn command(&self) -> Result<[u8; 48]> {
        if !self.armed || self.confused {
            return Err(STATE);
        }
        wire::ring_for(
            self.profile,
            self.index.bus_addr(),
            self.ring.bus_addr(),
            self.layout.entries,
            self.tail(),
        )
    }
    /// Clear ownership after an external reset or DMA isolation.
    pub fn after_reset(&mut self) {
        self.armed = false;
        self.confused = false;
        self.sequential = 0;
        self.ring.reset();
    }

    #[inline]
    fn acquire(&self, h: &(impl Barrier + ?Sized), slot: u16, offload: bool) -> Result<Info> {
        let off = self.off(slot);
        let b = self.ring.buffer();
        b.sync_for_cpu(off, self.profile.slot_bytes());
        let bytes = DmaBytes(b);
        if offload {
            if bytes.u16_at(off) == 0 {
                return Err(Fault::Incomplete.into());
            }
            h.fence(Fence::DmaRead);
            return Info::offload(&bytes, off);
        }
        if bytes.u32_at(off + offset::ATTENTION) & Attention::MSDU_DONE.0 == 0 {
            return Err(Fault::Incomplete.into());
        }
        h.fence(Fence::DmaRead);
        Info::decode_for(self.profile, &bytes, off)
    }

    #[inline]
    fn packet(&self, slot: u16, mut info: Info) -> Result<Received<'_, D>> {
        let mut parts = [Segment::default(); PARTS];
        let count = 1 + usize::from(info.chained);
        if count > PARTS || count > usize::from(self.layout.fill) {
            return Err(Fault::Packet(Flaw::Parts(count)).into());
        }
        let mut current = slot;
        if info.attention.failed() {
            info.len = 0;
        }
        let mut remaining = usize::from(info.len);
        let mut skip = self.skip(info);
        for part in &mut parts[..count] {
            if remaining == 0 && !info.attention.failed() {
                return Err(Fault::Packet(Flaw::Unused(info.len, count)).into());
            }
            let take = remaining.min(self.profile.slot_bytes() - skip);
            let addr = self.ring.buffer().bus_addr_at(self.off(current) + skip);
            *part = Segment::new(addr, take as u32);
            remaining -= take;
            current = self.next(current);
            skip = 0;
        }
        if remaining != 0 {
            return Err(Fault::Packet(Flaw::Overlong(remaining)).into());
        }
        Ok(Received {
            info,
            profile: self.profile,
            pool: self.ring.buffer(),
            parts,
        })
    }
    #[inline]
    fn recycle(&mut self, slot: u16) -> Result<()> {
        self.ring.pop().ok_or(Invalid::Ring)?;
        self.post(slot)
    }

    /// Consume an in-order address list. Check every address and reject
    /// duplicates before the first callback. An ownership failure blocks
    /// the ring until [`Self::after_reset`].
    ///
    /// An A-MSDU with a [`Flaw`] is not delivered: its buffers go back to
    /// the ring, `deliver` gets the reason once, and the list goes on.
    /// The profile's `max_msdus` asks firmware for shorter lists. Nothing
    /// here depends on it, so a longer one is not refused.
    ///
    /// linux: `ath10k_htt_rx_in_ord_ind`, `ath10k_htt_rx_extract_amsdu`.
    /// Linux has no limit but the message, passes empty MSDUs on, and stops
    /// the ring at an A-MSDU without an end.
    #[inline]
    pub fn ordered(
        &mut self,
        h: &(impl Barrier + ?Sized),
        ind: Ordered<'_>,
        mut deliver: impl FnMut(Result<Received<'_, D>, Dropped>),
    ) -> Result<usize> {
        if !self.armed || self.confused {
            return Err(STATE);
        }
        self.confused = true;
        if self.layout.reorder != Reorder::Firmware {
            return Err(Fault::Packet(Flaw::Ordered).into());
        }
        let mut group = ind.records();
        let count = group.len();
        if count > usize::from(self.layout.fill) {
            return Err(Fault::Packet(Flaw::Crowded(count, self.layout.fill)).into());
        }
        let mut seen = [0u64; 32];
        for record in ind.records() {
            let id = self.slot(record.addr)?;
            let word = &mut seen[usize::from(id / 64)];
            let bit = 1u64 << (id % 64);
            if *word & bit != 0 {
                return Err(Fault::Address(record.addr.0).into());
            }
            *word |= bit;
        }
        while group.len() != 0 {
            let (size, status, flaw) = self.aggregate(h, ind, group.clone())?;
            if let Some(flaw) = flaw {
                deliver(Err(Dropped { flaw, msdus: size }));
            }
            for entry in group.by_ref().take(usize::from(size)) {
                let slot = self.slot(entry.addr)?;
                if flaw.is_none() {
                    let mut info = self.info(h, ind, entry)?;
                    if status.failed() {
                        info.attention |= status;
                        info.checksum = false;
                    }
                    deliver(Ok(self.packet(slot, info)?));
                }
                self.recycle(slot)?;
            }
        }
        self.publish(h);
        self.confused = false;
        Ok(count)
    }
    /// The A-MSDU that the records begin with: how many of them it has, the
    /// flags of all its MSDUs, and why it cannot be delivered.
    #[inline]
    fn aggregate(
        &self,
        h: &(impl Barrier + ?Sized),
        ind: Ordered<'_>,
        records: impl Iterator<Item = Address>,
    ) -> Result<(u16, Attention, Option<Flaw>)> {
        let mut status = Attention::NONE;
        let mut flaw = None;
        let mut size = 0;
        for entry in records {
            let info = self.info(h, ind, entry)?;
            if info.first && size != 0 {
                return Ok((size, status, flaw.or(Some(Flaw::Reopened(size)))));
            }
            if !info.first && size == 0 {
                flaw = Some(Flaw::Headless(info.attention.0));
            }
            flaw = flaw.or_else(|| self.flaw(info));
            status |= info.attention;
            size += 1;
            if info.last {
                return Ok((size, status, flaw));
            }
        }
        Ok((size, status, flaw.or(Some(Flaw::Unended(size)))))
    }
    /// What is wrong with an ordered MSDU by itself. The length of one with
    /// an error does not matter, as [`Self::packet`] hides its payload.
    #[inline]
    fn flaw(&self, info: Info) -> Option<Flaw> {
        let room = self.profile.slot_bytes() - self.skip(info);
        if info.chained != 0 {
            Some(Flaw::Chained(info.chained))
        } else if info.attention.failed() {
            None
        } else if info.len == 0 {
            Some(Flaw::Empty(info.attention.0))
        } else if usize::from(info.len) > room {
            Some(Flaw::Long(info.len, room as u16))
        } else {
            None
        }
    }
    /// Where the payload starts in the first slot.
    #[inline]
    const fn skip(&self, info: Info) -> usize {
        if info.offloaded {
            7
        } else {
            self.profile.payload_offset()
        }
    }

    #[inline]
    fn info(&self, h: &(impl Barrier + ?Sized), ind: Ordered<'_>, record: Address) -> Result<Info> {
        let slot = self.slot(record.addr)?;
        let mut info = self.acquire(h, slot, ind.offload)?;
        if !ind.offload {
            info.len = record.len;
            info.firmware = record.flags;
            info.peer = ind.peer;
            info.vdev = Some(ind.vdev);
            info.tid = ind.tid;
        }
        if ind.fragment {
            info.attention |= Attention::FRAGMENT;
        }
        Ok(info)
    }

    /// Consume a legacy count indication. Ring-2 continuation buffers
    /// may wrap at the end of the pool. The total number of slots
    /// consumed by one indication cannot exceed the posted count.
    #[inline]
    pub fn sequential(
        &mut self,
        h: &(impl Barrier + ?Sized),
        ind: Sequential,
        mut deliver: impl FnMut(Received<'_, D>),
    ) -> Result<usize> {
        if !self.armed || self.confused {
            return Err(STATE);
        }
        self.confused = true;
        if self.layout.reorder != Reorder::Host {
            return Err(Fault::Packet(Flaw::Sequential).into());
        }
        let mut remaining = usize::from(self.layout.fill);
        let mut count = 0;
        for _ in 0..ind.mpdus {
            let mut status = Attention::NONE;
            let mut slot = self.sequential;
            let mut frames = 0;
            let mut slots = 0;
            loop {
                if slots >= remaining {
                    return Err(Fault::Packet(Flaw::Endless(slots)).into());
                }
                let info = self.acquire(h, slot, false)?;
                if info.first != (frames == 0) {
                    return Err(Fault::Packet(Flaw::Misplaced(frames)).into());
                }
                status |= info.attention;
                frames += 1;
                slots += 1 + usize::from(info.chained);
                if slots > remaining {
                    return Err(Fault::Packet(Flaw::Exhausted(slots, remaining)).into());
                }
                if info.last {
                    break;
                }
                for _ in 0..=info.chained {
                    slot = self.next(slot);
                }
            }
            remaining -= slots;
            for _ in 0..frames {
                let mut info = self.acquire(h, self.sequential, false)?;
                let n = 1 + usize::from(info.chained);
                if n > slots {
                    return Err(Fault::Packet(Flaw::Grown(n, slots)).into());
                }
                slots -= n;
                info.peer = ind.peer;
                info.tid = ind.tid;
                if ind.fragment {
                    info.attention |= Attention::FRAGMENT;
                }
                if status.failed() {
                    info.attention |= status;
                    info.checksum = false;
                }
                let packet = self.packet(self.sequential, info)?;
                for s in packet.segments().iter().skip(1) {
                    let off = (s.addr.0 - packet.pool.bus_addr().0) as usize;
                    packet.pool.sync_for_cpu(off, s.len as usize);
                }
                deliver(packet);
                for _ in 0..n {
                    self.recycle(self.sequential)?;
                    self.sequential = self.next(self.sequential);
                }
                count += 1;
            }
            if slots != 0 {
                return Err(Fault::Packet(Flaw::Leftover(slots)).into());
            }
        }
        self.publish(h);
        self.confused = false;
        Ok(count)
    }
}
