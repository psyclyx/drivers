//! Continuous 64-bit MSDU extension bank. A TX is one gathered CE message
//! containing a command and a prefetched packet prefix. The CE
//! completion releases only the command, and a later HTT completion
//! releases the external packet mappings and the MSDU descriptor.
//!
//! linux: ath10k_htt_tx_64 and ath10k_htt_rx_tx_compl_ind.
use super::wire::{self, Completion, Completions, EXT_BYTES, FRAGMENTS, PREFETCH};
use crate::{
    Fault, Invalid, Profile, Result,
    ce::{Classifier, check, valid_range},
    error::{BUSY, FRAME},
};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Segment, TagSet};

/// Number of 64-ID tag groups covering the Linux 1056-descriptor profile.
pub const GROUPS: usize = 17;

/// Hardware TX encapsulation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Encapsulation {
    /// Complete IEEE 802.11 data frame.
    Raw = 0,
    /// MAC header and LLC payload in native Wi-Fi format.
    Native = 1,
    /// Ethernet II.
    Ethernet = 2,
    /// Single-buffer management frame.
    Management = 3,
}
hw::flags! {
    /// Host TX policy bits defined by HTT.
    pub struct Options(u8){
        /// Keep this MSDU out of aggregates.
        NO_AGGR=1,"HTT_DATA_TX_DESC_FLAGS0_NO_AGGR";
        /// Frame already prepared by the host without hardware encryption.
        NO_ENCRYPT=2,"HTT_DATA_TX_DESC_FLAGS0_NO_ENCRYPT";
        /// TID supplied by host.
        NO_CLASSIFY=3,"HTT_DATA_TX_DESC_FLAGS0_NO_CLASSIFY";
    }
}

/// One packet composed of up to six mapped fragments. The logical
/// length may omit padding in the last mapping. The first mapping must
/// cover [`Self::prefetch_for`], including any trailing word padding.
/// Initialize padding before mapping and pin all segments until completion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet<'a> {
    /// Bus segments in transmit order.
    pub fragments: &'a [Segment],
    /// Octets on the wire before hardware additions.
    pub len: u16,
    /// Virtual interface, 0..63.
    pub vdev: u8,
    /// QoS TID, 16 for non-QoS, 17 for management or 31 for invalid.
    pub tid: u8,
    /// Packet type.
    pub mode: Encapsulation,
    /// HTT flags.
    pub options: Options,
    /// Enable data checksum offload.
    pub checksum: bool,
    /// Frequency in MHz when the firmware supports off-channel TX.
    pub frequency: Option<u16>,
}

/// Encoded TX submission before writing the descriptor bank.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Submission {
    /// HTT_TX_FRM, without the HTC header.
    pub command: [u8; 20],
    /// Descriptor deposited in the continuous bank.
    pub extension: [u8; EXT_BYTES],
    /// Gathered packet prefix.
    pub prefetch: Segment,
}

impl Packet<'_> {
    /// Number of whole bytes fetched by the classification engine.
    #[must_use]
    pub const fn prefetch_bytes(self) -> u16 {
        let n = if self.len < PREFETCH {
            self.len
        } else {
            PREFETCH
        };
        n.next_multiple_of(4)
    }
    /// Required bytes in the first DMA segment. Upstream rounds the
    /// prefix to a word. ICNSS2 TXCOMPACT uses the shorter of the frame
    /// length and 36 + 4 + 8 + 16 bytes of L2, VLAN, SNAP and IP headers.
    /// linux: htt.c htt_attach and txrx/ol_cfg.c ol_cfg_tx_download_size.
    #[must_use]
    pub const fn prefetch_for(self, profile: Profile) -> u16 {
        match profile {
            Profile::Ath10k => self.prefetch_bytes(),
            Profile::Adrastea { .. } => {
                if self.len < 64 {
                    self.len
                } else {
                    64
                }
            }
        }
    }
    /// Validate the complete scatter list before making a descriptor
    /// visible. `descriptor` is the bus address for this particular ID.
    #[inline]
    pub fn encode(self, id: u16, descriptor: BusAddr) -> Result<Submission> {
        self.encode_for(Profile::Ath10k, None, id, descriptor)
    }

    #[inline]
    pub(super) fn encode_for(
        self,
        profile: Profile,
        class: Option<Classifier>,
        id: u16,
        descriptor: BusAddr,
    ) -> Result<Submission> {
        let management = self.mode == Encapsulation::Management;
        let min_len = if self.mode == Encapsulation::Ethernet {
            14
        } else {
            24
        };
        if self.fragments.is_empty()
            || self.fragments.len() > FRAGMENTS
            || self.len < min_len
            || self.vdev >= 64
            || !matches!(self.tid, 0..=17 | 31)
            || self.options.0 & !0xe != 0
            || self.frequency == Some(0)
            || id == u16::MAX
            || (management && (self.fragments.len() != 1 || self.tid != 17))
            || (self.checksum
                && matches!(self.mode, Encapsulation::Raw | Encapsulation::Management))
            || !descriptor.is_aligned(8)
            || !valid_range(descriptor, EXT_BYTES)
        {
            return Err(FRAME);
        }
        let first = self.fragments[0];
        let prefetch = Segment::new(first.addr, u32::from(self.prefetch_for(profile)));
        if prefetch.len > first.len {
            return Err(FRAME);
        }
        let mut ext = [0u8; EXT_BYTES];
        let mut remaining = u32::from(self.len);
        for (i, frag) in self.fragments.iter().enumerate() {
            if remaining == 0 || !valid_range(frag.addr, frag.len as usize) {
                return Err(FRAME);
            }
            let len = remaining.min(frag.len);
            remaining -= len;
            let off = 24 + i * 8;
            let encoded = frag.addr.0 | (u64::from(len) << 48);
            ext[off..off + 8].copy_from_slice(&encoded.to_le_bytes());
        }
        if remaining != 0 {
            return Err(FRAME);
        }
        let mut flags = u16::from(self.vdev) | (u16::from(self.tid) << 6);
        // In the ICNSS2 low-latency path POSTPONED denotes a firmware
        // reinjection. Ordinary TX uses an invalid peer ID and clears it.
        if profile == Profile::Ath10k {
            flags |= 1 << 11;
        }
        if self.checksum {
            flags |= 3 << 13;
            ext[12..16].copy_from_slice(&(0x1f_u32 << 16).to_le_bytes());
        }
        let mut command = [0; 20];
        command[0] = wire::TX_FRAME;
        let (packet_type, subtype) = match class {
            Some(c) => (if c.dot3 { 2 } else { 4 }, u8::from(c.enabled) << 4),
            None => (
                self.mode as u8,
                u8::from(self.mode != Encapsulation::Ethernet),
            ),
        };
        command[1] = (packet_type << 5) | self.options.0 | subtype;
        command[2..4].copy_from_slice(&flags.to_le_bytes());
        command[4..6].copy_from_slice(&self.len.to_le_bytes());
        command[6..8].copy_from_slice(&id.to_le_bytes());
        let addr = if management { first.addr } else { descriptor };
        command[8..16].copy_from_slice(&addr.0.to_le_bytes());
        command[16..18].copy_from_slice(&u16::MAX.to_le_bytes());
        command[18..20].copy_from_slice(&self.frequency.unwrap_or(0).to_le_bytes());
        Ok(Submission {
            command,
            extension: ext,
            prefetch,
        })
    }
}

/// Host-side MSDU ownership. `N` static groups of 64 IDs retain
/// out-of-order completions without an allocator.
pub struct Tx<D, const N: usize = GROUPS> {
    bank: D,
    entries: u16,
    tags: [TagSet<u64>; N],
    used: u16,
    group: usize,
}
impl<D: DmaBuffer, const N: usize> Tx<D, N> {
    /// Allocate the tag map over an already mapped extension bank.
    pub fn new(bank: D, entries: u16) -> Result<Self> {
        let count = usize::from(entries);
        if count == 0 || count.div_ceil(64) > N || N > 1024 {
            return Err(Invalid::Ring.into());
        }
        check(&bank, count * EXT_BYTES, 8)?;
        wire::bank(bank.bus_addr(), entries)?;
        let tags =
            core::array::from_fn(|i| TagSet::with_count(count.saturating_sub(i * 64) as u32));
        Ok(Self {
            bank,
            entries,
            tags,
            used: 0,
            group: 0,
        })
    }
    pub(super) fn base(&self) -> BusAddr {
        self.bank.bus_addr()
    }
    /// Extension-bank configuration for the negotiated ABI.
    pub fn command(&self) -> Result<[u8; 64]> {
        wire::bank(self.bank.bus_addr(), self.entries)
    }
    /// Maximum simultaneously owned MSDUs.
    pub const fn entries(&self) -> u16 {
        self.entries
    }
    /// Number of mappings still owned by firmware.
    pub const fn pending(&self) -> u16 {
        self.used
    }
    /// Check whether this ID has an outstanding transfer.
    #[inline]
    pub fn owns(&self, id: u16) -> bool {
        id < self.entries && self.tags[usize::from(id / 64)].is_reserved((id % 64) as u8)
    }
    /// Return the bank after isolation or handoff.
    pub fn into_buffer(self) -> D {
        self.bank
    }

    pub(super) fn prepare(&mut self) {
        let n = usize::from(self.entries) * EXT_BYTES;
        self.bank.zero(0, n);
        self.bank.sync_for_device(0, n);
    }
    #[inline]
    fn reserve(&mut self) -> Result<u16> {
        if self.used == self.entries {
            return Err(BUSY);
        }
        let groups = usize::from(self.entries).div_ceil(64);
        for _ in 0..groups {
            if let Some(bit) = self.tags[self.group].reserve() {
                self.used += 1;
                return Ok((self.group as u16) * 64 + u16::from(bit));
            }
            self.group = (self.group + 1) % groups;
        }
        Err(BUSY)
    }
    #[inline]
    fn release(&mut self, id: u16) {
        self.tags[usize::from(id / 64)].release((id % 64) as u8);
        self.used -= 1;
    }

    /// Write one descriptor and submit its command and prefetch segment
    /// together. A rejected command refunds its MSDU ID.
    #[inline]
    pub fn submit(
        &mut self,
        h: &(impl Barrier + ?Sized),
        packet: Packet<'_>,
        send: impl FnOnce(&[u8; 20], Segment) -> Result<()>,
    ) -> Result<u16> {
        self.submit_for(h, Profile::Ath10k, None, packet, send)
    }

    #[inline]
    pub(super) fn submit_for(
        &mut self,
        h: &(impl Barrier + ?Sized),
        profile: Profile,
        class: Option<Classifier>,
        packet: Packet<'_>,
        send: impl FnOnce(&[u8; 20], Segment) -> Result<()>,
    ) -> Result<u16> {
        let id = self.reserve()?;
        let offset = usize::from(id) * EXT_BYTES;
        let result = packet
            .encode_for(profile, class, id, self.bank.bus_addr_at(offset))
            .and_then(|s| {
                self.bank.write_bytes(offset, &s.extension);
                self.bank.sync_for_device(offset, EXT_BYTES);
                h.fence(Fence::DmaWrite);
                send(&s.command, s.prefetch)
            });
        if let Err(e) = result {
            self.release(id);
            return Err(e);
        }
        Ok(id)
    }

    /// Validate a completion batch before releasing any tag or invoking
    /// the first callback. A duplicate, stale, or impossible ID is fatal.
    #[inline]
    pub fn complete(
        &mut self,
        h: &(impl Barrier + ?Sized),
        batch: Completions<'_>,
        mut consume: impl FnMut(Completion),
    ) -> Result<usize> {
        let mut seen = [0u64; N];
        for completion in batch.records() {
            let id = completion.id;
            let word = usize::from(id / 64);
            let bit = 1u64 << (id % 64);
            if !self.owns(id) || seen[word] & bit != 0 {
                return Err(Fault::Tag(id).into());
            }
            seen[word] |= bit;
        }
        h.fence(Fence::DmaRead);
        for completion in batch.records() {
            self.release(completion.id);
            consume(completion);
        }
        Ok(batch.records().len())
    }

    /// After the target has been isolated, report every ID whose packet
    /// requires unmapping and reset the allocator.
    pub fn after_reset(&mut self, mut cancelled: impl FnMut(u16)) {
        for (i, group) in self.tags.iter_mut().enumerate() {
            for bit in group.drain(u64::MAX) {
                cancelled((i as u16) * 64 + u16::from(bit));
            }
        }
        self.used = 0;
        self.group = 0;
    }
}
