//! The transmit aggregator: Linux `cdc_ncm_fill_tx_frame` (with
//! `cdc_ncm_ndp16`/`32` and `cdc_ncm_align_tail`) over a caller-owned
//! NTB buffer.
//!
//! Frames are copied into the NTB as Linux copies skbs into `skb_out`;
//! the caller owns the buffer (at least `tx_max` bytes of DMA memory) and
//! rotates several so one fills while others are on the bus. The layout
//! is Linux's: the NTH, the NDP (reserved at its full `max_ndp_size`
//! after the NTH, or appended after the datagrams with
//! [`NcmFlags::NDP_TO_END`](crate::NcmFlags::NDP_TO_END)), each datagram
//! at `ALIGN(len, wNdpOutDivisor) + remainder`, every gap zeroed, and the
//! short-packet rule at the end (pad a large NTB to `tx_max`, else add a
//! byte so it does not end on a packet boundary, else a ZLP with
//! `FLAG_SEND_ZLP`).
//!
//! Linux's coalescing timer is the caller's: [`TxAggregator::push`] says
//! when the NTB must go (`ready`), and between frames the caller decides
//! (Linux waits `Timeouts::tx_timer`, 400 µs) and calls
//! [`TxAggregator::finish`].
//!
//! Sync, `#[inline]`, no waiting, no formatting.

use hw::{DmaBuffer, Segment};

use crate::error::Invalid;
use crate::negotiate::{Limits, MAX_NDP_BYTES};
use crate::wire::ntb::{Dpe, NdpHeader, NtbFormat, Nth, align_pad};

/// The negotiated tx parameters (what `struct cdc_ncm_ctx` keeps for the
/// tx path). Built by [`Ncm::bind`](crate::Ncm::bind).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TxParams {
    /// NTB16 or NTB32.
    pub format: NtbFormat,
    /// `ctx->tx_max` (= `tx_curr_size`): the NTB size, pad byte included.
    pub tx_max: u32,
    /// `ctx->tx_max_datagrams`.
    pub max_datagrams: u16,
    /// `ctx->tx_modulus` (power of two, at least 4).
    pub modulus: u16,
    /// `ctx->tx_remainder` (below `modulus`).
    pub remainder: u16,
    /// `ctx->tx_ndp_modulus` (power of two, at least 4).
    pub ndp_modulus: u16,
    /// `ctx->max_ndp_size`.
    pub max_ndp_size: u32,
    /// `ctx->min_tx_pkt`.
    pub min_tx_pkt: u32,
    /// The bulk OUT endpoint's max packet size (`dev->maxpacket`).
    pub maxpacket: u16,
    /// `CDC_NCM_FLAG_NDP_TO_END`.
    pub ndp_to_end: bool,
    /// `FLAG_SEND_ZLP`.
    pub send_zlp: bool,
}

impl TxParams {
    /// Check the invariants the aggregator relies on: moduli are powers
    /// of two of at least 4 and below `tx_max`, the remainder is below
    /// the divisor, the NDP is the size `max_datagrams` needs and fits
    /// this crate's table, `tx_max` fits the format, the max packet size
    /// is non-zero.
    pub fn validate(&self, lim: &Limits) -> Result<(), Invalid> {
        let ok = self.modulus >= 4
            && self.modulus.is_power_of_two()
            && self.ndp_modulus >= 4
            && self.ndp_modulus.is_power_of_two()
            && u32::from(self.modulus) < self.tx_max
            && u32::from(self.ndp_modulus) < self.tx_max
            && self.remainder < self.modulus
            && self.max_datagrams >= 1
            && self.max_datagrams <= lim.dpt_datagrams_max.min(40)
            && self.max_ndp_size == self.format.ndp_length(usize::from(self.max_datagrams)) as u32
            && self.tx_max <= self.format.max_block_length()
            && self.tx_max <= 0x0100_0000
            && (self.format.nth_size() as u32) < self.tx_max
            && self.maxpacket != 0;
        if ok { Ok(()) } else { Err(Invalid::Params) }
    }
}

/// What [`TxAggregator::push`] did with a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Push {
    /// Copied into the NTB. `ready`: the NTB holds `max_datagrams` and
    /// must be finished before the next push (Linux `ready2send`,
    /// `tx_reason_max_datagram`).
    Queued {
        /// The NTB is full by count.
        ready: bool,
    },
    /// No room in this NTB, which is unchanged: finish it, then push the
    /// frame again into the next one (Linux keeps it as `tx_rem_skb`; `tx_reason_ntb_full`).
    Full,
    /// The frame cannot fit even an empty NTB, and is gone ("won't fit, MTU problem?",
    /// `tx_dropped`).
    Dropped,
    /// The buffer is shorter than `tx_max`.
    BufferTooSmall,
}

/// A finished NTB to hand to the bulk OUT endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Ntb {
    /// The bytes to send.
    pub segment: Segment,
    /// Send it with `URB_ZERO_PACKET` (`usb::TransferFlags::ZERO_PACKET`,
    /// which [`Ncm::transmit`](crate::Ncm::transmit) sets): `FLAG_SEND_ZLP`
    /// and a length that is a multiple of the max packet size, so the host
    /// ends the transfer with a zero-length packet.
    pub zlp: bool,
    /// Datagrams in it.
    pub datagrams: u16,
    /// Its `wSequence`.
    pub sequence: u16,
}

/// Counters (`cdc_ncm_ctx` statistics and `tx_dropped`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct TxStats {
    /// NTBs finished (`tx_ntbs`).
    pub ntbs: u64,
    /// Framing bytes sent (`tx_overhead`).
    pub overhead: u64,
    /// Datagrams queued.
    pub datagrams: u64,
    /// Frames refused because they could not fit an empty NTB.
    pub dropped: u64,
    /// `tx_reason_ntb_full`.
    pub reason_ntb_full: u64,
    /// `tx_reason_max_datagram`.
    pub reason_max_datagram: u64,
}

/// The NTB being filled (`ctx->tx_curr_skb` and friends).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxAggregator {
    p: TxParams,
    /// `ctx->tx_seq`: the next NTB's sequence number.
    seq: u16,
    /// An NTB is open.
    open: bool,
    /// Its sequence number.
    cur_seq: u16,
    /// `skb_out->len`.
    len: u32,
    /// `ctx->tx_curr_frame_num`.
    n: u16,
    /// The NDP exists (reserved, or the delayed one has its signature).
    ndp: bool,
    /// Where the NDP is (reserved mode).
    ndp_at: u32,
    /// The entries, written out at `finish`.
    dpe: [Dpe; 40],
    /// `ctx->tx_curr_frame_payload`.
    payload: u32,
    stats: TxStats,
}

impl TxAggregator {
    /// An aggregator for `p` (see [`TxParams::validate`]).
    pub fn new(p: TxParams, lim: &Limits) -> Result<Self, Invalid> {
        p.validate(lim)?;
        Ok(Self {
            p,
            seq: 0,
            open: false,
            cur_seq: 0,
            len: 0,
            n: 0,
            ndp: false,
            ndp_at: 0,
            dpe: [Dpe::NULL; 40],
            payload: 0,
            stats: TxStats::default(),
        })
    }

    /// The parameters.
    #[inline]
    #[must_use]
    pub const fn params(&self) -> &TxParams {
        &self.p
    }
    /// Bytes an NTB buffer needs.
    #[inline]
    #[must_use]
    pub const fn buffer_len(&self) -> usize {
        self.p.tx_max as usize
    }
    /// Datagrams in the open NTB.
    #[inline]
    #[must_use]
    pub const fn pending(&self) -> u16 {
        self.n
    }
    /// Bytes in the open NTB so far (0 when none is open).
    #[inline]
    #[must_use]
    pub const fn len(&self) -> u32 {
        if self.open { self.len } else { 0 }
    }
    /// Nothing queued.
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.n == 0
    }
    /// Counters.
    #[inline]
    #[must_use]
    pub const fn stats(&self) -> &TxStats {
        &self.stats
    }
    /// Should a caller with `n` frames queued and a fired timer re-arm
    /// it rather than send (Linux's `tx_timer_pending` rule)? Returns the
    /// number of re-arms: `tx_timer_pending` below
    /// `restart_timer_datagrams` frames, else 0.
    #[inline]
    #[must_use]
    pub const fn timer_rearms(&self, lim: &Limits) -> u8 {
        if self.n > 0 && self.n < lim.restart_timer_datagrams {
            lim.tx_timer_pending
        } else {
            0
        }
    }

    /// `cdc_ncm_align_tail`: zero-pad to the next `modulus`/`remainder`
    /// boundary, capped at `max`.
    #[inline(always)]
    fn pad<D: DmaBuffer>(&mut self, buf: &mut D, modulus: u16, remainder: u16, max: u32) {
        let pad = align_pad(self.len, u32::from(modulus), u32::from(remainder), max);
        self.zero(buf, pad);
    }

    /// Append `n` zero bytes.
    #[inline(always)]
    fn zero<D: DmaBuffer>(&mut self, buf: &mut D, n: u32) {
        if n != 0 {
            buf.zero(self.len as usize, n as usize);
            self.len += n;
        }
    }

    /// Copy `frame` into the NTB in `buf` (`cdc_ncm_fill_tx_frame` for one
    /// skb). `buf` must be the same buffer for every push of one NTB and
    /// at least [`buffer_len`](Self::buffer_len) bytes.
    ///
    /// A frame that is not queued leaves no trace in the NTB. Linux aligns
    /// the end of the NTB before it looks for room, and keeps the padding.
    /// It then sends the NTB in the same call, but here the caller may push
    /// again, and the padding of many refused frames would add up.
    #[inline]
    pub fn push<D: DmaBuffer>(&mut self, buf: &mut D, frame: &[u8]) -> Push {
        let p = self.p;
        if buf.len() < p.tx_max as usize {
            return Push::BufferTooSmall;
        }
        if !self.open {
            self.open = true;
            self.cur_seq = self.seq;
            self.seq = self.seq.wrapping_add(1);
            self.len = p.format.nth_size() as u32;
            self.n = 0;
            self.ndp = false;
            self.ndp_at = 0;
            self.payload = 0;
        }
        if self.n >= p.max_datagrams {
            return Push::Full;
        }
        let max = p.tx_max;
        // A frame longer than the NTB can never fit; keep the arithmetic in u32.
        let flen = if frame.len() > max as usize {
            max + 1
        } else {
            frame.len() as u32
        };
        let delayed = if p.ndp_to_end {
            p.max_ndp_size
                + u32::from(p.ndp_modulus).max(u32::from(p.modulus) + u32::from(p.remainder))
                - 1
        } else {
            0
        };
        // cdc_ncm_ndp16/32: find or create the one NDP. Nothing is changed
        // until the frame is known to fit.
        let (mut ndp, mut ndp_at, mut ndp_pad, mut at) = (self.ndp, self.ndp_at, 0, self.len);
        if !ndp {
            if !p.ndp_to_end {
                ndp_pad = align_pad(at, u32::from(p.ndp_modulus), 0, max);
                at += ndp_pad;
            }
            let reserve = u64::from(flen) + u64::from(p.modulus) + u64::from(p.remainder);
            if u64::from(at) + reserve + u64::from(p.max_ndp_size) <= u64::from(max) {
                ndp = true;
                if !p.ndp_to_end {
                    ndp_at = at;
                    at += p.max_ndp_size;
                }
            }
        }
        // Align the beginning of the frame.
        let pad = align_pad(at, u32::from(p.modulus), u32::from(p.remainder), max);
        if !ndp || u64::from(at + pad) + u64::from(flen) + u64::from(delayed) > u64::from(max) {
            if self.n == 0 {
                self.stats.dropped += 1;
                return Push::Dropped;
            }
            self.stats.reason_ntb_full += 1;
            return Push::Full;
        }
        self.zero(buf, ndp_pad);
        (self.ndp, self.ndp_at, self.len) = (ndp, ndp_at, at);
        self.zero(buf, pad);
        self.dpe[usize::from(self.n)] = Dpe {
            index: self.len,
            length: flen,
        };
        buf.write_bytes(self.len as usize, frame);
        self.len += flen;
        self.n += 1;
        self.payload += flen;
        self.stats.datagrams += 1;
        let ready = self.n >= p.max_datagrams;
        if ready {
            self.stats.reason_max_datagram += 1;
        }
        Push::Queued { ready }
    }

    /// Close the NTB (`cdc_ncm_fill_tx_frame` with nothing left to add):
    /// place the NDP, apply the short-packet rule, write the NTH and make
    /// the bytes visible to the device. `None` when no datagram is queued
    /// (Linux keeps an empty NTB open).
    #[inline]
    pub fn finish<D: DmaBuffer>(&mut self, buf: &mut D) -> Option<Ntb> {
        if !self.open || self.n == 0 || buf.len() < self.p.tx_max as usize {
            return None;
        }
        let p = self.p;
        let f = p.format;
        let max = p.tx_max;
        if p.ndp_to_end {
            self.pad(buf, p.ndp_modulus, 0, max - p.max_ndp_size);
            self.ndp_at = self.len;
            self.len += p.max_ndp_size;
        }
        // The NDP: header, entries, the null entry and the unused tail of
        // the reservation, all in one write.
        let mut ndp = [0u8; MAX_NDP_BYTES];
        let hdr = NdpHeader {
            signature: f.ndp_nocrc_sign(),
            length: f.ndp_length(usize::from(self.n)) as u16,
            next_index: 0,
        };
        ndp[..f.ndp_size()].copy_from_slice(&hdr.to_bytes(f)[..f.ndp_size()]);
        let mut at = f.ndp_size();
        for e in &self.dpe[..usize::from(self.n)] {
            ndp[at..at + f.dpe_size()].copy_from_slice(&e.to_bytes(f)[..f.dpe_size()]);
            at += f.dpe_size();
        }
        buf.write_bytes(self.ndp_at as usize, &ndp[..p.max_ndp_size as usize]);

        // Short-packet rule.
        let mp = u32::from(p.maxpacket);
        if !p.send_zlp && self.len > p.min_tx_pkt {
            buf.zero(self.len as usize, (max - self.len) as usize);
            self.len = max;
        } else if self.len < max && self.len.is_multiple_of(mp) {
            buf.write_u8(self.len as usize, 0);
            self.len += 1;
        }
        let nth = Nth::new(f, self.cur_seq, self.len, self.ndp_at);
        buf.write_bytes(0, &nth.to_bytes(f)[..f.nth_size()]);
        buf.sync_for_device(0, self.len as usize);

        let ntb = Ntb {
            segment: Segment::new(buf.bus_addr(), self.len),
            zlp: p.send_zlp && self.len.is_multiple_of(mp),
            datagrams: self.n,
            sequence: self.cur_seq,
        };
        self.stats.ntbs += 1;
        self.stats.overhead += u64::from(self.len - self.payload);
        self.open = false;
        self.n = 0;
        Some(ntb)
    }

    /// Drop the open NTB (`usbnet_stop` frees `tx_curr_skb`).
    #[inline]
    pub fn reset(&mut self) {
        self.open = false;
        self.n = 0;
    }
}

#[cfg(kani)]
impl TxAggregator {
    /// Any state between two calls: all that [`Self::is_valid`] allows.
    pub(crate) fn any(p: TxParams, lim: &Limits) -> Self {
        let count = || u64::from(kani::any::<u32>());
        let mut tx = Self::new(p, lim).unwrap();
        assert!(tx.is_valid());
        tx.seq = kani::any();
        tx.open = kani::any();
        tx.cur_seq = kani::any();
        tx.len = kani::any();
        tx.n = kani::any();
        tx.ndp = kani::any();
        tx.ndp_at = kani::any();
        for e in 0..usize::from(p.max_datagrams) {
            tx.dpe[e] = Dpe {
                index: kani::any(),
                length: kani::any(),
            };
        }
        tx.payload = kani::any();
        tx.stats = TxStats {
            ntbs: count(),
            overhead: count(),
            datagrams: count(),
            dropped: count(),
            reason_ntb_full: count(),
            reason_max_datagram: count(),
        };
        tx
    }

    /// What holds between two calls. There is room for the NDP and all
    /// padding before it.
    pub(crate) fn is_valid(&self) -> bool {
        let (p, nth) = (&self.p, self.p.format.nth_size() as u32);
        let pad = u32::from(p.ndp_modulus.max(p.modulus + p.remainder)) - 1;
        let end = |at: u32, len: u32| u64::from(at) + u64::from(len);
        !self.open
            || end(self.payload, nth) <= self.len.into()
                && self.len <= p.tx_max
                && self.n <= p.max_datagrams
                && (self.n == 0 || self.ndp)
                && if p.ndp_to_end {
                    self.n == 0 || end(self.len, p.max_ndp_size + pad) <= p.tx_max.into()
                } else {
                    !self.ndp
                        || self.ndp_at >= nth && end(self.ndp_at, p.max_ndp_size) <= self.len.into()
                }
    }

    /// Is the same NTB open as in `old`, with nothing changed? There are two
    /// entries at most, as in [`Self::any`].
    pub(crate) fn same_ntb(&self, old: &Self) -> bool {
        let ntb = |t: &Self| (t.open, t.cur_seq, t.len, t.n, t.ndp, t.ndp_at, t.payload);
        self.open && ntb(self) == ntb(old) && (self.dpe[0], self.dpe[1]) == (old.dpe[0], old.dpe[1])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::ntb::{NDP16_NOCRC_SIGN, NTH16_SIGN};
    use hw::BusAddr;
    use hw::dma::HostDma;
    use std::vec;

    fn params() -> TxParams {
        TxParams {
            format: NtbFormat::Ntb16,
            tx_max: 16385,
            max_datagrams: 40,
            modulus: 4,
            remainder: 2,
            ndp_modulus: 4,
            max_ndp_size: 8 + 41 * 4,
            min_tx_pkt: 16385 - 1536,
            maxpacket: 512,
            ndp_to_end: false,
            send_zlp: false,
        }
    }

    #[test]
    fn layout_matches_linux() {
        let mut buf = HostDma::new(vec![0xaau8; 16385], BusAddr(0x1000));
        let mut tx = TxAggregator::new(params(), &Limits::LINUX).unwrap();
        assert_eq!(tx.push(&mut buf, &[1u8; 60]), Push::Queued { ready: false });
        assert_eq!(tx.push(&mut buf, &[2u8; 61]), Push::Queued { ready: false });
        let ntb = tx.finish(&mut buf).unwrap();
        let b = buf.bytes();
        // NTH16 then the NDP at 12 (aligned to 4), 8 + 41 * 4 = 172 bytes reserved.
        assert_eq!(u32::from_le_bytes(b[0..4].try_into().unwrap()), NTH16_SIGN);
        assert_eq!(u16::from_le_bytes([b[10], b[11]]), 12);
        assert_eq!(
            u32::from_le_bytes(b[12..16].try_into().unwrap()),
            NDP16_NOCRC_SIGN
        );
        assert_eq!(u16::from_le_bytes([b[16], b[17]]), 8 + 3 * 4);
        // First datagram at ALIGN(184, 4) + 2 = 186.
        assert_eq!(u16::from_le_bytes([b[20], b[21]]), 186);
        assert_eq!(u16::from_le_bytes([b[22], b[23]]), 60);
        // Second at ALIGN(246, 4) + 2 = 250.
        assert_eq!(u16::from_le_bytes([b[24], b[25]]), 250);
        // Null entry and zeroed padding.
        assert_eq!(&b[28..32], &[0, 0, 0, 0]);
        assert_eq!(&b[184..186], &[0, 0]);
        assert_eq!(&b[186..246], &[1u8; 60][..]);
        // A small NTB: 311 bytes, not on a packet boundary, sent as is.
        assert_eq!(ntb.segment.len, 250 + 61);
        assert_eq!(u16::from_le_bytes([b[8], b[9]]), 311);
        assert!(!ntb.zlp);
        assert_eq!(ntb.sequence, 0);
        assert_eq!(tx.stats().ntbs, 1);
    }

    #[test]
    fn large_ntb_padded_to_tx_max() {
        let mut buf = HostDma::new(vec![0u8; 16385], BusAddr(0));
        let mut tx = TxAggregator::new(params(), &Limits::LINUX).unwrap();
        let mut queued = 0;
        loop {
            match tx.push(&mut buf, &[7u8; 1514]) {
                Push::Queued { .. } => queued += 1,
                Push::Full => break,
                p => panic!("{p:?}"),
            }
        }
        assert_eq!(queued, 10);
        let ntb = tx.finish(&mut buf).unwrap();
        assert_eq!(ntb.segment.len, 16385);
        assert_eq!(tx.stats().reason_ntb_full, 1);
        // The next NTB gets the next sequence number.
        assert_eq!(
            tx.push(&mut buf, &[7u8; 1514]),
            Push::Queued { ready: false }
        );
        assert_eq!(tx.finish(&mut buf).unwrap().sequence, 1);
    }

    #[test]
    fn boundary_byte_and_zlp() {
        let mut p = params();
        p.maxpacket = 64;
        p.remainder = 0;
        let mut buf = HostDma::new(vec![0u8; 16385], BusAddr(0));
        let mut tx = TxAggregator::new(p, &Limits::LINUX).unwrap();
        // NTH 12 + NDP 172 = 184; a 72-byte frame ends at 256 = 4 * 64.
        tx.push(&mut buf, &[1u8; 72]);
        let ntb = tx.finish(&mut buf).unwrap();
        assert_eq!(ntb.segment.len, 257);
        assert!(!ntb.zlp);
        // FLAG_SEND_ZLP still gets the extra byte below tx_max...
        p.send_zlp = true;
        let mut tx = TxAggregator::new(p, &Limits::LINUX).unwrap();
        tx.push(&mut buf, &[1u8; 72]);
        let ntb = tx.finish(&mut buf).unwrap();
        assert_eq!(ntb.segment.len, 257);
        assert!(!ntb.zlp);
        // ...and a ZLP when the NTB ends exactly at a packet-aligned tx_max.
        p.tx_max = 2048;
        p.min_tx_pkt = 512;
        let mut tx = TxAggregator::new(p, &Limits::LINUX).unwrap();
        // (The first frame reserves the NDP with Linux's divisor slack.)
        assert_eq!(tx.push(&mut buf, &[1u8; 72]), Push::Queued { ready: false });
        assert_eq!(
            tx.push(&mut buf, &[1u8; 2048 - 256]),
            Push::Queued { ready: false }
        );
        let ntb = tx.finish(&mut buf).unwrap();
        assert_eq!(ntb.segment.len, 2048);
        assert!(ntb.zlp);
    }

    #[test]
    fn drops_oversized_and_refuses_small_buffers() {
        let mut buf = HostDma::new(vec![0u8; 16385], BusAddr(0));
        let mut tx = TxAggregator::new(params(), &Limits::LINUX).unwrap();
        assert_eq!(tx.push(&mut buf, &vec![0u8; 17000]), Push::Dropped);
        assert_eq!(tx.finish(&mut buf), None);
        let mut small = HostDma::new(vec![0u8; 100], BusAddr(0));
        assert_eq!(tx.push(&mut small, &[0u8; 60]), Push::BufferTooSmall);
        let mut bad = params();
        bad.modulus = 6;
        assert_eq!(TxAggregator::new(bad, &Limits::LINUX), Err(Invalid::Params));
    }

    /// Padding for each refused frame used to use up the room for the NDP.
    #[test]
    fn a_refused_frame_changes_nothing() {
        for ndp_to_end in [false, true] {
            let mut p = params();
            p.ndp_to_end = ndp_to_end;
            let mut buf = HostDma::new(vec![0xaau8; 16385], BusAddr(0));
            let mut tx = TxAggregator::new(p, &Limits::LINUX).unwrap();
            // Dropped frames take no room either.
            for _ in 0..5000 {
                assert_eq!(tx.push(&mut buf, &[0u8; 16384]), Push::Dropped);
            }
            assert_eq!(tx.len(), 12);
            while tx.push(&mut buf, &[7u8; 1514]) != Push::Full {}
            assert_eq!(tx.pending(), 10);
            let (len, bytes) = (tx.len(), buf.bytes().to_vec());
            for _ in 0..5000 {
                assert_eq!(tx.push(&mut buf, &[7u8; 1514]), Push::Full);
            }
            assert_eq!((tx.len(), buf.bytes()), (len, &bytes[..]));
            let ntb = tx.finish(&mut buf).unwrap();
            assert_eq!((ntb.segment.len, ntb.datagrams), (16385, 10));
        }
    }

    #[test]
    fn ndp_to_end() {
        let mut p = params();
        p.ndp_to_end = true;
        let mut buf = HostDma::new(vec![0u8; 16385], BusAddr(0));
        let mut tx = TxAggregator::new(p, &Limits::LINUX).unwrap();
        tx.push(&mut buf, &[3u8; 100]);
        let ntb = tx.finish(&mut buf).unwrap();
        let b = buf.bytes();
        // The datagram follows the NTH directly: ALIGN(12, 4) + 2 = 14.
        let ndp = usize::from(u16::from_le_bytes([b[10], b[11]]));
        assert_eq!(ndp, 116);
        assert_eq!(u16::from_le_bytes([b[ndp + 8], b[ndp + 9]]), 14);
        assert_eq!(ntb.segment.len, 116 + 172);
    }
}
