//! Packet reassembly from USB transfers: `btusb_recv_intr` (events on the
//! interrupt endpoint), `btusb_recv_bulk` (ACL on the bulk endpoint) and
//! `btusb_recv_isoc` (SCO on the isochronous endpoint) as one pure state
//! machine over a caller-sized frame buffer.
//!
//! A transfer may end in the middle of a packet or hold several packets;
//! [`Reassembler::feed`] takes bytes until one packet completes and says
//! how many it used, so the caller hands the rest back after the packet
//! has been consumed. The bytes come from any [`ByteSource`] (the DMA
//! buffer the transfer landed in), one copy into the frame buffer, as
//! Linux's `skb_put_data`.

use bt_hci::wire::{EVENT_HDR_SIZE, PacketType};
use hw::ByteSource;

/// What [`Reassembler::feed`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Fed {
    /// Every byte given was taken; the packet is not complete yet.
    NeedMore,
    /// A packet is complete: read it with [`Reassembler::frame`], then
    /// [`consume`](Reassembler::consume) it before feeding more.
    Complete,
    /// The header announced more than the frame buffer holds (`-EILSEQ`,
    /// "corrupted event/ACL packet"): the partial packet was dropped and
    /// the rest of the transfer with it.
    Corrupt,
}

/// One endpoint's reassembly state (`data->evt_skb`, `acl_skb`,
/// `sco_skb` with `hci_skb_expect`).
#[derive(Debug, Clone)]
pub struct Reassembler<const N: usize> {
    kind: PacketType,
    buf: [u8; N],
    len: usize,
    expect: usize,
    complete: bool,
    /// Bytes dropped by the "Unexpected continuation" rule.
    pub dropped: u32,
}

impl<const N: usize> Reassembler<N> {
    /// An empty reassembler for `kind` packets (`Event`, `Acl`, `Sco` or
    /// `Iso`). `N` is the frame buffer (`HCI_MAX_EVENT_SIZE`,
    /// `HCI_MAX_FRAME_SIZE`, `HCI_MAX_SCO_SIZE` in Linux).
    #[must_use]
    pub const fn new(kind: PacketType) -> Self {
        Self {
            kind,
            buf: [0; N],
            len: 0,
            expect: 0,
            complete: false,
            dropped: 0,
        }
    }

    /// The packet type it assembles.
    #[inline]
    #[must_use]
    pub const fn kind(&self) -> PacketType {
        self.kind
    }

    /// Bytes of the packet in progress.
    #[inline]
    #[must_use]
    pub const fn pending(&self) -> usize {
        self.len
    }

    /// Is a complete packet waiting to be consumed?
    #[inline]
    #[must_use]
    pub const fn is_complete(&self) -> bool {
        self.complete
    }

    /// The complete packet (header included), if there is one.
    #[inline]
    #[must_use]
    pub fn frame(&self) -> Option<&[u8]> {
        self.complete.then(|| &self.buf[..self.len])
    }

    /// Release the complete packet.
    #[inline]
    pub fn consume(&mut self) {
        if self.complete {
            self.reset();
        }
    }

    /// Drop everything (`btusb_free_frags`).
    #[inline]
    pub fn reset(&mut self) {
        self.len = 0;
        self.expect = 0;
        self.complete = false;
    }

    /// Feed bytes `off..off + len` of `src`. Returns how many were taken
    /// and what happened. Taking stops at the end of a packet. For events,
    /// a remainder shorter than an event header after a complete packet is
    /// dropped and counted ("Unexpected continuation", `btusb_recv_intr`).
    /// Feeding while a complete packet is waiting takes nothing.
    pub fn feed<S: ByteSource + ?Sized>(
        &mut self,
        src: &S,
        off: usize,
        len: usize,
    ) -> (usize, Fed) {
        if self.complete {
            return (0, Fed::Complete);
        }
        let mut used = 0usize;
        while used < len {
            let Some(n) = self.take(src, off + used, len - used) else {
                self.reset();
                return (len, Fed::Corrupt);
            };
            used += n;
            if self.complete {
                let rest = len - used;
                if self.kind == PacketType::Event && rest > 0 && rest < EVENT_HDR_SIZE {
                    self.dropped += rest as u32;
                    used = len;
                }
                return (used, Fed::Complete);
            }
        }
        (used, Fed::NeedMore)
    }

    /// Take the rest of the header or of the payload, as far as the `len`
    /// bytes at `off` have it, and return how much that was. `None` for a
    /// header that announces more than the buffer holds.
    #[inline]
    pub(crate) fn take<S: ByteSource + ?Sized>(
        &mut self,
        src: &S,
        off: usize,
        len: usize,
    ) -> Option<usize> {
        let hdr = self.kind.header_len();
        if self.len == 0 && self.expect == 0 {
            self.expect = hdr;
        }
        let n = self.expect.min(len);
        // `len + expect` never exceeds N: checked when the header completes.
        src.read_into(off, &mut self.buf[self.len..self.len + n]);
        self.len += n;
        self.expect -= n;
        if self.len == hdr && self.expect == 0 {
            let plen = self
                .kind
                .payload_len(&self.buf[..hdr])
                .unwrap_or(usize::MAX);
            if plen > N.saturating_sub(hdr) {
                return None;
            }
            self.expect = plen;
        }
        self.complete = self.expect == 0 && self.len >= hdr;
        Some(n)
    }

    /// Any state between two pieces of a packet.
    #[cfg(kani)]
    pub(crate) fn any(kind: PacketType) -> Self {
        let r = Self {
            kind,
            buf: kani::any(),
            len: kani::any(),
            expect: kani::any(),
            complete: false,
            dropped: kani::any(),
        };
        kani::assume(r.is_valid());
        r
    }

    /// What is there and what is missing make up the header, or header and
    /// announced payload, and fit the buffer. Complete is when nothing of
    /// the latter is missing.
    #[cfg(kani)]
    pub(crate) fn is_valid(&self) -> bool {
        let hdr = self.kind.header_len();
        if self.len < hdr {
            let fresh = self.len == 0 && self.expect == 0;
            return !self.complete && (fresh || self.expect == hdr - self.len);
        }
        let payload = self.kind.payload_len(&self.buf[..hdr]).unwrap();
        self.len <= N
            && self.expect <= N - self.len
            && self.len + self.expect == hdr + payload
            && self.complete == (self.expect == 0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn drain<const N: usize>(r: &mut Reassembler<N>, chunk: &[u8], out: &mut Vec<Vec<u8>>) -> u32 {
        let mut off = 0;
        let mut corrupt = 0;
        while off < chunk.len() {
            let (n, f) = r.feed(chunk, off, chunk.len() - off);
            off += n;
            match f {
                Fed::Complete => {
                    out.push(r.frame().unwrap().to_vec());
                    r.consume();
                }
                Fed::Corrupt => corrupt += 1,
                Fed::NeedMore => assert_eq!(off, chunk.len()),
            }
        }
        corrupt
    }

    #[test]
    fn event_split_and_coalesced() {
        let mut r: Reassembler<260> = Reassembler::new(PacketType::Event);
        let mut out = Vec::new();
        // Command Complete split over three transfers.
        drain(&mut r, &[0x0e], &mut out);
        drain(&mut r, &[0x04, 0x01], &mut out);
        assert!(out.is_empty() && r.pending() == 3);
        drain(&mut r, &[0x03, 0x0c, 0x00], &mut out);
        assert_eq!(out, [std::vec![0x0e, 4, 1, 3, 0x0c, 0]]);
        // Two events in one transfer, then a 1-byte stray tail is dropped.
        out.clear();
        drain(
            &mut r,
            &[0x10, 1, 0x42, 0x0f, 4, 0, 1, 1, 4, 0xaa],
            &mut out,
        );
        assert_eq!(out.len(), 2);
        assert_eq!(r.dropped, 1);
        assert_eq!(r.pending(), 0);
    }

    #[test]
    fn oversized_acl_is_corrupt() {
        let mut r: Reassembler<64> = Reassembler::new(PacketType::Acl);
        let mut out = Vec::new();
        assert_eq!(drain(&mut r, &[1, 0x20, 61, 0, 9, 9], &mut out), 1);
        assert!(out.is_empty() && r.pending() == 0);
        // Exactly the largest that fits.
        let mut p = std::vec![1, 0x20, 60, 0];
        p.extend_from_slice(&[7; 60]);
        drain(&mut r, &p, &mut out);
        assert_eq!(out[0].len(), 64);
        // An empty ACL packet completes on its header.
        out.clear();
        drain(&mut r, &[1, 0x20, 0, 0], &mut out);
        assert_eq!(out, [std::vec![1, 0x20, 0, 0]]);
    }

    #[test]
    fn complete_frame_blocks_feeding() {
        let mut r: Reassembler<16> = Reassembler::new(PacketType::Event);
        assert_eq!(
            r.feed(&[0x10u8, 1, 7, 0x10, 0][..], 0, 5),
            (3, Fed::Complete)
        );
        assert_eq!(r.feed(&[0x10u8, 1, 7][..], 0, 3), (0, Fed::Complete));
        r.consume();
        assert_eq!(r.feed(&[0x10u8][..], 0, 1), (1, Fed::NeedMore));
    }

    fn acl_packets() -> impl Strategy<Value = Vec<Vec<u8>>> {
        proptest::collection::vec(
            (0u16..0x0eff, proptest::collection::vec(any::<u8>(), 0..100)).prop_map(|(h, d)| {
                let mut p = Vec::new();
                p.extend_from_slice(&(h | 0x2000).to_le_bytes());
                p.extend_from_slice(&(d.len() as u16).to_le_bytes());
                p.extend_from_slice(&d);
                p
            }),
            0..12,
        )
    }

    proptest! {
        /// Any split of a stream of ACL packets into transfers reassembles
        /// to the same packets.
        #[test]
        fn acl_any_split(pkts in acl_packets(), cuts in proptest::collection::vec(1usize..64, 0..40)) {
            let stream: Vec<u8> = pkts.concat();
            let mut r: Reassembler<128> = Reassembler::new(PacketType::Acl);
            let mut out = Vec::new();
            let mut pos = 0;
            for c in cuts.iter().cycle().take(cuts.len().max(1) * 1000) {
                if pos >= stream.len() { break; }
                let end = (pos + c).min(stream.len());
                drain(&mut r, &stream[pos..end], &mut out);
                pos = end;
            }
            if pos < stream.len() { drain(&mut r, &stream[pos..], &mut out); }
            prop_assert_eq!(out, pkts);
            prop_assert_eq!(r.pending(), 0);
        }

        /// Events delivered one per transfer, or split at any point,
        /// come out whole.
        #[test]
        fn event_split_anywhere(code in any::<u8>(), body in proptest::collection::vec(any::<u8>(), 0..255), cut in 0usize..260) {
            let mut e = std::vec![code, body.len() as u8];
            e.extend_from_slice(&body);
            let cut = cut.min(e.len());
            let mut r: Reassembler<260> = Reassembler::new(PacketType::Event);
            let mut out = Vec::new();
            drain(&mut r, &e[..cut], &mut out);
            drain(&mut r, &e[cut..], &mut out);
            prop_assert_eq!(out, std::vec![e]);
        }

        /// Arbitrary bytes never panic and never leave more pending than
        /// the buffer holds.
        #[test]
        fn garbage_total(kind in 2u8..6, bytes in proptest::collection::vec(any::<u8>(), 0..400)) {
            let kind = PacketType::from_u8(kind).unwrap();
            let mut r: Reassembler<64> = Reassembler::new(kind);
            let mut out = Vec::new();
            drain(&mut r, &bytes, &mut out);
            prop_assert!(r.pending() <= 64);
            for f in out { prop_assert!(f.len() <= 64); }
        }
    }
}
