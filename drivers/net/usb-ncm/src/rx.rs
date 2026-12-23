//! The receive parser: Linux `cdc_ncm_rx_fixup` with
//! `cdc_ncm_rx_verify_nth16`/`32` and `cdc_ncm_rx_verify_ndp16`/`32`,
//! yielding each datagram's `(offset, len)` inside the NTB instead of
//! copying it into a fresh skb.
//!
//! The parser reads through [`ByteSource`], so it runs over a
//! [`DmaBuffer`] (via [`DmaBytes`])
//! or a `&[u8]`. Every check of Linux's is kept, with its outcome:
//!
//! * NTH: shorter than NTH + NDP header, wrong signature, `wBlockLength`
//!   above `rx_max` → the NTB is rejected ([`RxError`]); a sequence
//!   number that is not the previous one plus one is counted
//!   ("sequence number glitch") and accepted.
//! * NDP: header past the end, `wLength` below the minimum, entries past
//!   the end → parsing stops with an error (frames already yielded stay
//!   yielded, as Linux has already passed them up); a wrong signature →
//!   this NDP is skipped and the chain followed.
//! * Entry: a null entry ends the table; an entry whose datagram runs
//!   past the end, is longer than `rx_max` or shorter than an Ethernet
//!   header ends the table ("invalid frame detected (ignored)").
//! * Chain: at most `1 + rx_ndp_loops` NDPs per NTB (Linux's `loopcount`).
//!
//! Sync, `#[inline]`, no waiting, no formatting.

use hw::{Barrier, ByteSource, DmaBuffer, DmaBytes, Fence};

use crate::wire::ntb::{Dpe, ETH_HLEN, NdpHeader, NtbFormat, Nth};

/// Why an NTB was rejected (Linux `cdc_ncm_rx_fixup` returning 0,
/// counted in `rx_errors`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RxError {
    /// Shorter than an NTH plus an NDP header ("frame too short").
    TooShort,
    /// Not the NTH signature of the negotiated format.
    BadSignature,
    /// `wBlockLength` above `rx_max` ("unsupported NTB block length").
    BlockTooLong,
    /// An NDP header outside the transfer ("invalid NDP offset").
    BadNdpOffset,
    /// An NDP `wLength` below the minimum ("invalid DPT length").
    BadNdpLength,
    /// An NDP whose entries run past the transfer ("Invalid nframes").
    BadFrameCount,
}

/// One datagram inside the NTB.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Datagram {
    /// Offset from the start of the NTB buffer.
    pub offset: u32,
    /// Length in bytes (at least an Ethernet header).
    pub len: u32,
}

/// Counters (`cdc_ncm_ctx` rx statistics plus the debug messages Linux
/// prints, counted).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct RxStats {
    /// NTBs parsed to the end (`rx_ntbs`).
    pub ntbs: u64,
    /// Framing bytes received (`rx_overhead`).
    pub overhead: u64,
    /// Datagrams yielded.
    pub datagrams: u64,
    /// NTBs rejected or cut short by an error (`rx_errors`).
    pub errors: u64,
    /// NDPs skipped: wrong signature, or an empty table.
    pub bad_ndps: u64,
    /// Tables ended early by an invalid entry.
    pub bad_datagrams: u64,
    /// "sequence number glitch".
    pub sequence_glitches: u64,
}

/// The receive side's state (`ctx->rx_max`, `ctx->rx_seq`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxParser {
    format: NtbFormat,
    rx_max: u32,
    ndp_loops: u16,
    seq: u16,
    stats: RxStats,
}

/// `src` cut to the transfer's actual length.
#[derive(Debug, Clone, Copy)]
struct Bounded<B> {
    src: B,
    len: usize,
}

impl<B: ByteSource> ByteSource for Bounded<B> {
    #[inline]
    fn len(&self) -> usize {
        self.len
    }
    #[inline]
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        self.src.read_into(offset, dst);
    }
}

impl RxParser {
    /// A parser for `format` accepting NTBs and datagrams up to
    /// `rx_max`, following at most `ndp_loops` chained NDPs after the
    /// first (`Limits::rx_ndp_loops`, 50).
    #[must_use]
    pub const fn new(format: NtbFormat, rx_max: u32, ndp_loops: u16) -> Self {
        Self {
            format,
            rx_max,
            ndp_loops,
            seq: 0,
            stats: RxStats {
                ntbs: 0,
                overhead: 0,
                datagrams: 0,
                errors: 0,
                bad_ndps: 0,
                bad_datagrams: 0,
                sequence_glitches: 0,
            },
        }
    }
    /// The format.
    #[inline]
    #[must_use]
    pub const fn format(&self) -> NtbFormat {
        self.format
    }
    /// `rx_max`: the receive buffer size to post.
    #[inline]
    #[must_use]
    pub const fn rx_max(&self) -> u32 {
        self.rx_max
    }
    /// The last `wSequence` seen.
    #[inline]
    #[must_use]
    pub const fn sequence(&self) -> u16 {
        self.seq
    }
    /// Counters.
    #[inline]
    #[must_use]
    pub const fn stats(&self) -> &RxStats {
        &self.stats
    }

    /// `cdc_ncm_rx_verify_nth16`/`32`: check the header of the `len`
    /// bytes received and return the first NDP's offset.
    #[inline]
    pub fn verify_nth<B: ByteSource + ?Sized>(
        &mut self,
        src: &B,
        len: usize,
    ) -> Result<u32, RxError> {
        let f = self.format;
        let len = len.min(src.len());
        if len < f.nth_size() + f.ndp_size() {
            return Err(RxError::TooShort);
        }
        let nth = Nth::parse(f, src).ok_or(RxError::TooShort)?;
        if nth.signature != f.nth_sign() {
            return Err(RxError::BadSignature);
        }
        if nth.block_length > self.rx_max {
            return Err(RxError::BlockTooLong);
        }
        let prev = self.seq;
        let cur = nth.sequence;
        // Linux: `rx_seq + 1 != seq && (rx_seq || seq) && !(rx_seq == 0xffff && !seq)`.
        let expected = prev.wrapping_add(1) == cur;
        let both_zero = prev == 0 && cur == 0;
        if !expected && !both_zero {
            self.stats.sequence_glitches += 1;
        }
        self.seq = cur;
        Ok(nth.ndp_index)
    }

    /// Parse the `len` bytes received into `src`: verify the NTH and
    /// return an iterator over the datagrams. An `Err` rejects the NTB
    /// outright; the iterator's [`Datagrams::error`] reports an error
    /// met part-way.
    #[inline]
    pub fn parse<B: ByteSource>(
        &mut self,
        src: B,
        len: usize,
    ) -> Result<Datagrams<'_, B>, RxError> {
        let len = len.min(src.len());
        match self.verify_nth(&src, len) {
            Ok(ndp) => Ok(Datagrams {
                loops: self.ndp_loops,
                parser: self,
                src: Bounded { src, len },
                state: State::Ndp(ndp),
                payload: 0,
                error: None,
            }),
            Err(e) => {
                self.stats.errors += 1;
                Err(e)
            }
        }
    }

    /// Parse a completed receive transfer of `transferred` bytes in `buf`:
    /// make the device's writes visible (`sync_for_cpu`, then
    /// `Fence::DmaRead`) and [`parse`](Self::parse) them in place.
    #[inline]
    pub fn receive<'a, B: Barrier, D: DmaBuffer + ?Sized>(
        &'a mut self,
        hal: &B,
        buf: &'a D,
        transferred: u32,
    ) -> Result<Datagrams<'a, DmaBytes<'a, D>>, RxError> {
        let n = (transferred as usize).min(buf.len());
        buf.sync_for_cpu(0, n);
        hal.fence(Fence::DmaRead);
        self.parse(DmaBytes(buf), n)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// Verify the NDP at this offset.
    Ndp(u32),
    /// Walking a table: header offset, entries, next entry, next NDP.
    Table {
        at: usize,
        frames: usize,
        x: usize,
        next: u32,
    },
    Done,
}

/// The datagrams of one NTB, in table order.
#[derive(Debug)]
pub struct Datagrams<'a, B> {
    parser: &'a mut RxParser,
    src: Bounded<B>,
    state: State,
    loops: u16,
    payload: u64,
    error: Option<RxError>,
}

impl<B: ByteSource> Datagrams<'_, B> {
    /// The error that ended parsing early, once the iterator is exhausted.
    #[inline]
    #[must_use]
    pub const fn error(&self) -> Option<RxError> {
        self.error
    }

    #[inline]
    fn fail(&mut self, e: RxError) {
        self.error = Some(e);
        self.parser.stats.errors += 1;
        self.state = State::Done;
    }

    /// `err_ndp:` follow the chain or finish.
    #[inline]
    fn after_table(&mut self, next: u32) {
        if next != 0 && self.loops > 0 {
            self.loops -= 1;
            self.state = State::Ndp(next);
        } else {
            let s = &mut self.parser.stats;
            s.ntbs += 1;
            s.overhead += (self.src.len as u64).saturating_sub(self.payload);
            self.state = State::Done;
        }
    }

    /// Look at one NDP header or one table entry: `Some` if that was a
    /// datagram.
    #[inline]
    fn step(&mut self) -> Option<Datagram> {
        let f = self.parser.format;
        match self.state {
            State::Done => None,
            State::Ndp(off) => {
                // cdc_ncm_rx_verify_ndp16/32.
                let at = off as usize;
                let Some(h) = NdpHeader::parse(f, &self.src, at) else {
                    self.fail(RxError::BadNdpOffset);
                    return None;
                };
                let Some(frames) = h.frames(f) else {
                    self.fail(RxError::BadNdpLength);
                    return None;
                };
                // `ndpoffset + struct_size(ndp, dpe, nframes) > skb_in->len`.
                if at + f.ndp_size() + frames * f.dpe_size() > self.src.len {
                    self.fail(RxError::BadFrameCount);
                    return None;
                }
                if h.signature != f.ndp_nocrc_sign() {
                    self.parser.stats.bad_ndps += 1;
                    self.after_table(h.next_index);
                    return None;
                }
                self.state = State::Table {
                    at,
                    frames,
                    x: 0,
                    next: h.next_index,
                };
                None
            }
            State::Table {
                at,
                frames,
                x,
                next,
            } => {
                if x >= frames {
                    self.after_table(next);
                    return None;
                }
                let e = Dpe::parse(f, &self.src, at + f.ndp_size() + x * f.dpe_size())
                    .unwrap_or(Dpe::NULL);
                if e.is_null() {
                    // CDC NCM 3.7: entries after the first null are ignored.
                    if x == 0 {
                        self.parser.stats.bad_ndps += 1;
                    }
                    self.after_table(next);
                    return None;
                }
                let skb_len = self.src.len as u64;
                let (offset, len) = (u64::from(e.index), u64::from(e.length));
                if offset > skb_len
                    || len > skb_len - offset
                    || len > u64::from(self.parser.rx_max)
                    || len < u64::from(ETH_HLEN)
                {
                    self.parser.stats.bad_datagrams += 1;
                    self.after_table(next);
                    return None;
                }
                self.state = State::Table {
                    at,
                    frames,
                    x: x + 1,
                    next,
                };
                self.payload += len;
                self.parser.stats.datagrams += 1;
                Some(Datagram {
                    offset: e.index,
                    len: e.length,
                })
            }
        }
    }
}

#[cfg(kani)]
impl<'a, B: ByteSource> Datagrams<'a, B> {
    /// Any state that parsing `src` can be in.
    pub(crate) fn any(parser: &'a mut RxParser, src: B) -> Self {
        let state = match kani::any::<u8>() {
            0 => State::Done,
            1 => State::Ndp(kani::any()),
            _ => State::Table {
                at: kani::any(),
                frames: kani::any(),
                x: kani::any(),
                next: kani::any(),
            },
        };
        let len = kani::any();
        kani::assume(len <= src.len());
        let it = Self {
            parser,
            src: Bounded { src, len },
            state,
            loops: kani::any(),
            payload: kani::any(),
            error: None,
        };
        kani::assume(it.is_valid() && it.payload < 1 << 62);
        it
    }

    /// Between two steps a table lies inside the transfer. An NDP's offset
    /// is only what the device said.
    fn is_valid(&self) -> bool {
        let f = self.parser.format;
        match self.state {
            State::Table { at, frames, x, .. } => {
                x <= frames
                    && frames <= usize::from(u16::MAX)
                    && at <= self.src.len
                    && at + f.ndp_size() + frames * f.dpe_size() <= self.src.len
            }
            State::Ndp(_) | State::Done => true,
        }
    }

    /// What is left to do, in an order that ends: NDPs to follow, headers to
    /// read, entries of the table. (Not a `bool`: Kani 0.68 gets `<` wrong
    /// on an unknown one.)
    fn left(&self) -> (u32, u8, usize) {
        let ndps = u32::from(self.loops) + 1;
        match self.state {
            State::Done => (0, 0, 0),
            State::Ndp(_) => (ndps, 1, 0),
            State::Table { frames, x, .. } => (ndps, 0, frames - x),
        }
    }

    /// A step keeps the state valid and comes closer to the end.
    pub(crate) fn checked_step(&mut self) -> Option<Datagram> {
        let before = self.left();
        let d = self.step();
        assert!(self.is_valid());
        assert!(self.left() < before || self.state == State::Done);
        d
    }
}

impl<B: ByteSource> Iterator for Datagrams<'_, B> {
    type Item = Datagram;

    #[inline]
    fn next(&mut self) -> Option<Datagram> {
        while self.state != State::Done {
            if let Some(d) = self.step() {
                return Some(d);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::ntb::{NDP16_NOCRC_SIGN, NDP32_NOCRC_SIGN, NTH16_SIGN, NTH32_SIGN};
    use std::vec::Vec;

    fn le16(v: &mut Vec<u8>, x: u16) {
        v.extend_from_slice(&x.to_le_bytes());
    }
    fn le32(v: &mut Vec<u8>, x: u32) {
        v.extend_from_slice(&x.to_le_bytes());
    }

    /// NTH16 | NDP16 with `entries` | payload.
    fn ntb16(seq: u16, entries: &[(u16, u16)], total: usize) -> Vec<u8> {
        let mut v = Vec::new();
        le32(&mut v, NTH16_SIGN);
        le16(&mut v, 12);
        le16(&mut v, seq);
        le16(&mut v, total as u16);
        le16(&mut v, 12);
        le32(&mut v, NDP16_NOCRC_SIGN);
        le16(&mut v, (8 + 4 * (entries.len() + 1)) as u16);
        le16(&mut v, 0);
        for &(i, l) in entries {
            le16(&mut v, i);
            le16(&mut v, l);
        }
        le32(&mut v, 0);
        v.resize(total, 0xee);
        v
    }

    #[test]
    fn yields_entries() {
        let v = ntb16(1, &[(64, 60), (128, 100)], 256);
        let mut p = RxParser::new(NtbFormat::Ntb16, 16384, 50);
        let d: Vec<_> = p.parse(&v[..], v.len()).unwrap().collect();
        assert_eq!(
            d,
            [
                Datagram {
                    offset: 64,
                    len: 60
                },
                Datagram {
                    offset: 128,
                    len: 100
                }
            ]
        );
        assert_eq!(p.stats().ntbs, 1);
        assert_eq!(p.stats().overhead, 256 - 160);
        assert_eq!(p.sequence(), 1);
    }

    #[test]
    fn rejects_and_stops_like_linux() {
        let mut p = RxParser::new(NtbFormat::Ntb16, 16384, 50);
        // Too short.
        assert_eq!(p.parse(&[0u8; 19][..], 19).err(), Some(RxError::TooShort));
        // Wrong format's signature.
        let mut v = ntb16(1, &[(64, 60)], 256);
        v[0..4].copy_from_slice(&NTH32_SIGN.to_le_bytes());
        assert_eq!(p.parse(&v[..], 256).err(), Some(RxError::BadSignature));
        // Block length above rx_max.
        let mut p2 = RxParser::new(NtbFormat::Ntb16, 2048, 50);
        let v = ntb16(1, &[(64, 60)], 4096);
        assert_eq!(p2.parse(&v[..], 4096).err(), Some(RxError::BlockTooLong));
        // An invalid entry ends the table; earlier ones are kept.
        let v = ntb16(2, &[(64, 60), (250, 60), (128, 60)], 256);
        let mut it = p.parse(&v[..], 256).unwrap();
        assert_eq!(
            it.next(),
            Some(Datagram {
                offset: 64,
                len: 60
            })
        );
        assert_eq!(it.next(), None);
        assert_eq!(it.error(), None);
        assert_eq!(p.stats().bad_datagrams, 1);
        // A runt (< ETH_HLEN) ends it too.
        let v = ntb16(3, &[(64, 13)], 256);
        assert_eq!(p.parse(&v[..], 256).unwrap().count(), 0);
        // A truncated transfer: entries past the end -> error.
        let v = ntb16(4, &[(64, 60)], 256);
        let mut it = p.parse(&v[..], 22).unwrap();
        assert_eq!(it.next(), None);
        assert_eq!(it.error(), Some(RxError::BadFrameCount));
    }

    #[test]
    fn chained_and_bad_signature_ndps() {
        // NTH32 -> NDP A (bad sig) -> NDP B (one datagram).
        let mut v = Vec::new();
        le32(&mut v, NTH32_SIGN);
        le16(&mut v, 16);
        le16(&mut v, 0);
        le32(&mut v, 200);
        le32(&mut v, 16);
        // NDP A at 16: 32 bytes.
        le32(&mut v, 0x1234_5678);
        le16(&mut v, 32);
        le16(&mut v, 0);
        le32(&mut v, 48);
        le32(&mut v, 0);
        v.resize(48, 0);
        // NDP B at 48.
        le32(&mut v, NDP32_NOCRC_SIGN);
        le16(&mut v, 32);
        le16(&mut v, 0);
        le32(&mut v, 0);
        le32(&mut v, 0);
        le32(&mut v, 100);
        le32(&mut v, 64);
        v.resize(200, 0);
        let mut p = RxParser::new(NtbFormat::Ntb32, 16384, 50);
        let d: Vec<_> = p.parse(&v[..], 200).unwrap().collect();
        assert_eq!(
            d,
            [Datagram {
                offset: 100,
                len: 64
            }]
        );
        assert_eq!(p.stats().bad_ndps, 1);
    }

    #[test]
    fn ndp_loops_are_bounded() {
        // An NDP whose next index points at itself.
        let mut v = ntb16(1, &[(64, 60)], 256);
        v[18..20].copy_from_slice(&12u16.to_le_bytes());
        let mut p = RxParser::new(NtbFormat::Ntb16, 16384, 50);
        assert_eq!(p.parse(&v[..], 256).unwrap().count(), 51);
    }

    #[test]
    fn sequence_glitches_counted() {
        let mut p = RxParser::new(NtbFormat::Ntb16, 16384, 50);
        for (s, glitches) in [
            (0u16, 0u64),
            (1, 0),
            (3, 1),
            (4, 1),
            (0, 2),
            (0xffff, 3),
            (0, 3),
        ] {
            let v = ntb16(s, &[(64, 60)], 256);
            let _ = p.parse(&v[..], 256).unwrap().count();
            assert_eq!(p.stats().sequence_glitches, glitches, "seq {s}");
        }
    }
}
