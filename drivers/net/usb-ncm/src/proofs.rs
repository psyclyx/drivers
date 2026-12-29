//! Kani bounded proofs for the pure functions (run with
//! `scripts/kani.sh -p halos-usb-ncm`).
//!
//! Each harness exhausts every input of its width rather than sampling
//! like the proptests. Symbolic lengths are bounded with `kani::assume`
//! before any arithmetic on them, and every harness with a loop has an
//! explicit unwind bound.

use hw::{BusAddr, ByteSource, DmaBuffer};
use usb::wire::ch9::{DescriptorHeader, descriptor};

use crate::negotiate::{self, Limits};
use crate::rx::{Datagrams, RxParser};
use crate::status::{LinkEvent, LinkState};
use crate::tx::{Push, TxAggregator, TxParams};
use crate::wire::cdc::{DuplicateDescriptor, HeaderDesc, Notification, Seen, UnionDesc, parse_mac};
use crate::wire::ntb::{Dpe, NdpHeader, NtbFormat, Nth, align_pad};
use crate::wire::params::NtbParameters;

fn any_format() -> NtbFormat {
    if kani::any() {
        NtbFormat::Ntb16
    } else {
        NtbFormat::Ntb32
    }
}

/// NTH encode/decode round trip for both formats (16-bit fields bounded).
#[kani::proof]
fn nth_roundtrip() {
    let f = any_format();
    let mut h = Nth {
        signature: kani::any(),
        header_length: kani::any(),
        sequence: kani::any(),
        block_length: kani::any(),
        ndp_index: kani::any(),
    };
    if f == NtbFormat::Ntb16 {
        h.block_length &= 0xffff;
        h.ndp_index &= 0xffff;
    }
    let b = h.to_bytes(f);
    assert_eq!(Nth::parse(f, &b[..f.nth_size()]), Some(h));
    assert!(Nth::parse(f, &b[..f.nth_size() - 1]).is_none());
}

/// NDP header and entry round trips at any offset inside a 24-byte buffer.
#[kani::proof]
fn ndp_and_dpe_roundtrip() {
    let f = any_format();
    let mut h = NdpHeader {
        signature: kani::any(),
        length: kani::any(),
        next_index: kani::any(),
    };
    let mut e = Dpe {
        index: kani::any(),
        length: kani::any(),
    };
    if f == NtbFormat::Ntb16 {
        h.next_index &= 0xffff;
        e.index &= 0xffff;
        e.length &= 0xffff;
    }
    let at: usize = kani::any();
    kani::assume(at <= 8);
    let mut buf = [0u8; 24];
    buf[at..at + f.ndp_size()].copy_from_slice(&h.to_bytes(f)[..f.ndp_size()]);
    assert_eq!(NdpHeader::parse(f, &buf[..at + f.ndp_size()], at), Some(h));
    assert!(NdpHeader::parse(f, &buf[..at + f.ndp_size() - 1], at).is_none());
    buf[at..at + f.dpe_size()].copy_from_slice(&e.to_bytes(f)[..f.dpe_size()]);
    assert_eq!(Dpe::parse(f, &buf[..], at), Some(e));
}

/// `NdpHeader::frames` is Linux's `(wLength - hdr) / dpe - 1` and never
/// underflows.
#[kani::proof]
fn ndp_frames_formula() {
    let f = any_format();
    let h = NdpHeader {
        signature: 0,
        length: kani::any(),
        next_index: 0,
    };
    match h.frames(f) {
        None => assert!(h.length < f.ndp_length_min()),
        Some(n) => {
            assert!(n >= 1);
            assert!(f.ndp_size() + (n + 1) * f.dpe_size() <= usize::from(h.length));
        }
    }
}

/// The NTB parameter structure round-trips, and a short reply reads as
/// the prefix with zeros after it.
#[kani::proof]
fn ntb_parameters_roundtrip() {
    let mut b: [u8; 28] = kani::any();
    b[14] = 0;
    b[15] = 0;
    let p = NtbParameters::from_bytes(&b);
    assert_eq!(p.to_bytes(), b);
    let n: usize = kani::any();
    kani::assume(n <= 28);
    let q = NtbParameters::parse_prefix(&b[..], n);
    if n >= 8 {
        assert_eq!(q.ntb_in_max_size, p.ntb_in_max_size);
    }
    if n <= 16 {
        assert_eq!(q.ntb_out_max_size, 0);
    }
}

/// `cdc_ncm_align_tail`: the pad never passes `max`, and when it is not
/// capped the result sits at `remainder` modulo `modulus`.
#[kani::proof]
fn align_pad_bounds() {
    let len: u32 = kani::any();
    let shift: u32 = kani::any();
    let rem: u32 = kani::any();
    let max: u32 = kani::any();
    kani::assume(shift < 16);
    let m = 1u32 << shift;
    kani::assume(rem < m);
    kani::assume(len <= 0x0100_0000 && max <= 0x0100_0000);
    let pad = align_pad(len, m, rem, max);
    if len >= max {
        assert_eq!(pad, 0);
    } else {
        assert!(len + pad <= max);
        if len + pad < max {
            assert_eq!((len + pad) % m, rem);
            assert!(pad < m + rem);
        }
    }
}

/// `cdc_ncm_check_rx_max`: always within `[2048, max(2048, min(65536,
/// dwNtbInMaxSize))]`, and a request inside the range is kept.
#[kani::proof]
fn check_rx_max_bounds() {
    let lim = Limits::LINUX;
    let inmax: u32 = kani::any();
    let req: u32 = kani::any();
    let v = negotiate::check_rx_max(&lim, inmax, req);
    let hi = if inmax < 65536 { inmax } else { 65536 };
    let hi = if hi < 2048 { 2048 } else { hi };
    assert!(v >= 2048 && v <= hi);
    if req >= 2048 && req <= hi {
        assert_eq!(v, req);
    }
}

/// `cdc_ncm_check_tx_max` + pad byte + `min_tx_pkt`: the result fits the
/// format, the pad only lands on a packet multiple, and `min_tx_pkt` is
/// within `[min(512, tx_max), tx_max]`.
#[kani::proof]
fn check_tx_max_bounds() {
    let lim = Limits::LINUX;
    let f = any_format();
    let dg: u32 = kani::any();
    let n: u16 = kani::any();
    kani::assume(n >= 1 && n <= 40);
    let outmax: u32 = kani::any();
    let req: u32 = kani::any();
    let mp: u16 = kani::any();
    kani::assume(mp == 8 || mp == 64 || mp == 512 || mp == 1024);
    let ndp = negotiate::max_ndp_size(f, n);
    let v = negotiate::check_tx_max(&lim, f, dg, ndp, outmax, req);
    assert!(v <= f.max_block_length());
    assert!(v <= 65536);
    let hi = if outmax == 0 {
        65536
    } else if outmax < 2048 {
        2048
    } else if outmax > 65536 {
        65536
    } else {
        outmax
    };
    let hi = hi.min(f.max_block_length());
    let lo = dg.saturating_add(ndp).saturating_add(f.nth_size() as u32);
    assert!(v >= lo.min(hi));
    let p = negotiate::tx_max_with_pad(v, outmax, mp);
    assert!(p == v || (p == v + 1 && v % u32::from(mp) == 0 && v != outmax));
    assert!(p <= f.max_block_length());
    let m = negotiate::min_tx_pkt(&lim, p, mp);
    assert!(m <= p);
    assert!(m >= if p < 512 { p } else { 512 });
}

/// `cdc_ncm_fix_modulus`: moduli become powers of two in `[4, tx_max)`
/// and the remainder is below the divisor.
#[kani::proof]
fn fix_modulus_sane() {
    let lim = Limits::LINUX;
    let a: u16 = kani::any();
    let d: u16 = kani::any();
    let r: u16 = kani::any();
    let tx: u32 = kani::any();
    kani::assume(tx > 4 && tx <= 65537);
    let x = negotiate::fix_modulus(&lim, a, d, r, tx);
    assert!(x.ndp_modulus >= 4 && x.ndp_modulus.is_power_of_two());
    assert!(x.modulus >= 4 && x.modulus.is_power_of_two());
    assert!(x.remainder < x.modulus);
    if x.modulus == d && r < d {
        assert_eq!((u32::from(x.remainder) + 14) % u32::from(d), u32::from(r));
    }
}

/// `wNtbOutMaxDatagrams` always ends in `1..=40` and the NDP reservation
/// fits this crate's table.
#[kani::proof]
fn tx_datagrams_and_ndp_size() {
    let lim = Limits::LINUX;
    let n = negotiate::tx_max_datagrams(&lim, kani::any());
    assert!(n >= 1 && n <= 40);
    let f = any_format();
    assert!(negotiate::max_ndp_size(f, n) as usize <= negotiate::MAX_NDP_BYTES);
}

/// `hex2bin` over 12 characters: `Some` exactly when every byte is a hex
/// digit, and then each byte is the two digits' value.
#[kani::proof]
fn parse_mac_total() {
    let t: [u8; 12] = kani::any();
    let r = parse_mac(&t);
    let all_hex = t.iter().all(u8::is_ascii_hexdigit);
    assert_eq!(r.is_some(), all_hex);
    if let Some(m) = r {
        let v = |c: u8| (c as char).to_digit(16).unwrap() as u8;
        assert_eq!(m[0], (v(t[0]) << 4) | v(t[1]));
        assert_eq!(m[5], (v(t[10]) << 4) | v(t[11]));
    }
}

/// One step of `cdc_parse_cdc_header` never reads outside the descriptor's
/// bytes, for any descriptor of any length the core's walk may yield
/// (`halos-usb` proves that walk, in `descriptor_headers_in_range`) and
/// whatever was found before. The source ends with the descriptor, so a
/// read past it would be out of bounds.
#[kani::proof]
fn cdc_header_total() {
    let b: [u8; 24] = kani::any();
    let offset: usize = kani::any();
    let len: u8 = kani::any();
    kani::assume(offset < b.len() && len >= 3);
    kani::assume(offset + usize::from(len) <= b.len());
    let d = DescriptorHeader {
        offset,
        len,
        kind: b[offset + 1],
    };
    let mut seen = Seen {
        mdlm: kani::any(),
        detail: kani::any(),
        ..Seen::default()
    };
    if kani::any() {
        seen.header.header = Some(HeaderDesc { bcd_cdc: 0 });
    }
    if kani::any() {
        seen.header.union_desc = Some(UnionDesc {
            master: 0,
            slave: 0,
        });
    }
    let before = seen.header.count;
    match seen.take(&b[..d.range().end], &d) {
        Ok(()) => assert!(seen.header.count - before <= 1),
        Err(DuplicateDescriptor(_)) => assert_eq!(d.kind, descriptor::CS_INTERFACE),
    }
}

/// `cdc_ncm_status` on any notification of up to 16 bytes: never panics,
/// and only NETWORK_CONNECTION changes the carrier, to its `wValue != 0`.
#[kani::proof]
fn status_decode() {
    let b: [u8; 16] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 16);
    let mut l = LinkState::new();
    let before = l.carrier();
    let ev = l.status(&b[..n]);
    match ev {
        Some(LinkEvent::Carrier(on)) => {
            assert!(n >= Notification::SIZE && b[1] == 0x00);
            assert_eq!(on, b[2] != 0 || b[3] != 0);
            assert_ne!(on, before);
        }
        _ => assert_eq!(l.carrier(), before),
    }
}

/// `cdc_ncm_rx_verify_nth16`/`32` on any 20 bytes: never panics, and an
/// accepted header has the format's signature and a block within rx_max.
#[kani::proof]
fn rx_verify_nth_total() {
    let f = any_format();
    let b: [u8; 24] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 24);
    let rx_max: u32 = kani::any();
    let mut p = RxParser::new(f, rx_max, 50);
    if let Ok(_ndp) = p.verify_nth(&b[..], n) {
        assert!(n >= f.nth_size() + f.ndp_size());
        let h = Nth::parse(f, &b[..]).unwrap();
        assert_eq!(h.signature, f.nth_sign());
        assert!(h.block_length <= rx_max);
    }
}

/// One step of the parser, in either format, from any state it can be in
/// over a transfer of any length whose every byte is unknown: it reads
/// inside the transfer only, a datagram it yields lies inside it and is
/// between an Ethernet header and `rx_max` long, the state stays valid and
/// comes closer to the end. So every walk over any chain ends, in bounds.
#[kani::proof]
#[kani::unwind(17)]
fn rx_datagrams_in_bounds() {
    let rx_max = kani::any();
    let mut p = RxParser::new(any_format(), rx_max, 0);
    let n: u32 = kani::any();
    let mut it = Datagrams::any(&mut p, AnyBytes(n as usize));
    if let Some(d) = it.checked_step() {
        assert!(u64::from(d.offset) + u64::from(d.len) <= u64::from(n));
        assert!(d.len >= 14 && d.len <= rx_max);
    }
}

/// This many bytes, any at all, and not the same ones when read again.
struct AnyBytes(usize);

impl ByteSource for AnyBytes {
    fn len(&self) -> usize {
        self.0
    }
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        assert!(offset <= self.0 && dst.len() <= self.0 - offset);
        dst.fill_with(kani::any);
    }
}

/// Parameters for up to two datagrams, with everything else unknown.
fn any_tx_params(lim: &Limits) -> TxParams {
    let format = any_format();
    let max_datagrams: u16 = kani::any();
    kani::assume(max_datagrams >= 1 && max_datagrams <= 2);
    let p = TxParams {
        format,
        tx_max: kani::any(),
        max_datagrams,
        modulus: kani::any(),
        remainder: kani::any(),
        ndp_modulus: kani::any(),
        max_ndp_size: format.ndp_length(usize::from(max_datagrams)) as u32,
        min_tx_pkt: kani::any(),
        maxpacket: kani::any(),
        ndp_to_end: kani::any(),
        send_zlp: kani::any(),
    };
    kani::assume(p.validate(lim).is_ok());
    p
}

/// A buffer that may be longer than `tx_max`, but is never written there.
struct TxMax {
    tx_max: usize,
    len: usize,
    written: bool,
}

impl TxMax {
    fn new(p: &TxParams) -> Self {
        let (tx_max, len) = (p.tx_max as usize, kani::any());
        kani::assume(len >= tx_max);
        Self {
            tx_max,
            len,
            written: false,
        }
    }
}

impl DmaBuffer for TxMax {
    fn bus_addr(&self) -> BusAddr {
        BusAddr(0)
    }
    fn len(&self) -> usize {
        self.len
    }
    fn read_bytes(&self, _: usize, _: &mut [u8]) {
        unreachable!()
    }
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        self.zero(offset, src.len());
    }
    fn zero(&mut self, offset: usize, len: usize) {
        assert!(offset <= self.tx_max && len <= self.tx_max - offset);
        self.written = true;
    }
}

/// Any state between two calls, before and after the push of a frame of any
/// length up to 64 KiB, and whether anything was written.
fn any_tx_push() -> (TxAggregator, Push, TxAggregator, bool) {
    static FRAME: [u8; 1 << 16] = [0; 1 << 16];
    let lim = Limits::LINUX;
    let p = any_tx_params(&lim);
    let mut buf = TxMax::new(&p);
    let mut tx = TxAggregator::any(p, &lim);
    kani::assume(tx.is_valid());
    let old = tx;
    let len: usize = kani::any();
    kani::assume(len <= FRAME.len());
    let push = tx.push(&mut buf, &FRAME[..len]);
    (old, push, tx, buf.written)
}

/// In any state between two calls, every write of a push stays inside
/// `tx_max`, the state stays valid, and a push tells when the count is
/// full. With [`tx_finish_in_bounds`] this covers any calls in any order.
#[kani::proof]
#[kani::unwind(3)]
fn tx_push_in_bounds() {
    let (_, push, tx, _) = any_tx_push();
    if let Push::Queued { ready } = push {
        assert_eq!(ready, tx.pending() == tx.params().max_datagrams);
    }
    assert!(tx.is_valid() && tx.len() <= tx.params().tx_max);
}

/// A frame that is not queued changes nothing in the open NTB.
#[kani::proof]
#[kani::unwind(3)]
fn tx_refused_push_changes_nothing() {
    let (old, push, tx, written) = any_tx_push();
    match push {
        Push::Queued { .. } => {}
        Push::Full => assert!(tx.same_ntb(&old) && !tx.is_empty() && !written),
        // The first push opens an NTB, even if its frame is dropped.
        Push::Dropped => {
            assert!(tx.same_ntb(&old) || old.len() == 0);
            assert!(tx.is_empty() && !written);
        }
        Push::BufferTooSmall => unreachable!(),
    }
}

/// From any state between two calls, a finished NTB is at most `tx_max`
/// long, holds between 1 and `max_datagrams` datagrams and was written inside
/// of `tx_max`. The next push starts in a valid state.
#[kani::proof]
#[kani::unwind(3)]
fn tx_finish_in_bounds() {
    let lim = Limits::LINUX;
    let p = any_tx_params(&lim);
    let mut buf = TxMax::new(&p);
    let mut tx = TxAggregator::any(p, &lim);
    kani::assume(tx.is_valid());
    let queued = if tx.len() == 0 { 0 } else { tx.pending() };
    let ntb = tx.finish(&mut buf);
    assert_eq!(ntb.is_some(), queued > 0);
    if let Some(ntb) = ntb {
        assert!(ntb.segment.len <= p.tx_max);
        assert!(ntb.datagrams == queued && queued <= p.max_datagrams);
        assert!(tx.is_valid() && tx.len() == 0);
    }
}

/// `Params::resolve` reads each table flag into exactly its value, for
/// every flag word.
#[kani::proof]
fn params_resolve() {
    use crate::ctrl::Params;
    use crate::quirks::{DriverInfo, FilterPolicy, InfoFlags, NcmFlags};
    let info = DriverInfo {
        description: "",
        flags: InfoFlags(kani::any()),
        filter: if kani::any() {
            FilterPolicy::Always
        } else {
            FilterPolicy::IfSupported
        },
    };
    let flags = NcmFlags(kani::any());
    let p = Params::resolve(&info, flags);
    assert_eq!(p.zero_packet, info.flags.0 & (1 << 9) != 0);
    assert_eq!(p.link_intr, info.flags.0 & (1 << 11) != 0);
    assert_eq!(p.ndp_to_end, flags.0 & (1 << 1) != 0);
    assert_eq!(p.toggle_altsetting, flags.0 & (1 << 2) == 0);
    assert_eq!(
        p.preferred_format == NtbFormat::Ntb32,
        flags.0 & (1 << 3) != 0
    );
    assert_eq!(p.filter, info.filter);
}
