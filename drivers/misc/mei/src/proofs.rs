//! Kani bounded proofs for the pure functions: the slot and pointer
//! arithmetic, the fragment split rule, the header codec, the address
//! sets, the extended-header parser, the HBM codecs, the feature ladder,
//! the escalation table and connection reassembly.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p mei`. Symbolic lengths are bounded with
//! `kani::assume` before they index anything, and loops carry an explicit
//! `#[kani::unwind(n)]`.

#![allow(dead_code)]

use crate::client::{ConnState, Connection, Fragment, Rx};
use crate::ctrl::{Escalation, escalation};
use crate::error::{Error, Fault, Wait};
use crate::hbm::MeClient;
use crate::link::{hbuf_empty, read_full, reset_value, slot_at};
use crate::regs::{H_CSR_IE_MASK, H_CSR_IS_MASK, Hcsr, MeCsr};
use crate::wire::addr::AddrMap;
use crate::wire::ext;
use crate::wire::hbm::{ClientProperties, Features, Message, Request, Version};
use crate::wire::hdr::{
    MEI_MSG_HDR_SIZE, MEI_MSG_MAX_LEN, MsgHdr, data2slots, empty_slots, filled_slots, plan_chunk,
};

/// Free and filled slots always add up to the depth; an inconsistent
/// pointer pair is reported, never wrapped into a huge free count.
#[kani::proof]
fn empty_plus_filled_is_depth() {
    let (rp, wp, depth): (u8, u8, u8) = (kani::any(), kani::any(), kani::any());
    let filled = filled_slots(rp, wp);
    match empty_slots(depth, filled) {
        Some(e) => assert_eq!(u16::from(e) + u16::from(filled), u16::from(depth)),
        None => assert!(filled > depth),
    }
    // Writing `n` slots from any read pointer fills `n`.
    let n: u8 = kani::any();
    assert_eq!(filled_slots(rp, rp.wrapping_add(n)), n);
}

/// The `H_CSR`/`ME_CSR_HA` readers agree with the slot arithmetic for every
/// register value.
#[kani::proof]
fn register_pointer_views() {
    let h: u32 = kani::any();
    let depth: u8 = kani::any();
    let hc = Hcsr(h);
    let filled = filled_slots(hc.get(Hcsr::H_CBRP) as u8, hc.get(Hcsr::H_CBWP) as u8);
    assert_eq!(hbuf_empty(hc, depth).ok(), empty_slots(depth, filled));
    let m = MeCsr(h);
    if let Ok(full) = read_full(m) {
        assert!(full <= m.get(MeCsr::ME_CBD_HRA) as u8);
    }
}

/// The reset value asserts `H_RST` and `H_IG`, acknowledges both status
/// bits, keeps the interrupt enables only when asked, and leaves the
/// pointer and depth fields as read.
#[kani::proof]
fn reset_value_is_linuxs() {
    let h: u32 = kani::any();
    let irq: bool = kani::any();
    let v = reset_value(Hcsr(h), irq).0;
    assert_eq!(v & 0x14, 0x14);
    assert_eq!(v & H_CSR_IS_MASK, H_CSR_IS_MASK);
    if !irq {
        assert_eq!(v & H_CSR_IE_MASK, 0);
    } else {
        assert_eq!(v & H_CSR_IE_MASK, h & H_CSR_IE_MASK);
    }
    assert_eq!(v & 0xffff_ff00, h & 0xffff_ff00);
}

/// The split rule: a fragment never overruns the free space, never
/// overflows the 9-bit length, never sends more than is left, is complete
/// exactly when it carries the rest, and an empty buffer that holds more
/// than the header always makes progress.
#[kani::proof]
fn plan_chunk_is_sound() {
    let ext: u8 = kani::any();
    kani::assume(ext <= 2);
    let hdr = MEI_MSG_HDR_SIZE + 4 * usize::from(ext);
    let remaining: usize = kani::any();
    kani::assume(remaining <= 1 << 20);
    let depth: u8 = kani::any();
    let empty: u8 = kani::any();
    kani::assume(empty <= depth);
    match plan_chunk(hdr, remaining, empty, depth) {
        Some(c) => {
            assert!(c.len <= remaining);
            assert!(data2slots(hdr + c.len) <= usize::from(empty));
            assert!(hdr - MEI_MSG_HDR_SIZE + c.len <= MEI_MSG_MAX_LEN);
            assert_eq!(c.complete, c.len == remaining);
            assert!(c.complete || c.len > 0);
        }
        None => assert!(empty != depth || usize::from(empty) * 4 <= hdr),
    }
}

/// Every header the driver builds decodes to what it was built from, and
/// is valid when it carries at least what its flags announce.
#[kani::proof]
fn header_round_trip() {
    let (me, host, complete): (u8, u8, bool) = (kani::any(), kani::any(), kani::any());
    let len: u16 = kani::any();
    kani::assume(len <= 0x1ff);
    let h = MsgHdr::new(me, host, len, complete);
    assert_eq!(
        (h.me_addr(), h.host_addr(), h.length(), h.complete()),
        (me, host, usize::from(len), complete)
    );
    assert_eq!(h.is_valid(), h.0 != 0);
    let raw: u32 = kani::any();
    let r = MsgHdr(raw);
    if r.is_valid() {
        assert!(r.get(MsgHdr::RESERVED) == 0 && r.length() <= MEI_MSG_MAX_LEN);
    }
}

/// `next_from` returns the lowest member at or above `from`, over every
/// 256-address set.
#[kani::proof]
#[kani::unwind(34)]
fn addr_map_next_from() {
    let m = AddrMap(kani::any());
    let from: u16 = kani::any();
    kani::assume(from <= 256);
    let probe: u8 = kani::any();
    match m.next_from(usize::from(from)) {
        Some(a) => {
            assert!(m.contains(a) && u16::from(a) >= from);
            if u16::from(probe) >= from && probe < a {
                assert!(!m.contains(probe));
            }
        }
        None => {
            if u16::from(probe) >= from {
                assert!(!m.contains(probe));
            }
        }
    }
}

/// `first_free` returns the lowest non-member.
#[kani::proof]
#[kani::unwind(34)]
fn addr_map_first_free() {
    let m = AddrMap(kani::any());
    let probe: u8 = kani::any();
    match m.first_free() {
        Some(a) => {
            assert!(!m.contains(a));
            if probe < a {
                assert!(m.contains(probe));
            }
        }
        None => assert!(m.contains(probe)),
    }
}

/// The extended-header parser never reads past its input and reports a
/// length within it, whatever the bytes.
#[kani::proof]
#[kani::unwind(5)]
fn ext_parse_is_total() {
    let b: [u8; 12] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 12);
    if let Ok(e) = ext::parse(&b[..n]) {
        assert!(e.len <= n);
        assert!(e.vtag.is_some() || e.gsc);
    }
    let v: u8 = kani::any();
    assert_eq!(ext::parse(&ext::vtag(v)).map(|e| e.vtag), Ok(Some(v)));
}

/// Packing two byte strings into slots puts byte `i` of their
/// concatenation at byte `i % 4` of slot `i / 4`.
#[kani::proof]
fn slot_packing() {
    let a: [u8; 3] = kani::any();
    let b: [u8; 6] = kani::any();
    let (na, nb): (usize, usize) = (kani::any(), kani::any());
    kani::assume(na <= 3 && nb <= 6);
    let i: usize = kani::any();
    kani::assume(i < 12);
    let byte = slot_at(&a[..na], &b[..nb], i / 4).to_le_bytes()[i % 4];
    let want = if i < na {
        a[i]
    } else if i - na < nb {
        b[i - na]
    } else {
        0
    };
    assert_eq!(byte, want);
}

/// Whatever 8 bytes the ME sends, decoding never panics; whatever a host
/// request decodes to re-encodes and decodes to itself.
#[kani::proof]
fn hbm_decode_is_total() {
    let b: [u8; 8] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 8);
    let _ = Message::decode(&b[..n]);
    if let Ok(r) = Request::decode(&b[..n]) {
        assert_eq!(Request::decode(&r.encode()[..r.len()]), Ok(r));
    }
}

/// Features only grow with the version, and a version the host accepts
/// never exceeds its own.
#[kani::proof]
fn features_grow_with_the_version() {
    let a = Version::new(kani::any(), kani::any());
    let b = Version::new(kani::any(), kani::any());
    kani::assume(a <= b);
    let (fa, fb) = (Features::for_version(a), Features::for_version(b));
    assert_eq!(fa.0 & !fb.0, 0);
    if b.is_supported() {
        assert!(b <= Version::HOST);
    }
    let g: u8 = kani::any();
    assert_eq!(fb.granted(g).0 & !fb.0, 0);
}

/// A connect timeout escalates to a disconnect exactly when the ME has
/// `hbm_f_dot_supported`; a departed device never escalates.
#[kani::proof]
fn connect_timeout_escalation() {
    let f = Features(kani::any());
    let e = Error::Timeout {
        waiting_for: Wait::Connect,
        timeout: hw::Timeout::new(core::time::Duration::from_secs(15)),
    };
    let want = if f.contains(Features::DOT) {
        Escalation::Disconnect
    } else {
        Escalation::Reset
    };
    assert_eq!(escalation(&e, f), want);
    assert_eq!(escalation(&Error::Gone, f), Escalation::None);
    assert_eq!(escalation(&Fault::NotReady.into(), f), Escalation::Reset);
}

/// Reassembly of two fragments of any sizes into an 8-byte buffer: a
/// complete message never claims more than the buffer, and an overflow
/// reports the whole length.
#[kani::proof]
#[kani::unwind(10)]
fn reassembly_stays_in_the_buffer() {
    let c = MeClient {
        addr: 4,
        props: ClientProperties::default(),
        tx_creds: 0,
    };
    let mut k = Connection::new(&c, 9, 0);
    k.state = ConnState::Connected;
    k.rx_pending = true;
    let a: [u8; 6] = kani::any();
    let b: [u8; 6] = kani::any();
    let (na, nb): (usize, usize) = (kani::any(), kani::any());
    kani::assume(na <= 6 && nb <= 6);
    let mut buf = [0u8; 8];
    let f = |bytes, complete| Fragment {
        me_addr: 4,
        host_addr: 9,
        vtag: None,
        complete,
        bytes,
    };
    assert_eq!(k.on_data(&f(&a[..na], false), &mut buf), Rx::Partial);
    match k.on_data(&f(&b[..nb], true), &mut buf) {
        Rx::Complete(n) => {
            assert!(n <= 8 && n == na + nb);
        }
        Rx::Overflow { len } => assert!(len == na + nb && len > 8),
        _ => panic!(),
    }
    assert!(!k.read_pending());
}
