//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p libie`. Each harness states a property over every
//! input of the given width (widths bounded with `kani::assume` before any
//! arithmetic); the proptests beside the code sample the same properties.
//! They moved here from i40e and ice with the code they prove.

use crate::cq::{Geometry, Response};
use crate::ctx::{field_mask, get_bits, set_bits};
use crate::desc::{AqFlags, AqRc, DESC_SIZE, Desc, LG_BUF};
use crate::res::{self, Grant, grant};

// ---------------------------------------------------------------------------
// Packed contexts
// ---------------------------------------------------------------------------

/// `set_bits` writes exactly the field: reading it back gives the value
/// cut to its width, and every bit outside the field is unchanged.
#[kani::proof]
#[kani::unwind(10)]
fn set_bits_writes_exactly_the_field() {
    let mut buf: [u8; 16] = kani::any();
    let before = buf;
    let lsb: u32 = kani::any();
    let width: u32 = kani::any();
    let v: u64 = kani::any();
    kani::assume(lsb < 64 && width >= 1 && width <= 64);
    set_bits(&mut buf, lsb, width, v);
    assert!(get_bits(&buf, lsb, width) == v & field_mask(width));
    let other: u32 = kani::any();
    kani::assume(other < 128 && (other < lsb || other >= lsb + width));
    assert!(get_bits(&buf, other, 1) == get_bits(&before, other, 1));
}

/// `get_bits` inverts `set_bits`, and `set_bits` leaves every other bit of
/// the buffer alone: for every field position and width in an 8-byte
/// buffer, checked byte by byte.
#[kani::proof]
#[kani::unwind(10)]
fn set_get_roundtrip_and_isolation() {
    let mut b: [u8; 8] = kani::any();
    let before = b;
    let lsb: u32 = kani::any();
    let width: u32 = kani::any();
    kani::assume(width >= 1 && width <= 32 && lsb < 64 && lsb + width <= 64);
    let v: u64 = kani::any();
    set_bits(&mut b, lsb, width, v);
    assert!(get_bits(&b, lsb, width) == v & field_mask(width));
    let n: u32 = kani::any();
    kani::assume(n < 64 && (n < lsb || n >= lsb + width));
    let byte = (n / 8) as usize;
    let bit = n % 8;
    assert!((b[byte] >> bit) & 1 == (before[byte] >> bit) & 1);
}

// ---------------------------------------------------------------------------
// The descriptor
// ---------------------------------------------------------------------------

/// Every 32-byte descriptor decodes and re-encodes to itself.
#[kani::proof]
fn aq_descriptors_round_trip() {
    let raw: [u8; DESC_SIZE] = kani::any();
    assert!(Desc::decode(&raw).encode() == raw);
}

/// Every decoded descriptor encodes and decodes to itself.
#[kani::proof]
fn desc_roundtrips() {
    let d = Desc {
        flags: AqFlags(kani::any()),
        opcode: kani::any(),
        datalen: kani::any(),
        retval: kani::any(),
        cookie_high: kani::any(),
        cookie_low: kani::any(),
        params: kani::any(),
    };
    assert!(Desc::decode(&d.encode()) == d);
}

/// Return codes round-trip on their low byte, and the firmware-internal
/// high byte never changes the verdict.
#[kani::proof]
fn aq_return_codes_strip_the_high_byte() {
    let r: u16 = kani::any();
    let rc = AqRc::from_retval(r);
    assert!(rc.code() == r as u8);
    assert!(AqRc::from_retval(r & 0xFF) == rc);
}

/// Every code round-trips, and only a zero low byte is `OK`.
#[kani::proof]
fn return_codes_roundtrip() {
    let r: u16 = kani::any();
    let rc = AqRc::from_retval(r);
    assert!(rc.code() == r as u8);
    assert!((rc == AqRc::Ok) == (r & 0xff == 0));
}

/// An indirect command's buffer address lands in `params[8..16]` and reads
/// back, with `BUF`, and `LB` exactly above 512 bytes.
#[kani::proof]
fn aq_buffer_addresses_round_trip() {
    let a: u64 = kani::any();
    let op: u16 = kani::any();
    let len: u16 = kani::any();
    let d = Desc::indirect(op, len, kani::any()).with_addr(a);
    assert!(d.addr() == a && d.opcode == op && d.datalen == len);
    assert!(d.flags.0 & (1 << 12) != 0);
    assert!((d.flags.0 & (1 << 9) != 0) == (len > 512));
}

/// A buffer address and length set with `with_buffer` read back, with `LB`
/// exactly above 512 bytes and the direct command's `SI` kept.
#[kani::proof]
fn buffer_descriptors_carry_address_and_size() {
    let addr: u64 = kani::any();
    let len: u16 = kani::any();
    let d = Desc::direct(kani::any()).with_buffer(addr, len);
    assert!(d.addr() == addr && d.datalen == len);
    assert!(d.flags.is_set(AqFlags::BUF));
    assert!(d.flags.is_set(AqFlags::LB) == (len > LG_BUF));
    assert!(d.flags.is_set(AqFlags::SI));
}

// ---------------------------------------------------------------------------
// Resources
// ---------------------------------------------------------------------------

/// The global configuration lock answers in its status field; other
/// resources in the return code (`ice_aq_req_res()`).
#[kani::proof]
fn resource_grants_follow_ice_aq_req_res() {
    let d = Desc {
        retval: kani::any(),
        params: kani::any(),
        ..Desc::direct(crate::opc::REQ_RES)
    };
    let id: u16 = kani::any();
    let g = grant(id, &d);
    if id == res::GLBL_LOCK {
        assert!(matches!(g, Grant::Granted { .. }) == (d.p16(12) == res::GLBL_SUCCESS));
        assert!(matches!(g, Grant::AlreadyDone) == (d.p16(12) == res::GLBL_DONE));
        assert!(!matches!(g, Grant::Refused(_)));
    } else {
        assert!(matches!(g, Grant::Granted { .. }) == (d.rc() == AqRc::Ok));
        assert!(matches!(g, Grant::Busy { .. }) == (d.rc() == AqRc::Ebusy));
    }
}

// ---------------------------------------------------------------------------
// The control queue
// ---------------------------------------------------------------------------

/// A valid control queue geometry fits the registers and its byte counts
/// do not overflow.
#[kani::proof]
fn valid_geometries_fit() {
    let g = Geometry {
        sq_len: kani::any(),
        rq_len: kani::any(),
        sq_buf: kani::any(),
        rq_buf: kani::any(),
        align: kani::any(),
        response: if kani::any() {
            Response::Sent
        } else {
            Response::Written
        },
    };
    if g.is_valid() {
        assert!(g.sq_len >= 2 && g.sq_len <= 1023 && g.rq_len >= 2 && g.rq_len <= 1023);
        assert!(g.rq_buf >= 1);
        assert!(g.sq_bytes() <= 1023 * 32 + 4096);
        assert!(g.rq_bytes() <= 1023 * (32 + 4096));
        assert!(g.align >= 32 && g.align & (g.align - 1) == 0);
    }
}
