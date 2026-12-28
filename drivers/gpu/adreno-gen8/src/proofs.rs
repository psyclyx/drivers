//! Bounded proofs.
use crate::chip::Span;
use crate::hfi::Ack;
use crate::pm4;
use crate::regs::Protect;

/// Header parity makes each half-field odd, for every opcode and count.
#[kani::proof]
fn type7_headers_have_odd_parity() {
    let h = pm4::type7(kani::any(), kani::any());
    assert!(h >> 28 == 7);
    assert!((h >> 16 & 0xff).count_ones() % 2 == 1);
    assert!((h & 0xffff & !(1 << 14)).count_ones() % 2 == 1);
    assert!(h & (1 << 14 | 0xf << 24) == 0);
}

/// The same for register writes. The register number survives.
#[kani::proof]
fn type4_headers_have_odd_parity() {
    let reg: u32 = kani::any();
    kani::assume(reg < 1 << 18);
    let h = pm4::type4(reg, kani::any());
    assert!(h >> 28 == 4);
    assert!((h >> 8 & 0xf_ffff).count_ones() % 2 == 1);
    assert!((h & 0xff).count_ones() % 2 == 1);
    assert!(h >> 8 & 0x3_ffff == reg);
}

/// No length can set the bit that makes a stream privileged.
#[kani::proof]
fn a_stream_is_never_privileged() {
    let packet = pm4::indirect_buffer(kani::any(), kani::any());
    assert!(packet[3] >> 20 == 0);
}

/// A span either encodes exactly or not at all.
#[kani::proof]
fn protection_spans_encode_exactly() {
    let span = Span {
        slot: 0,
        first: kani::any(),
        last: kani::any(),
        secret: kani::any(),
    };
    if let Some(p) = span.encode() {
        assert!(p.get(Protect::FIRST) == span.first);
        assert!(span.first + p.get(Protect::COUNT) == span.last);
        assert!(p.is_set(Protect::NO_ACCESS) == span.secret);
    } else {
        assert!(span.last > 0x3_ffff || span.last < span.first || span.last - span.first > 0x1fff);
    }
}

/// `N` full submissions and the boot packets leave a word free.
#[kani::proof]
fn full_queue_fits_the_ring() {
    let (n, s): (usize, usize) = (kani::any(), kani::any());
    kani::assume(n <= 1024 && s < 256);
    // The queue's own condition.
    kani::assume(n * crate::words(s) + 64 < crate::RING_WORDS as usize);
    let used = 32 + n * crate::words(s);
    assert!(used <= crate::RING_WORDS as usize - 1);
}

/// An answer names one request among the last 4095, whatever the firmware
/// does with the record bit.
#[kani::proof]
fn an_answer_names_one_request() {
    let (id, len): (u8, u8) = (kani::any(), kani::any());
    let (one, other): (u32, u32) = (kani::any(), kani::any());
    let header = |seq| crate::hfi::header(id, len, seq);
    let ack = Ack {
        request: header(one) ^ if kani::any() { 1 << 19 } else { 0 },
        result: 0,
        error: 0,
    };
    assert!(ack.answers(header(one)));
    let apart = one.wrapping_sub(other);
    kani::assume(apart != 0 && apart < 1 << 12);
    assert!(!ack.answers(header(other)));
}

/// A range the image names inside a memory has all its bytes there.
#[kani::proof]
fn ranges_do_not_wrap() {
    use crate::fw::Range;
    let outer = Range::new(kani::any(), kani::any());
    let inner = Range::new(kani::any(), kani::any());
    kani::assume(outer.va.checked_add(outer.len).is_some());
    if outer.contains(inner) {
        let end = inner.va.checked_add(inner.len);
        assert!(end.is_some_and(|e| e <= outer.va + outer.len));
        assert!(inner.va >= outer.va);
    }
}
