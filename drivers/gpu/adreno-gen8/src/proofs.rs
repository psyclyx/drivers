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

/// What the firmware asks for is rounded up, never down, to pages.
#[kani::proof]
fn memory_is_never_smaller_than_asked() {
    let (bytes, align): (u32, u32) = (kani::any(), kani::any());
    // Powers of two make the division cheap to prove.
    kani::assume(align & 0xff <= 31 && align >> 8 & 0xff <= 31);
    if let Some((at, size)) = crate::sched::sized(bytes, align) {
        assert!(size >= bytes && size % 4096 == 0 && size > 0);
        assert!(at.is_power_of_two() && at >= 4096);
        assert!(size % (1 << (align >> 8 & 0xff)) == 0);
    }
}

/// The firmware takes the ring from the priority, and the doorbell names the
/// same one. No other flag reaches those bits.
#[kani::proof]
fn a_doorbell_names_the_contexts_ring() {
    use crate::sched::{Kind, Options};
    let options = Options {
        priority: kani::any(),
        patient: kani::any(),
        kind: if kani::any() { Kind::Vulkan } else { Kind::Any },
    };
    kani::assume(options.priority <= 15);
    let flags = options.flags();
    assert!(flags >> 12 & 0xf == u32::from(options.priority));
    assert!(flags >> 14 & 3 == u32::from(options.level()));
    assert!(options.level() < 4);
}

/// A submission takes whole blocks of four words and all it needs, so `N`
/// of them that fit in a queue never meet its read index.
#[kani::proof]
fn submissions_fit_a_contexts_queue() {
    let (n, s): (usize, usize) = (kani::any(), kani::any());
    kani::assume(n > 0 && n <= 128 && s < 82);
    let one = crate::sched::message_words(s);
    assert!(one >= 8 + 3 * s && one % 4 == 0);
    // The scheduler's own condition.
    kani::assume(one < 256 && n * one < crate::sched::DEPTH as usize);
    // The header's length has eight bits, and a full queue is not an empty one.
    assert!(8 + 3 * s <= 0xff && (n * one) % crate::sched::DEPTH as usize != 0);
}

/// A counter has come to a number exactly if it is one of those from there to
/// the last one given out, and a number not given out is never reached.
#[kani::proof]
fn counters_are_believed_up_to_the_last() {
    let (number, last): (u32, u32) = (kani::any(), kani::any());
    let raw: u32 = kani::any();
    let given = last.wrapping_sub(number) < 1 << 31;
    if crate::sched::passed(number, raw, last) {
        assert!(given && last.wrapping_sub(raw) <= last.wrapping_sub(number));
    } else {
        assert!(!given || last.wrapping_sub(raw) > last.wrapping_sub(number));
    }
}

/// The rings, the page about the table and the records do not touch, and all
/// lie in the span that the caller keeps free, which ends where one more would
/// begin.
#[kani::proof]
fn records_are_apart() {
    const R: usize = 8;
    let (len, i): (usize, usize) = (kani::any(), kani::any());
    kani::assume(len > 0 && len <= 1 << 30 && i < R);
    let info = crate::queue::SPAN * R as u64;
    let at = |i| crate::rings::record_at(info, len, i);
    assert!(info + crate::PAGE as u64 <= at(0) && at(i) % 0x4000 == 0);
    assert!(at(i) + len as u64 <= at(i + 1));
}
