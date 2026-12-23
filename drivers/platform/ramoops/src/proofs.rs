//! Memory bounds, ring fragments and crash header fields.
use crate::{
    Config, Header, Layout, Section, Sections, Stamp,
    kmsg::{MAX_HEADER, push_digit, read_seconds, split_digit, write_seconds},
};

#[kani::proof]
fn checked_region() {
    let c = Config {
        offset: kani::any(),
        bytes: kani::any(),
        mapped: kani::any(),
        salt: kani::any(),
    };
    if let Ok(n) = c.capacity() {
        assert!(n > 0 && n <= i32::MAX as u32);
        assert!(c.offset % 4 == 0);
        assert!(c.offset + 12 + n as usize <= c.mapped);
    }
}
#[kani::proof]
fn disjoint_logs() {
    let mapped = usize::from(kani::any::<u16>());
    let a = usize::from(kani::any::<u16>());
    let b = usize::from(kani::any::<u16>());
    kani::assume(a >= 16 && b >= 16);
    if let Ok(plan) = Layout::new(
        mapped,
        Sections {
            console: a,
            pmsg: b,
            ..Sections::default()
        },
    ) {
        let console = plan.zone(Section::Console).unwrap();
        let msg = plan.zone(Section::Pmsg).unwrap();
        assert!(console.offset + console.bytes <= msg.offset);
        assert!(msg.offset + msg.bytes <= mapped);
    }
}
#[kani::proof]
fn append() {
    let capacity: u32 = kani::any();
    let old = Header {
        start: kani::any(),
        size: kani::any(),
    };
    let n: usize = kani::any();
    if let Ok(p) = old.append(capacity, n) {
        let len = p.parts.first + p.parts.second;
        assert!(p.next.valid(capacity));
        assert!(p.next.start < capacity);
        assert_eq!(len + p.skip, n);
        assert_eq!(len, n.min(capacity as usize));
        assert!(p.parts.offset + p.parts.first <= capacity as usize);
        assert!(p.parts.second <= p.parts.offset);
    }
}
#[kani::proof]
fn read() {
    let old = Header {
        start: kani::any(),
        size: kani::any(),
    };
    let offset: usize = kani::any();
    let limit: usize = kani::any();
    if let Ok(p) = old.read(kani::any(), offset, limit) {
        assert!(p.first + p.second <= limit);
        assert!(offset + p.first + p.second <= old.size as usize);
        assert!(p.offset + p.first <= old.size as usize);
        assert!(p.second <= p.offset);
    }
}
/// Reading a number undoes writing it, one digit at a time: what was split
/// off last is put back first. So any number of seconds comes back.
#[kani::proof]
fn stamp_digits() {
    let seconds: i64 = kani::any();
    let minus = seconds < 0;
    let (digit, rest) = split_digit(seconds.unsigned_abs());
    assert!(digit.is_ascii_digit());
    let rest = rest.cast_signed();
    let rest = if minus { -rest } else { rest };
    assert_eq!(push_digit(rest, digit, minus), Some(seconds));
}

/// Seconds of up to three digits and either sign come back from their text.
#[kani::proof]
#[kani::unwind(5)]
fn stamp_seconds() {
    let seconds = i64::from(kani::any::<i8>());
    let mut text = [b'.'; 5];
    let n = write_seconds(seconds, &mut text);
    let (found, rest) = read_seconds(&text).unwrap();
    assert_eq!((found, rest.len()), (seconds, 5 - n));
}

/// A whole header comes back, with any fraction.
#[kani::proof]
#[kani::unwind(9)]
fn stamp() {
    let micros = kani::any();
    kani::assume(micros < 1_000_000);
    round_trip(0, micros);
}

/// The frame moves with the length of the seconds.
#[kani::proof]
#[kani::unwind(9)]
fn stamp_lengths() {
    round_trip(-1, 0);
    round_trip(-120, 0);
    round_trip(12, 0);
}

fn round_trip(seconds: i64, micros: u32) {
    let record = Stamp {
        seconds,
        micros,
        compressed: kani::any(),
    };
    let mut bytes = [0; MAX_HEADER];
    let encoded = record.encode(&mut bytes).unwrap();
    assert_eq!(encoded.last(), Some(&b'\n'));
    let (found, n) = Stamp::decode(encoded).unwrap();
    assert_eq!(found, record);
    assert_eq!(n, encoded.len());
}
