//! Wire geometry and command preservation.
use crate::{
    Checksum, Header, Insertion, Trailer,
    coal::{Coalesced, Pair, Status},
    control, padding,
};
#[kani::proof]
#[kani::unwind(5)]
fn map_header() {
    let b: [u8; 4] = kani::any();
    if let Ok(h) = Header::read(b) {
        assert_eq!(h.bytes(), Ok(b));
        assert!(h.payload().unwrap() > 0);
        assert_eq!(
            h.payload().unwrap() + usize::from(h.padding),
            usize::from(h.length)
        );
        assert!(!h.command || !h.next);
    }
}
#[kani::proof]
fn padding_bounds() {
    let n: usize = kani::any();
    let a: u8 = kani::any();
    if let Ok(p) = padding(n, a) {
        assert!(p < a && p < 64);
        assert_eq!(n.wrapping_add(usize::from(p)) & usize::from(a - 1), 0);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn insertion() {
    let b: [u8; 4] = kani::any();
    let i = Insertion::read(b);
    assert_eq!(i.bytes(), Ok(b));
    let len: usize = kani::any();
    if i.enabled && i.valid(len) {
        assert!(len >= usize::from(i.start) + usize::from(i.offset) + 2);
    }
}
#[kani::proof]
#[kani::unwind(10)]
fn trailer() {
    let b: [u8; 8] = kani::any();
    let t = Trailer::read(b);
    assert_eq!(Trailer::read(t.bytes()), t);
    let c = Checksum {
        valid: kani::any(),
        priority: kani::any(),
    };
    assert_eq!(Checksum::read(c.bytes()), Ok(c));
}
#[kani::proof]
#[kani::unwind(10)]
fn command_header() {
    let b: [u8; 8] = kani::any();
    let h = control::Header::read(b);
    assert_eq!(h.bytes(), Ok(b));
    assert_eq!(h.kind as u8, b[1] & 3);
}
#[kani::proof]
#[kani::unwind(10)]
fn two_groups() {
    let a: u16 = kani::any();
    let b: u16 = kani::any();
    let c = Coalesced::new(
        Status {
            valid: true,
            errors: 2,
            channel: 0,
            value: 0,
            reason: 1,
        },
        &[
            Pair {
                length: a,
                packets: 2,
            },
            Pair {
                length: b,
                packets: 1,
            },
        ],
    );
    if let Ok(c) = c {
        let bytes: usize = kani::any();
        if let Ok(mut s) = c.segments(40, bytes) {
            let first = s.next().unwrap();
            let second = s.next().unwrap();
            let last = s.next().unwrap();
            assert!(!first.error && second.error && !last.error);
            assert!(last.last);
            assert_eq!(first.length, a);
            assert_eq!(last.length, b);
            assert_eq!(last.start + last.data, bytes as u16);
            assert!(s.next().is_none());
        }
    }
}
#[kani::proof]
#[kani::unwind(10)]
fn descriptor_fields() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    let errors: u64 = kani::any();
    if let Ok(c) = Coalesced::new(
        Status {
            valid: true,
            errors,
            channel: 4,
            value: 2,
            reason: 3,
        },
        &[
            Pair {
                length: 41,
                packets: a,
            },
            Pair {
                length: 52,
                packets: b,
            },
        ],
    ) {
        assert!(a + b <= 48);
        assert!(c.packets() == a + b);
        assert!(errors >> (a + b) == 0);
        let v = Coalesced::read(&c.bytes()).unwrap();
        assert!(v.status().errors == errors);
        assert!(v.entries().len() == 2);
        assert!(v.entries()[0].length == 41 && v.entries()[0].packets == a);
        assert!(v.entries()[1].length == 52 && v.entries()[1].packets == b);
    }
}
