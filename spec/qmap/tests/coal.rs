//! Coalescing descriptors, hardware error maps and bounded segmentation.
use proptest::prelude::*;
use qmap::{
    Envelope, Error, Metadata, Mode,
    coal::{Coalesced, Pair, Status},
};
const OK: Status = Status {
    valid: true,
    errors: 0,
    reason: 0,
    value: 0,
    channel: 0,
};
const fn pair(length: u16, packets: u8) -> Pair {
    Pair { length, packets }
}
#[test]
fn descriptor_wire_and_runs() {
    let pairs = [pair(42, 3), pair(43, 7), pair(45, 1)];
    let status = Status {
        reason: 4,
        value: 3,
        channel: 5,
        errors: 0x102,
        ..OK
    };
    let c = Coalesced::new(status, &pairs).unwrap();
    let h = [
        2, 0xb0, 0x34, 0x50, 0, 42, 2, 3, 0, 43, 1, 7, 0, 45, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0,
    ];
    assert_eq!(h, c.bytes());
    assert_eq!(c.status(), status);
    assert_eq!(c.entries(), pairs);
    assert_eq!(c.packets(), 11);
    assert!(!c.recheck());
    let e = Envelope::new(23, false, Metadata::Coalesced(c), 72, 3).unwrap();
    let mut b = [0xcc; 107];
    e.write(&[11; 72], &mut b).unwrap();
    assert_eq!(&b[..4], &[0x43, 23, 0, 75]);
    assert_eq!(b[4..32], h);
    assert_eq!(Mode::V5.parse(&b).unwrap().envelope(), e);
    let mut iter = c.segments(40, 72).unwrap();
    assert_eq!(iter.len(), 11);
    let expected = [
        (0, 1, 2, false),
        (1, 1, 2, true),
        (2, 1, 2, false),
        (3, 5, 15, false),
        (8, 1, 3, true),
        (9, 1, 3, false),
        (10, 1, 5, false),
    ];
    let mut data = 0;
    for (index, count, bytes, error) in expected {
        let run = iter.next_run().unwrap();
        assert_eq!(
            (run.first.index, run.count, run.bytes, run.first.error),
            (index, count, bytes, error)
        );
        assert_eq!(run.last, index == 10);
        assert_eq!(run.first.offset, data);
        assert_eq!(run.first.start, 40 + data);
        data += run.bytes;
    }
    assert_eq!(data, 32);
    assert_eq!(iter.len(), 0);
    assert_eq!(iter.next_run(), None);
}
#[test]
fn error_map_beyond_last_length_entry() {
    let errors = 1 | (1u64 << 47);
    let c = Coalesced::new(Status { errors, ..OK }, &[pair(41, 48)]).unwrap();
    let h = c.bytes();
    assert_eq!(h[6], 1);
    assert_eq!(h[26], 128);
    assert_eq!(h[27], 0);
    let got = Coalesced::read(&h).unwrap();
    assert_eq!(got, c);
    let mut iter = got.segments(40, 88).unwrap();
    assert!(iter.next().unwrap().error);
    assert_eq!(iter.next_run().unwrap().count, 46);
    assert!(iter.next_run().unwrap().first.error);
    assert_eq!(iter.next(), None);
}
#[test]
fn descriptor_rejects_impossible_lengths() {
    let good = [pair(28, 1)];
    for p in [
        &[][..],
        &[pair(0, 1)],
        &[pair(28, 0)],
        &[pair(28, 49)],
        &[pair(28, 48), pair(29, 1)],
        &[good[0]; 7],
    ] {
        assert_eq!(Coalesced::new(OK, p), Err(Error::Coalescing));
    }
    for status in [
        Status { errors: 2, ..OK },
        Status { reason: 16, ..OK },
        Status { value: 16, ..OK },
        Status { channel: 16, ..OK },
    ] {
        assert_eq!(Coalesced::new(status, &good), Err(Error::Coalescing));
    }
    let c = Coalesced::new(OK, &good).unwrap();
    for (header, n) in [
        (0, 28),
        (27, 29),
        (29, 29),
        (28, 27),
        (28, 65536),
        (usize::MAX, usize::MAX),
    ] {
        assert_eq!(c.segments(header, n).unwrap_err(), Error::Geometry);
    }
    let s = c.segments(28, 28).unwrap().next().unwrap();
    assert!(s.last);
    assert_eq!(s.data, 0);
    for (i, v) in [(1, 0), (1, 0x70), (7, 49), (11, 1), (26, 1)] {
        let mut b = c.bytes();
        b[i] = v;
        assert_eq!(Coalesced::read(&b), Err(Error::Coalescing));
    }
}
#[test]
fn checksum_workaround() {
    for (reason, value, recheck) in [
        (0, 0, false),
        (3, 0, false),
        (3, 1, true),
        (3, 3, true),
        (3, 4, false),
        (4, 0, true),
        (5, 2, false),
    ] {
        let s = Status {
            reason,
            value,
            ..OK
        };
        assert_eq!(
            Coalesced::new(s, &[pair(65, 1)]).unwrap().recheck(),
            recheck
        );
        assert!(!Coalesced::new(s, &[pair(65, 2)]).unwrap().recheck());
    }
}
proptest! {
 #[test]
 fn complete_coverage(headers in 20u16..120, groups in proptest::collection::vec((0..220u16,1..=8u8),1..=6),errors in any::<u64>()){
 let pairs:Vec<_>=groups.iter().map(|&(length,count)|pair(headers+length,count)).collect();
 let n=groups.iter().map(|&(len,count)|u32::from(len)*u32::from(count)).sum::<u32>() as usize+usize::from(headers);
 let packets=groups.iter().map(|pair|pair.1).sum::<u8>();
 let status=Status{errors:errors&((1u64<<packets)-1),..OK};
 let c=Coalesced::new(status,&pairs).unwrap();let decoded=Coalesced::read(&c.bytes()).unwrap();prop_assert_eq!(decoded,c);
 let segments=decoded.segments(usize::from(headers),n).unwrap();
 let mut offset=headers;
 for (index,s) in segments.enumerate(){
 prop_assert_eq!(s.start,offset);prop_assert_eq!(s.index as usize,index);prop_assert_eq!(s.length,headers+s.data);prop_assert_eq!(s.error,errors&(1u64<<index)!=0);prop_assert_eq!(s.last,s.index+1==packets);
 offset+=s.data;
 }
 prop_assert_eq!(usize::from(offset),n);
 }
}

#[test]
fn second_entry_and_sparse_error_bytes() {
    let entries = [pair(41, 1), pair(52, 31)];
    let descriptor = Coalesced::new(
        Status {
            errors: 65543,
            channel: 4,
            value: 2,
            reason: 3,
            ..OK
        },
        &entries,
    )
    .unwrap();
    let wire = descriptor.bytes();
    assert_eq!(
        wire[..16],
        [2, 0xa0, 0x23, 0x40, 0, 41, 7, 1, 0, 52, 0, 31, 0, 0, 1, 0]
    );
    let got = Coalesced::read(&wire).unwrap();
    assert_eq!(got.entries(), entries);
}
