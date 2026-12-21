use crate::{Assistance, Coordinates, Progress, Sentence};
use qmi::{loc::assist::Fragment, radio::Octets};
#[kani::proof]
fn coordinate_domain() {
    let (lat, lon) = kani::any::<(i64, i64)>();
    let valid = (-90_000_000_000..=90_000_000_000).contains(&lat)
        && (-180_000_000_000..=180_000_000_000).contains(&lon);
    assert_eq!(Coordinates::new(lat, lon).is_some(), valid);
}
#[kani::proof]
#[kani::unwind(11)]
fn sentence_delimiter() {
    let b = kani::any::<[u8; 7]>();
    if let Ok(v) = Sentence::parse(&b) {
        assert!(matches!(b[0], b'$' | b'!'));
        assert!(!v.fields().next().unwrap().is_empty());
    }
}
#[kani::proof]
fn first_orbit_part() {
    let size = kani::any::<u32>();
    let parts = kani::any::<u16>();
    let part = kani::any::<u16>();
    let data = Fragment {
        size,
        parts,
        part,
        format: None,
        bytes: Octets(&[0; 16]),
    };
    if let Ok(p) = Progress::next(None, Assistance::Orbits, data) {
        assert_eq!(part, 1);
        assert!(parts >= 1);
        assert_eq!(p.offset, 16);
        assert!(p.offset <= p.size);
        assert_eq!(p.complete(), size == 16);
    }
}

#[kani::proof]
fn orbit_part_advances_exactly_once() {
    let size = kani::any::<u32>();
    let offset = kani::any::<u32>();
    let count = kani::any::<u16>();
    let index = kani::any::<u16>();
    kani::assume(index > 0 && index < count);
    let previous = Progress {
        kind: Assistance::Xtra,
        format: None,
        size,
        offset,
        part: index,
        parts: count,
    };
    let data = Fragment {
        size,
        part: kani::any::<u16>(),
        parts: count,
        format: None,
        bytes: Octets(&[0; 7]),
    };
    if let Ok(next) = Progress::next(Some(previous), Assistance::Xtra, data) {
        assert_eq!(next.part, index + 1);
        assert_eq!(next.offset, offset + 7);
        assert!(next.offset <= size);
        assert_eq!(next.complete(), next.offset == size);
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn batch_token() {
    let token = kani::any::<u32>();
    let value = kani::any::<u32>();
    let mut payload = [1, 4, 0, 0, 0, 0, 0, 2, 4, 0, 0, 0, 0, 0];
    payload[10..].copy_from_slice(&value.to_le_bytes());
    let msg = qmi::Message {
        header: qmi::Header::indication(0x79),
        payload: &payload,
    };
    let action = crate::device::Action::Read { token, count: 1 };
    assert_eq!(action.matches(msg), Ok(token == value));
}
