//! Translation of user-space map requests.
use gpr::Header;
use proptest::prelude::*;
use q6apm::relay::{MAX_PACKET, translate};
fn request(opcode: u32, body: &[u32]) -> Vec<u8> {
    let body: Vec<u8> = body.iter().flat_map(|w| w.to_le_bytes()).collect();
    let mut b = vec![0; gpr::HEADER + body.len()];
    Header::adsp(0x2001, 1, 3, opcode)
        .encode(&mut b, &body)
        .unwrap();
    b
}
#[test]
fn handles_become_addresses_and_return() {
    for (opcode, body, at) in [
        (0x0100_100c, vec![0x0001_0003, 0, 77, 0, 0x2000], 32),
        (0x0100_1026, vec![5, 5, 0x0001_0003, 2, 77, 0, 0x2000], 40),
    ] {
        let mut b = request(opcode, &body);
        let before = b.clone();
        assert!(translate(&mut b, |_, _| None).is_err());
        assert_eq!(b, before);
        let to_dsp = translate(&mut b, |handle, n| {
            assert_eq!((handle, n), (77, 0x2000));
            Some(0x8_1234_5000)
        });
        assert_eq!(to_dsp, Ok(true));
        assert_eq!(b[at..at + 8], 0x8_1234_5000_u64.to_le_bytes());
        assert_eq!((&b[..at], &b[at + 8..]), (&before[..at], &before[at + 8..]));
        assert_eq!(
            translate(&mut b, |a, _| (a == 0x8_1234_5000).then_some(77)),
            Ok(true)
        );
        assert_eq!(b, before);
    }
}
#[test]
fn other_packets_pass_unchanged() {
    for (opcode, body) in [
        (0x0100_1000, vec![1, 2, 3]),
        // A physical address.
        (0x0100_100c, vec![0x0001_0003, 0x40, 77, 0, 0x2000]),
    ] {
        let mut b = request(opcode, &body);
        let before = b.clone();
        assert_eq!(translate(&mut b, |_, _| panic!()), Ok(false));
        assert_eq!(b, before);
    }
}
#[test]
fn ambiguous_or_oversized_packets_are_refused() {
    // The second region would pass as an address.
    let mut b = request(0x0100_100c, &[0x0002_0003, 0, 1, 0, 0x1000, 2, 0, 0x1000]);
    assert!(translate(&mut b, |_, _| panic!()).is_err());
    let mut b = request(0x0100_100c, &[0x0001_0003, 0, 1, 0]);
    assert!(translate(&mut b, |_, _| panic!()).is_err());
    let mut b = request(1, &[0; (MAX_PACKET - gpr::HEADER) / 4 + 1]);
    assert!(translate(&mut b, |_, _| panic!()).is_err());
}
proptest! {
    #[test]
    fn arbitrary_bytes_never_panic(mut b in prop::collection::vec(any::<u8>(), 0..80)) {
        let _ = translate(&mut b, |a, _| Some(a));
    }
}
