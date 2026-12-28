//! Known messages and properties of the decoders.
use proptest::prelude::*;
use scmi::{FastChannel, Header, Kind, Name, Refusal, Version, base, perf, shmem};

const V2: Version = Version(0x2_0000);
const V4: Version = Version(0x4_0000);

#[test]
fn header() {
    // PERF_LEVEL_SET with token 5.
    let h = Header::command(perf::PROTOCOL, perf::LEVEL_SET, 5);
    assert_eq!(h.pack(), 5 << 18 | 0x13 << 10 | 7);
    let n = Header::unpack(0x13 << 10 | 3 << 8).unwrap();
    assert_eq!((n.kind, n.message), (Kind::Notification, 0));
    assert_eq!(Header::unpack(1 << 8), None);
    // Tokens wrap at ten bits.
    assert_eq!(Header::command(1, 2, 0x405).token, 5);
}
#[test]
fn memory_layout() {
    // The channels of the SM8850: 0x200 bytes for one platform, 0x80 for
    // the other.
    assert_eq!(shmem::payload_words(0x200), 121);
    assert_eq!(shmem::payload_words(0x80), 25);
    assert_eq!(shmem::payload_words(3), 0);
    assert_eq!(shmem::length(2), 12);
    assert_eq!(shmem::words(3), 0);
}
#[test]
fn refusals() {
    assert_eq!(Refusal::check(0), Ok(()));
    assert_eq!(Refusal::check(u32::MAX), Err(Refusal::NotSupported));
    assert_eq!(
        Refusal::check((-10i32).cast_unsigned()),
        Err(Refusal::Protocol)
    );
    assert_eq!(
        Refusal::check((-11i32).cast_unsigned()),
        Err(Refusal::Other(-11))
    );
    assert_eq!(Refusal::Other(7).to_string(), "status 7");
    assert_eq!(Refusal::Busy.to_string(), "busy");
}
#[test]
fn base_attributes_and_names() {
    let a = base::Attributes::parse(&[0x0203]).unwrap();
    assert_eq!((a.protocols, a.agents), (3, 2));
    assert_eq!(base::Attributes::parse(&[]), None);
    let words = [*b"Qual", *b"comm", [0; 4], *b"junk"].map(u32::from_le_bytes);
    assert_eq!(Name::from_words(words).as_bytes(), b"Qualcomm");
    assert_eq!(Name([b'x'; 16]).as_bytes().len(), 16);
}
#[test]
fn perf_attributes() {
    let parse = |w, v| perf::Attributes::parse(&[w], v).unwrap();
    assert_eq!(parse(1 << 16 | 2, V2).domains, 2);
    assert_eq!(parse(1 << 16, V2).power, perf::PowerScale::Milliwatts);
    // The second bit means nothing before version 3.
    assert_eq!(parse(1 << 17, V2).power, perf::PowerScale::Abstract);
    assert_eq!(parse(1 << 17, V4).power, perf::PowerScale::Microwatts);
}
fn domain(flags: u32, khz: u32, level: u32, v: Version) -> perf::Domain {
    let reply = [flags, 0xfff0_0014, khz, level, 0, 0, 0, 0];
    perf::Domain::parse(&reply, v).unwrap()
}
#[test]
fn frequency_of_a_level() {
    let level = perf::Level {
        perf: 1200,
        khz: 999,
        index: 3,
        ..perf::Level::default()
    };
    let d = domain(3 << 30, 2_400_000, 2400, V2);
    assert!(d.set_level && d.set_limits && !d.fast_channels);
    assert_eq!(d.rate_limit_us, 20);
    assert_eq!((d.hz(&level), d.value(&level)), (1_200_000_000, 1200));
    // Without a sustained level the performance value counts as kHz.
    assert_eq!(domain(0, 0, 2400, V2).hz(&level), 1_200_000);
    assert_eq!(domain(0, 5, 0, V2).hz(&level), 1_200_000);
    let d = domain(1 << 25, 2_400_000, 2400, V4);
    assert_eq!((d.hz(&level), d.value(&level)), (999_000, 3));
    // Version 3 has no indexed levels.
    assert!(!domain(1 << 25, 0, 0, Version(0x3_0000)).indexed);
}
#[test]
fn levels() {
    let old = [2 | 7 << 16, 10, 20, 30, 11, 21, 0xffff_001f];
    let l = perf::Levels::parse(&old, V2).unwrap();
    assert_eq!(l.remaining, 7);
    let got: Vec<_> = l.iter().map(|l| (l.perf, l.power, l.latency_us)).collect();
    assert_eq!(got, [(10, 20, 30), (11, 21, 31)]);
    let new = [1, 10, 20, 30, 40, 50];
    let l = perf::Levels::parse(&new, V4)
        .unwrap()
        .iter()
        .next()
        .unwrap();
    assert_eq!((l.khz, l.index), (40, 50));
    assert!(perf::Levels::parse(&old[..6], V2).is_none());
    assert!(perf::Levels::parse(&[], V2).is_none());
}
#[test]
fn events() {
    assert_eq!(
        perf::Event::parse(0, &[9, 1, 30, 10]),
        Some(perf::Event::Limits {
            domain: 1,
            max: 30,
            min: 10
        })
    );
    assert_eq!(
        perf::Event::parse(1, &[9, 1, 20]),
        Some(perf::Event::Level {
            domain: 1,
            level: 20
        })
    );
    assert_eq!(perf::Event::parse(1, &[9, 1]), None);
    assert_eq!(perf::Event::parse(2, &[0; 4]), None);
}
#[test]
fn fast_channel() {
    let r = [
        1 | 2 << 1,
        0xfff0_0007,
        0x1000,
        1,
        4,
        0x2000,
        2,
        0x10,
        0,
        0xf,
        0,
    ];
    let c = FastChannel::parse(&r).unwrap();
    assert_eq!((c.address, c.bytes, c.rate_limit_us), (0x1_0000_1000, 4, 7));
    let d = c.doorbell.unwrap();
    assert_eq!((d.address, d.width), (0x2_0000_2000, 4));
    assert_eq!(d.value(0xabcd), 0x1d);
    assert_eq!(FastChannel::parse(&[0; 11]).unwrap().doorbell, None);
    assert_eq!(FastChannel::parse(&r[..10]), None);
}
proptest! {
    #[test]
    fn decoders_take_any_words(reply in prop::collection::vec(any::<u32>(), 0..40), v: u32, m: u8) {
        let v = Version(v);
        let _ = base::Attributes::parse(&reply);
        let _ = perf::Attributes::parse(&reply, v);
        let _ = perf::Domain::parse(&reply, v);
        let _ = perf::Event::parse(m, &reply);
        let _ = FastChannel::parse(&reply);
        if let Some(l) = perf::Levels::parse(&reply, v) {
            prop_assert_eq!(l.iter().count(), usize::from(reply[0] as u16));
        }
    }
}
