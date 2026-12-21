//! DMA report and telemetry hostile-input cases.
use gcip::{
    Error,
    telemetry::{self, Level, Snapshot},
    usage::{Core, Metric, Report, Sample, Utilization},
};
use proptest::prelude::*;

fn word(data: &mut [u8], off: usize, n: u32) {
    data[off..off + 4].copy_from_slice(&n.to_le_bytes());
}
fn log(offset: usize, payload: &[u8]) -> [u8; 256] {
    let mut data = [0; 256];
    data[..128].copy_from_slice(&telemetry::header(256).unwrap());
    word(&mut data, 0, offset as u32);
    let end = offset + 14 + payload.len();
    let tail = end % 128 + (end / 128) * 256;
    word(&mut data, 64, tail as u32);
    word(&mut data, 68, 5);
    let mut entry = [0; 14];
    entry[..2].copy_from_slice(&(-2i16).to_le_bytes());
    entry[2..4].copy_from_slice(&(payload.len() as u16).to_le_bytes());
    entry[4..12].copy_from_slice(&123u64.to_le_bytes());
    entry[12..].copy_from_slice(&456u16.to_le_bytes());
    for (i, b) in entry.iter().chain(payload).enumerate() {
        data[128 + (offset + i) % 128] = *b;
    }
    data
}
#[test]
fn exact_wrap_and_all_header_splits() {
    for start in 0..128 {
        let data = log(start, b"sixteen bytes!!!");
        let mut s = Snapshot::parse(&data).unwrap();
        assert_eq!(s.available(), 30);
        assert_eq!(s.dropped(), 5);
        let mut dst = [0; 16];
        let r = s.log(&data, &mut dst).unwrap().unwrap();
        assert_eq!(Level::from_raw(r.code), Some(Level::Error));
        assert_eq!((r.length, r.timestamp, r.crc), (16, 123, 456));
        assert_eq!(&dst, b"sixteen bytes!!!");
        assert_eq!(s.available(), 0);
        assert_eq!(s.head(), s.tail());
        assert_eq!(s.log(&data, &mut dst), Ok(None));
    }
}

#[test]
fn failed_log_read_never_consumes_a_partial_entry() {
    let mut data = log(115, b"three");
    let mut s = Snapshot::parse(&data).unwrap();
    let before = s;
    let mut small = [5; 2];
    assert_eq!(s.log(&data, &mut small), Err(Error::Space));
    assert_eq!(small, [5; 2]);
    assert_eq!(s, before);
    data[128 + 117] = 14;
    assert_eq!(s.log(&data, &mut [0; 50]), Err(Error::Length));
    assert_eq!(s, before);
    data[128 + 117] = 0;
    assert_eq!(s.log(&data, &mut [0; 50]), Err(Error::Length));
    s.discard();
    assert_eq!(s.head(), before.tail());
    assert_eq!(s.available(), 0);
}

#[test]
fn full_trace_and_malformed_headers() {
    let mut data = log(88, &[177; 114]);
    let mut s = Snapshot::parse(&data).unwrap();
    assert_eq!(s.available(), 128);
    s.read(&data, &mut [0; 14]).unwrap();
    let mut payload = [0; 114];
    s.read(&data, &mut payload).unwrap();
    assert_eq!(payload, [177; 114]);
    assert_eq!(s.read(&data, &mut [0]), Err(Error::Length));
    word(&mut data, 64, 128);
    assert_eq!(Snapshot::parse(&data), Err(Error::Ring));
    word(&mut data, 4, 512);
    assert_eq!(Snapshot::parse(&data), Err(Error::Size));
    assert_eq!(Snapshot::parse(&data[..127]), Err(Error::Length));
    assert!(telemetry::header(128).is_err());
    assert!(telemetry::header(768).is_err());
}

fn report(version: u16) -> [u8; 240] {
    let mut b = [0; 240];
    word(&mut b, 0, 16 | (u32::from(version) << 16));
    word(&mut b, 4, 7);
    word(&mut b, 8, 32);
    for i in 0..7 {
        let off = 16 + 32 * i;
        word(&mut b, off, i as u32 + 1);
        word(&mut b, off + 8, 8);
        word(&mut b, off + 12, 5);
        word(&mut b, off + 16, 9);
        word(&mut b, off + 20, 0x0201);
    }
    b
}

#[test]
fn metric_versions_padding_and_extensions() {
    for version in [2, 3, 4] {
        let b = report(version);
        let r = Report::parse(&b).unwrap();
        assert_eq!(r.version(), version);
        let mut m = r.metrics();
        assert_eq!(m.len(), 7);
        assert_eq!(
            m.next(),
            Some(Metric::Core(Core {
                uid: 8,
                frequency: 5,
                duration: 9,
                component: if version == 2 { 1 } else { 2 }
            }))
        );
        assert_eq!(
            m.next(),
            Some(Metric::Utilization(Utilization {
                kind: 8,
                value: 5,
                component: if version == 2 { 0 } else { 9 }
            }))
        );
        let sample = Sample {
            kind: 8,
            value: 0x9_0000_0005,
            component: 1,
        };
        assert_eq!(m.next(), Some(Metric::Counter(sample)));
        assert_eq!(m.next(), Some(Metric::Stack(8, 5)));
        assert_eq!(m.next(), Some(Metric::Watermark(sample)));
        assert_eq!(m.next(), Some(Metric::Frequency(8)));
        assert_eq!(m.next(), Some(Metric::Other(7, &b[216..])));
        assert_eq!(m.next(), None);
    }
}

#[test]
fn invalid_version_count_and_stride() {
    assert_eq!(Report::parse(&report(1)).unwrap_err(), Error::Header);
    let mut b = report(2);
    assert_eq!(Report::parse(&b[..239]).unwrap_err(), Error::Length);
    word(&mut b, 8, 23);
    assert_eq!(Report::parse(&b).unwrap_err(), Error::Header);
    word(&mut b, 8, u32::MAX);
    word(&mut b, 4, u32::MAX);
    assert_eq!(Report::parse(&b).unwrap_err(), Error::Length);
}

proptest! {
    #[test]
    fn log_roundtrip(offset in 0usize..128,bytes in prop::collection::vec(any::<u8>(),1..115)){
        let data=log(offset,&bytes);
        let mut s=Snapshot::parse(&data).unwrap();
        let mut copied=[0;114];
        let r=s.log(&data,&mut copied).unwrap().unwrap();
        prop_assert_eq!(&copied[..usize::from(r.length)],&bytes);
        prop_assert_eq!(s.head(),s.tail());
    }
}
