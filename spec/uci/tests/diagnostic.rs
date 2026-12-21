//! Android capture report vectors in HAL payload order.
use proptest::prelude::*;
use uci::{
    Error, Id, Kind, Message, Notice,
    diagnostic::{Angle, Metric, Path, Report, Segment, Window},
};

fn payload() -> Vec<u8> {
    let mut b = vec![
        1, 2, 0, 0, 5, 0, 0, 0, 2, 7, 3, 0x18, 2, 0, 2, 0, 24, 97, 1, 8, 0, 0xff, 0xff, 0x00, 0x80,
        0x9a, 0x04, 99, 0, 2, 1, 1, 3, 2, 36, 0, 2,
    ];
    for len in [3_u8, 0] {
        b.extend_from_slice(&[1, 0, 2, 1, 3, 2, 0, 4, 1, 5, 4, 0, 5, 2, len, 0]);
        b.extend_from_slice(&[10, 20, 30][..usize::from(len)]);
    }
    b.extend_from_slice(&[
        6, 17, 0, 0x2c, 1, 2, 3, 4, 1, 0, 2, 1, 3, 2, 0, 4, 1, 5, 4, 0, 0x99, 3, 0, 4, 5, 6,
    ]);
    b
}

#[test]
fn frame_stream() {
    let raw = payload();
    for i in 0..raw.len() {
        assert!(Report::parse(&raw[..i]).is_err(), "truncated at {i}");
    }
    let Notice::Diagnostics(d) = Notice::parse(Message {
        id: Id {
            kind: Kind::Notification,
            group: 12,
            opcode: 2,
        },
        payload: &raw,
    })
    .unwrap() else {
        panic!()
    };
    assert_eq!((d.token, d.sequence), (513, 5));
    let mut frames = d.frames();
    let a = frames.next().unwrap();
    assert_eq!((a.message, a.action, a.antennas), (7, 3, 0x18));
    let mut metrics = a.metrics();
    assert_eq!(metrics.next(), Some(Metric::Rssi(&[24, 97])));
    let Metric::Angles(angles) = metrics.next().unwrap() else {
        panic!()
    };
    assert_eq!(
        angles.measurements().collect::<Vec<_>>(),
        [Angle {
            tdoa: -1,
            pdoa: i16::MIN,
            aoa: 1178,
            fom: 99,
            kind: 0
        }]
    );
    assert_eq!(metrics.next(), None);
    let mut b = frames.next().unwrap().metrics();
    assert!(frames.next().is_none());
    let Metric::Impulses(cir) = b.next().unwrap() else {
        panic!()
    };
    let first = Path {
        index: 1,
        level: 258,
        time: 515,
    };
    let peak = Path {
        index: 1024,
        level: 1281,
        time: 4,
    };
    let w = Window {
        first,
        peak,
        offset: 5,
        samples: 2,
        data: &[10, 20, 30],
    };
    assert_eq!(
        cir.windows().collect::<Vec<_>>(),
        [w, Window { data: &[], ..w }]
    );
    let Metric::Segments(segments) = b.next().unwrap() else {
        panic!()
    };
    assert_eq!(
        segments.measurements().collect::<Vec<_>>(),
        [Segment {
            segment: 4,
            controller: true,
            receiver: 2,
            noise: 513,
            level: 1027,
            first,
            peak
        }]
    );
    assert_eq!(b.next(), Some(Metric::Raw(0x99, &[4, 5, 6])));
    assert_eq!(b.next(), None);
}

fn single(tag: u8, bytes: &[u8]) -> Vec<u8> {
    let mut p = vec![0; 8];
    p.extend_from_slice(&[1, 3, 2, 1, 1, tag]);
    p.extend_from_slice(&(bytes.len() as u16).to_le_bytes());
    p.extend_from_slice(bytes);
    p
}

#[test]
fn validates_all_widths_and_counts() {
    let mut raw = payload();
    raw.push(0);
    assert_eq!(Report::parse(&raw), Err(Error::Length));
    for (tag, n) in [(1, 7), (6, 16)] {
        assert_eq!(Report::parse(&single(tag, &vec![0; n])), Err(Error::Length));
    }
    assert_eq!(Report::parse(&single(2, &[])), Err(Error::Short));
    assert_eq!(Report::parse(&single(2, &[0, 0])), Err(Error::Length));
    let mut cir = [0; 17];
    cir[0] = 1;
    cir[15] = 1;
    assert_eq!(Report::parse(&single(2, &cir)), Err(Error::Short));
    cir[15] = 0;
    assert!(Report::parse(&single(2, &cir)).is_ok());
    let mut segment = [0; 17];
    for id in 0_u8..=255 {
        segment[0] = id;
        assert_eq!(Report::parse(&single(6, &segment)).is_ok(), id & 7 < 5);
    }
}

proptest! {
 #[test]
 fn opaque_metrics(payload in prop::collection::vec(any::<u8>(),0..900),id in 32_u8..=255){
 let bytes=single(id,&payload);
 let report=Report::parse(&bytes).unwrap();
 let frame=report.frames().next().unwrap();
 prop_assert_eq!(frame.metrics().next(),Some(Metric::Raw(id,&payload)));
 }
}
