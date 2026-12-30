//! WCN3990 wake reports in a CE2 callback and as standalone WMI events.
use super::{Event, Inject, Owner, Rx, Sleep, State};
use ath10k::{
    Error, Fault,
    wmi::{
        event::Wake,
        offload::Refresh,
        wake::{Bitmap, ChannelSwitch, Payload, Report},
    },
};
use eth::MacAddr;
use proptest::prelude::*;

fn field(tag: u16, value: &[u8]) -> Vec<u8> {
    let bytes = value.len().next_multiple_of(4);
    let mut out = (bytes as u16).to_le_bytes().to_vec();
    out.extend_from_slice(&tag.to_le_bytes());
    out.extend_from_slice(value);
    out.resize(4 + bytes, 0xcc);
    out
}
fn words(tag: u16, v: &[u32]) -> Vec<u8> {
    field(
        tag,
        &v.iter().flat_map(|x| x.to_le_bytes()).collect::<Vec<_>>(),
    )
}
fn message(id: u32, body: &[u8]) -> Vec<u8> {
    let mut out = id.to_le_bytes().to_vec();
    out.extend_from_slice(body);
    out
}
fn wake(reason: u32) -> Vec<u8> {
    message(0x13001, &words(49, &[1, 0, reason, 234, 7]))
}
pub(super) fn packet(reason: u32, bytes: &[u8]) -> Vec<u8> {
    let mut out = wake(reason);
    out.extend_from_slice(&field(18, &[]));
    out.extend_from_slice(&field(17, &message(bytes.len() as u32, bytes)));
    out
}

#[test]
fn legacy_and_extended_wake_summaries() {
    let legacy = message(0x13001, &words(49, &[u32::MAX, 0, u32::MAX, 0]));
    let info = Report::parse(&legacy).unwrap();
    assert_eq!(info.wake.reason, u32::MAX);
    assert_eq!(info.delayed, None);
    assert_eq!(info.payload, None);
    assert_eq!(Event::parse(&legacy), Ok(Event::Wake(info.wake)));
    let mut bytes = wake(9);
    bytes.extend_from_slice(&field(18, &words(50, &[0, 5, 1400])));
    bytes.extend_from_slice(&field(17, &message(3, b"abc")));
    bytes.extend_from_slice(&field(18, &[]));
    let gtk = words(59, &[1, 2, 3, 4, 5]);
    bytes.extend_from_slice(&field(18, &gtk));
    let report = Report::parse(&bytes).unwrap();
    assert_eq!(
        report.wake,
        Wake {
            vdev: 1,
            flags: 0,
            reason: 9,
            length: 234
        }
    );
    assert_eq!(report.delayed, Some(7));
    assert_eq!(
        report.bitmap,
        Some(Bitmap {
            flags: 0,
            value: 5,
            original: 1400
        })
    );
    assert_eq!(report.payload, Some(Payload::Data(b"abc")));
    let status = Refresh {
        vdev: 1,
        flags: 2,
        count: 3,
        replay: 5 << 32 | 4,
    };
    assert_eq!(report.refresh, Some(status));
    assert_eq!(
        Event::parse(&message(0x19001, &gtk)),
        Ok(Event::Gtk(status))
    );
    assert_eq!(
        Report::parse(&packet(38, &[1, 2, 3])).unwrap().payload,
        Some(Payload::Management(&[1, 2, 3]))
    );
    assert_eq!(Report::parse(&packet(2, &[])).unwrap().payload, None);
    assert_eq!(Report::parse(&packet(0xe0, &[3; 4])).unwrap().payload, None);
}

#[test]
fn embedded_events_match_standalone_notifications() {
    let mut roam = words(48, &[1, 7, (-65_i32).cast_unsigned(), 9, 0, 5]);
    roam.extend_from_slice(&field(17, b"frame"));
    let cases = [
        (1, 0xb001, words(48, &[1, 3, 5])),
        (2, 0xb001, roam),
        (24, 0xb001, words(48, &[1, 5, 13, 4])),
        (27, 0x6001, words(43, &[0x0302_0100, 0x0504, 3, 56])),
        (
            30,
            0x1d014,
            words(405, &[1, 123, 4, 45, 0x0302_0100, 0x0504]),
        ),
    ];
    for (reason, id, body) in cases {
        let direct = message(id, &body);
        let nested = packet(reason, &body);
        let event = Event::parse(&direct).unwrap();
        assert_eq!(
            Report::parse(&nested).unwrap().payload,
            Some(Payload::Event(event))
        );
        if reason == 2 {
            let Event::Notification(v) = event else {
                panic!()
            };
            assert_eq!(v.frame, b"frame");
        }
    }
}

#[test]
fn networks_channel_switch_and_disconnect() {
    let scan = packet(33, &words(191, &[1]));
    assert_eq!(
        Report::parse(&scan).unwrap().payload,
        Some(Payload::ScanComplete(1))
    );
    let gone = packet(63, &words(917, &[1, 9]));
    assert_eq!(
        Report::parse(&gone).unwrap().payload,
        Some(Payload::Disconnect(1, 9))
    );
    let mut csa = [0u8; 52];
    csa[12..18].copy_from_slice(&[2, 3, 4, 5, 6, 7]);
    csa[20..25].copy_from_slice(&[37, 3, 1, 36, 7]);
    csa[28..34].copy_from_slice(&[60, 4, 1, 115, 40, 7]);
    for flags in [1, 2, 3] {
        csa[48] = flags;
        let value = if flags == 2 {
            (Some(115), 40)
        } else {
            (None, 36)
        };
        let expected = ChannelSwitch {
            bssid: MacAddr([2, 3, 4, 5, 6, 7]),
            mode: 1,
            class: value.0,
            channel: value.1,
            count: 7,
        };
        let bytes = packet(13, &field(58, &csa));
        assert_eq!(
            Report::parse(&bytes).unwrap().payload,
            Some(Payload::Switch(expected))
        );
        // The same structure comes as an event of its own.
        assert_eq!(
            Event::parse(&message(0x1a001, &field(58, &csa))),
            Ok(Event::Switch(expected))
        );
    }
    csa[21] = 2;
    assert!(Report::parse(&packet(13, &field(58, &csa))).is_err());
    assert!(Report::parse(&packet(13, &field(58, &csa[..48]))).is_err());
    assert!(Event::parse(&message(0x1a001, &field(58, &csa))).is_err());
    assert!(Event::parse(&message(0x1a001, &field(58, &csa[..48]))).is_err());
}

#[test]
fn malformed_arrays_lengths_and_identities() {
    let mut duplicate = wake(9);
    duplicate.extend_from_slice(&field(18, &words(50, &[1, 2, 3])));
    let mut overrun = packet(3, b"abc");
    let last = overrun.len();
    overrun[last - 8..last - 4].copy_from_slice(&u32::MAX.to_le_bytes());
    let mut unaligned = packet(3, b"abc");
    unaligned[last - 12..last - 10].copy_from_slice(&7u16.to_le_bytes());
    unaligned.pop();
    let mut truncated = words(48, &[1, 5, 6]);
    truncated.extend_from_slice(&[4, 0, 18, 0]);
    let mut repeated = words(48, &[1, 5, 6]);
    repeated.extend_from_slice(&words(48, &[2, 4, 6]));
    for bytes in [
        message(0x13003, &words(406, &[1])),
        message(0x13001, &words(49, &[1, 2, 3])),
        message(0x13001, &words(49, &[4, 2, 3, 0, 0])),
        [
            wake(9),
            field(
                18,
                &[words(50, &[0, 1, 8]), words(59, &[1, 2, 3, 4, 5])].concat(),
            ),
        ]
        .concat(),
        overrun,
        unaligned,
        [wake(9), words(49, &[1, 2, 3, 4])].concat(),
        [duplicate, field(18, &words(50, &[1, 2, 3]))].concat(),
        [wake(9), field(18, &words(50, &[1, 2]))].concat(),
        [wake(9), field(18, &[16, 0, 50, 0])].concat(),
        [wake(9), field(18, &words(59, &[2, 3, 4, 5, 6]))].concat(),
        [packet(9, b"a"), field(17, &[])].concat(),
        [packet(9, b"a"), field(18, &words(50, &[1, 2, 3]))].concat(),
        packet(2, &truncated),
        packet(2, &repeated),
        packet(2, &words(48, &[2, 3, 4])),
        packet(2, &words(43, &[1, 2])),
        packet(27, &words(43, &[1])),
        packet(30, &words(405, &[1, 2, 64, 4, 5, 6])),
        packet(33, &words(191, &[])),
        packet(63, &words(917, &[1])),
        packet(63, &words(917, &[0, 2])),
    ] {
        assert!(Report::parse(&bytes).is_err(), "{bytes:?}");
    }
}

#[test]
fn queued_report_is_delivered_before_new_sleep_and_cannot_ack_resume() {
    let mut t = Owner::new();
    let old = packet(9, b"old");
    t.s.with_device(|m, cx| m.event(cx, &old));
    let mut stale = 0;
    t.s.run(t.mlme.suspend(
        &mut t.c,
        &t.s,
        Sleep::Wireless,
        &t.plane,
        &mut t.memory.workspace(),
        |msg| {
            if let Rx::Wmi(bytes) = msg {
                assert_eq!(Report::parse(bytes)?.payload, Some(Payload::Data(b"old")));
                stale += 1;
            }
            Ok(())
        },
    ))
    .unwrap();
    assert_eq!(stale, 1);
    assert_eq!(t.mlme.wake(), None);
    assert!(!t.c.wake_pending(&t.s).unwrap());
    t.fault(Inject::DropEvent(0x13001));
    let mut observed = 0;
    let new = packet(10, b"new");
    t.s.with_device(|m, cx| m.event(cx, &new));
    let result =
        t.s.run(
            t.mlme
                .resume(&mut t.c, &t.s, &mut t.memory.workspace(), |msg| {
                    if let Rx::Wmi(bytes) = msg {
                        assert_eq!(Report::parse(bytes)?.payload, Some(Payload::Data(b"new")));
                        observed += 1;
                    }
                    Ok(())
                }),
        )
        .unwrap()
        .unwrap();
    assert_eq!((observed, result.reason), (1, 10));
}

#[test]
fn malformed_extra_does_not_require_a_duplicate_resume_command() {
    let mut t = Owner::new();
    t.suspend(Sleep::Wireless).unwrap();
    t.fault(Inject::DropEvent(0x13001));
    let bad = packet(2, &words(48, &[2, 3, 4]));
    t.s.with_device(|m, cx| m.event(cx, &bad));
    let result = t.s.run(
        t.mlme
            .resume(&mut t.c, &t.s, &mut t.memory.workspace(), |msg| {
                if let Rx::Wmi(bytes) = msg {
                    Report::parse(bytes)?;
                }
                Ok(())
            }),
    );
    assert_eq!(result, Err(Error::Device(Fault::Protocol)));
    assert_eq!(t.c.state(), State::Resuming);
    assert_eq!(t.resume().unwrap().unwrap().reason, 2);
    assert_eq!(t.c.state(), State::Running);
    t.s.with_device(|m, _| assert_eq!(m.radio().commands, [1, 0x13004, 0x13005]));
}

proptest! {
    #[test]
    fn captured_length_and_padding(
        bytes in proptest::collection::vec(any::<u8>(), 1..=148),
        offset in 0..4usize,
        claimed in prop_oneof![0..=155u32, any::<u32>()],
    ) {
        let mut msg = vec![0xdd;offset];
        msg.extend_from_slice(&packet(9,&bytes));
        let expected = Report::parse(&msg[offset..]).unwrap();
        prop_assert_eq!(expected.payload, Some(Payload::Data(bytes.as_slice())));
        let size_offset = offset + 36;
        msg[size_offset..size_offset+4].copy_from_slice(&claimed.to_le_bytes());
        let result = Report::parse(&msg[offset..]);
        let available = msg.len() - size_offset - 4;
        prop_assert_eq!(result.is_ok(), claimed as usize <= available);
        if let Ok(report) = result {
            let value = &msg[size_offset+4..][..claimed as usize];
            prop_assert_eq!(report.payload, (!value.is_empty()).then_some(Payload::Data(value)));
        }
    }
    #[test]
    fn arbitrary_event_suffix(
        reason in prop_oneof![1..=39u32, Just(63), any::<u32>()],
        bytes in proptest::collection::vec(any::<u8>(),0..256),
    ) {
        let mut msg = wake(reason);
        msg.extend_from_slice(&bytes);
        for input in [msg, packet(reason, &bytes)] {
            if let Ok(report) = Report::parse(&input) {
                prop_assert_eq!(Event::parse(&input), Ok(Event::Wake(report.wake)));
            }
        }
    }
}
