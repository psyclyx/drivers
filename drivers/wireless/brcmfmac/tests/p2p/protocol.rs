//! Layout vectors independent of the synthetic firmware.
use super::*;
use brcmfmac::wire::wl::p2p::{Notice, opportunistic};
use hw::ByteSource;
use proptest::prelude::*;

fn envelope(kind: Kind, data: &[u8]) -> Event<'_> {
    Event {
        kind,
        data,
        flags: 0,
        status: 0,
        reason: 0,
        auth: 0,
        peer: GROUP,
        name: b"p2p0",
        interface: 0,
        bss: 0,
    }
}

#[test]
fn odd_channel_scan_versions_and_inline_wildcard() {
    let list = [channel(2412), channel(2437), channel(2462)];
    for (version, fixed) in [(1, 64), (2, 72), (3, 72), (4, 80)] {
        for phase in [Phase::Scan, Phase::Search] {
            let mut cmd = search(phase, &list);
            cmd.version = version;
            let n = 12 + fixed + 6;
            let mut bytes = [0x99; 128];
            assert!(cmd.encode(&mut bytes[..n - 1]).is_err());
            assert_eq!(cmd.encode(&mut bytes).unwrap(), n);
            assert_eq!(&bytes[..4], b"E\0\0\0");
            assert_eq!(&bytes[4..12], &[version as u8, 0, 0, 0, 1, 0, 0x34, 0x12]);
            let at = if version == 1 {
                12
            } else {
                assert_eq!(usize::from(bytes.u16_at(14)), fixed);
                16
            };
            assert_eq!(&bytes[at + 36..at + 42], &[255; 6]);
            if phase == Phase::Scan {
                assert_eq!(bytes.u32_at(at), 7);
                assert_eq!(&bytes[at + 4..at + 11], b"DIRECT-");
            } else {
                assert_eq!(&bytes[at..at + 36], &[0; 36]);
            }
            assert_eq!(&bytes[n - 10..n], &[3, 0, 0, 0, 1, 16, 6, 16, 11, 16]);
            assert_eq!(bytes[n], 0x99);
        }
    }
    assert_eq!(
        Mode::Discovery(Phase::Search).encode().unwrap(),
        [2, 0, 0, 0, 0, 0]
    );
    assert_eq!(
        Mode::Listen {
            channel: list[1],
            dwell_ms: 0x1234
        }
        .encode()
        .unwrap(),
        [1, 0, 6, 16, 0x34, 0x12]
    );
    assert!(
        Mode::Listen {
            channel: list[0],
            dwell_ms: 0
        }
        .encode()
        .is_err()
    );
}

#[test]
fn add_uses_primary_and_updates_keep_full_width() {
    let config = config(Role::DynamicOwner);
    assert_eq!(
        config.encode(GROUP, false).unwrap(),
        [2, 1, 2, 3, 4, 6, 2, 0, 36, 0xd0]
    );
    assert_eq!(
        config.encode(GROUP, true).unwrap(),
        [2, 1, 2, 3, 4, 6, 2, 0, 42, 0xe0]
    );
    assert!(config.encode(MacAddr([255; 6]), false).is_err());
    assert!(
        Mode::Listen {
            channel: config.channel,
            dwell_ms: 1
        }
        .encode()
        .is_err()
    );
    assert!(
        search(Phase::Scan, &[config.channel])
            .encode(&mut [0; 128])
            .is_err()
    );
}

#[test]
fn element_and_group_power_framing() {
    let mut out = [0x77; 32];
    for add in [true, false] {
        let n = ELEMENT.encode(&mut out, add).unwrap();
        assert_eq!(n, 12 + ELEMENT.bytes.len());
        assert_eq!(&out[..4], if add { b"add\0" } else { b"del\0" });
        assert_eq!(&out[4..12], &[1, 0, 0, 0, 16, 0, 0, 0]);
        assert_eq!(&out[12..n], ELEMENT.bytes);
        assert!(ELEMENT.encode(&mut out[..n - 1], add).is_err());
    }
    for cut in 0..ELEMENT.bytes.len() {
        assert!(
            Element {
                bytes: &ELEMENT.bytes[..cut],
                ..ELEMENT
            }
            .encode(&mut out, true)
            .is_err()
        );
    }
    for b in [&[221, 4, 0, 0x50, 0xf2, 4], &[221, 4, 0x50, 0x6f, 0x9a, 10]] {
        assert_eq!(
            Element {
                bytes: b,
                ..ELEMENT
            }
            .encode(&mut out, true)
            .unwrap(),
            18
        );
    }
    assert!(
        Element {
            bytes: &[221, 4, 0, 0x50, 0xf2, 1],
            ..ELEMENT
        }
        .encode(&mut out, true)
        .is_err()
    );
    assert_eq!(opportunistic(None).unwrap(), [0, 0]);
    assert_eq!(opportunistic(Some(10)).unwrap(), [1, 10]);
    for w in [0, 9, 128, 255] {
        assert!(opportunistic(Some(w)).is_err());
    }
    let mut schedule = [0; 20];
    let req = Absence::Requested {
        offset: 200_000,
        interval: 80_000,
        duration: 12_000,
        count: 3,
    };
    assert_eq!(req.encode(&mut schedule).unwrap(), 20);
    assert_eq!(&schedule[..4], &[1, 2, 2, 0]);
    assert_eq!(schedule.u32_at(4), 200_000);
    assert_eq!(schedule.u32_at(16), 3);
    assert_eq!(NOA.encode(&mut schedule).unwrap(), 20);
    assert_eq!(&schedule[..4], &[0, 1, 1, 0]);
    assert_eq!(schedule.u32_at(4) + schedule.u32_at(12), 100);
    assert_eq!(schedule.u32_at(16), 255);
    assert_eq!(Absence::Reset.encode(&mut schedule).unwrap(), 4);
    assert_eq!(&schedule[..4], &[0, 255, 0, 0]);
}

pub(super) fn receive(version: u16) -> Vec<u8> {
    let mut bytes = version.to_be_bytes().to_vec();
    if version > 1 {
        bytes.extend([0, if version == 2 { 24 } else { 36 }, 0x10, 6, 0, 0]);
    } else {
        bytes.extend([0x10, 6]);
    }
    bytes.extend((-61i32).to_be_bytes());
    bytes.extend(0x1234_5678u32.to_be_bytes());
    bytes.extend(72u32.to_be_bytes());
    if version > 1 {
        bytes.extend([190, 191, 192, 193]);
    }
    if version == 3 {
        bytes.extend(DEVICE.0);
        bytes.extend(GROUP.0);
    }
    bytes.extend(b"payload");
    bytes
}

#[test]
fn receive_metadata_with_versioned_network_order() {
    for (version, len) in [(1, 16), (2, 24), (3, 36)] {
        let bytes = receive(version);
        for kind in [Kind::P2P_PROBE, Kind::ACTION_RX] {
            for n in 0..=len {
                assert!(Frame::parse(envelope(kind, &bytes[..n])).is_err());
            }
            let view = Frame::parse(envelope(kind, &bytes)).unwrap().unwrap();
            assert_eq!(view.channel, channel(2437));
            assert_eq!((view.rssi, view.rate, view.time), (-61, 72, 0x1234_5678));
            assert_eq!(view.cores, (version >= 2).then_some([-66, -65, -64, -63]));
            assert_eq!(view.addresses, (version == 3).then_some((DEVICE, GROUP)));
            assert_eq!(view.body, b"payload");
        }
    }
    assert_eq!(Frame::parse(envelope(Kind::LINK, &[])), Ok(None));
    assert_eq!(
        Notice::parse(envelope(Kind::IF, &[1, 1, 1, 3, 3])),
        Ok(None)
    );
    assert_eq!(
        Notice::parse(envelope(Kind::IF, &[1, 1, 0, 3, 9])),
        Ok(None)
    );
    assert!(Notice::parse(envelope(Kind::IF, &[1, 1, 0, 0, 3])).is_err());
    let mut e = envelope(Kind::IF, &[1, 1, 0, 3, 3]);
    assert_eq!(Notice::parse(e).unwrap().unwrap().change().bss, 3);
    e.bss = 2;
    assert!(Notice::parse(e).is_err());
}

proptest! {
    #[test]
    fn received_body_is_strictly_bounded(data in proptest::collection::vec(any::<u8>(),0..128), version in 0u16..=4){
        let mut bytes=version.to_be_bytes().to_vec();
        bytes.extend(data);
        if let Ok(Some(frame))=Frame::parse(envelope(Kind::P2P_PROBE,&bytes)){
            let expected=match version{1=>16,2=>24,3=>36,_=>panic!()};
            prop_assert_eq!(frame.body,&bytes[expected..]);
            prop_assert!(!frame.body.is_empty());
        }
    }
    #[test]
    fn absence_count_and_duration(c in any::<u8>(), interval in any::<u32>(), duration in any::<u32>()){
        let schedule=Absence::Requested{offset:0,interval,duration,count:c};
        let mut bytes=[0;20];
        let encoded=schedule.encode(&mut bytes);
        prop_assert_eq!(encoded.is_ok(), (1..255).contains(&c) && duration>0 && duration<interval);
        if encoded.is_ok(){
            prop_assert_eq!(bytes.u32_at(8),interval);
            prop_assert_eq!(bytes.u32_at(12),duration);
            prop_assert_eq!(bytes.u32_at(16),u32::from(c));
        }
    }
}
