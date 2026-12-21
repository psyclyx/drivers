//! Packed payloads and queue-local command identifiers.
mod common;
use aoc_audio::{
    Command, Format, Sample, Service,
    command::{input as i, output as o},
    external::{A2dp, Endpoint, Feedback, Usb},
    wire::{Parameter, Pdm, rate},
};
use common::world;
use proptest::prelude::*;
#[test]
fn command_lengths_and_namespaces() {
    for (service, commands) in [(Service::Input, i::ALL), (Service::Output, o::ALL)] {
        let mut last = 0;
        for &cmd in commands {
            assert!(cmd.id > last);
            assert_eq!(Command::lookup(service, cmd.id), Some(cmd));
            assert!(cmd.size <= 494);
            last = cmd.id;
        }
    }
    assert_eq!(i::SET_PARAMETER.id, o::GET_DSP_STATE.id);
    assert_ne!(i::SET_PARAMETER, o::GET_DSP_STATE);
}
#[test]
fn rate_and_width() {
    for (n, hz) in [
        8_000, 16_000, 24_000, 32_000, 44_100, 48_000, 96_000, 192_000,
    ]
    .into_iter()
    .enumerate()
    {
        assert_eq!(rate(hz), Some(n as u8));
    }
    assert_eq!(rate(9_000), None);
    for (sample, frame, code) in [
        (Sample::I8, 2, 0),
        (Sample::I16, 4, 1),
        (Sample::I24, 8, 2),
        (Sample::I32, 8, 3),
        (Sample::F32, 8, 3),
    ] {
        let f = Format {
            channels: 2,
            rate_hz: 48_000,
            sample,
        };
        assert_eq!(f.frame_bytes(), frame);
        assert_eq!(
            f.metadata(false).unwrap(),
            [2, code, 5, u8::from(sample != Sample::F32), 0]
        );
        let want = if sample == Sample::I24 { 3 } else { code };
        assert_eq!(f.metadata(true).unwrap()[1], want);
    }
}
#[test]
fn usb_and_bluetooth_external_descriptors() {
    let (s, mut link, mut q, mut buf) = world(Service::Output);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    let ep = Endpoint {
        number: 9,
        format: 0x1020_30ef,
        rate_hz: 48_000,
        channels: 2,
        width: 32,
    };
    let usb = Usb {
        bus: 0x3456,
        device: 12,
        tx: None,
        rx: Some(ep),
    };
    s.run(c.usb(&s, usb)).unwrap();
    let fb = Feedback {
        bus: 2,
        device: 5,
        slot: 1,
        endpoint: 3,
        max_packet: 258,
        interval: 4,
        refresh: 0,
    };
    s.run(c.usb_feedback(&s, fb, true)).unwrap();
    s.run(c.usb_offload(&s, true)).unwrap();
    let bt = A2dp {
        codec: 2,
        bitrate: 256_000,
        mtu: 650,
        params: [0, 0, 0, 0, 0, 0x1234_5678],
    };
    s.run(c.a2dp(&s, bt)).unwrap();
    assert_eq!(&q.history[0].body[..4], &[0x56, 0x34, 12, 0]);
    assert_eq!(&q.history[0].body[4..17], &[0; 13]);
    assert_eq!(
        &q.history[0].body[17..],
        &[9, 0, 0xef, 0x30, 0x20, 0x10, 0x80, 0xbb, 0, 0, 2, 32, 1]
    );
    assert_eq!(
        q.history[1].body,
        [1, 2, 0, 5, 0, 1, 0, 3, 0, 2, 1, 0, 0, 4, 0, 0, 0]
    );
    assert_eq!(q.history[2].cmd, o::USB_OFFLOAD_STATE);
    assert_eq!(q.history[2].body, [1]);
    assert_eq!(&q.history[3].body[30..], &[0x78, 0x56, 0x34, 0x12]);
}
proptest! {
    #[test]
    fn mic_interleave(slots in any::<[Option<u8>;4]>()){
        let encoded=Pdm{interleave:slots}.encode();
        let mut ids=std::collections::BTreeSet::new();
        let valid=slots.iter().flatten().all(|&n|n<4&&ids.insert(n));
        prop_assert_eq!(encoded.is_ok(),valid);
        if let Ok((mask,raw))=encoded{
            prop_assert_eq!(raw,slots.map(|n|n.unwrap_or(255)));
            prop_assert_eq!(mask.count_ones() as usize,ids.len());
        }
    }
    #[test]
    fn packed_parameter(block in any::<u8>(),component in any::<u8>(),key in any::<u32>(),value in any::<u32>()){
        let b=Parameter{block,component,key}.encode(value);
        prop_assert_eq!(&b[..2],&[block,component]);
        prop_assert_eq!(&b[2..6],&key.to_le_bytes());
        prop_assert_eq!(&b[6..],&value.to_le_bytes());
    }
}
