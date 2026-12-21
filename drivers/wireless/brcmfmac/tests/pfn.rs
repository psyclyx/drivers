//! Scheduled scans, firmware timing negotiation and result envelopes.
mod common;
use brcmfmac::{
    Buffer, Completion, Control, Error, Fault, Flow, Invalid, Poll, Ring, Slot, Unsupported, Wake,
    device::station::pfn::{Schedule, Step},
    wire::wl::{
        event::{Event, Mask},
        pfn::{Format, Location, Matches, Network, Notice, Plan, Version},
    },
};
use brcmfmac_model::{AccessPoint, Fault as Inject, PfnVersion, Preferred, Station};
use common::*;
use hw::{DmaBuffer, time::us};
use proptest::prelude::*;
use wlan::{Band, Channel};

const NAME: Network = Network {
    ssid: b"preferred",
    hidden: false,
    minimum: Some(-70),
};
const HIDDEN: Network = Network {
    ssid: b"binary\0ssid",
    hidden: true,
    minimum: None,
};
const RADIO: Channel = Channel::new(Band::Ghz5, 36).unwrap();
const HIGH: Channel = Channel::new(Band::Ghz6, 5).unwrap();
const PLAN: Plan = Plan {
    interval: 14,
    repeat: 3,
    exponent: 2,
    networks: &[NAME, HIDDEN],
    channels: &[RADIO, HIGH],
    format: Format::Chanspec,
};
const STEPS: [Step; 7] = [
    Step::Disable,
    Step::Clear,
    Step::Discover,
    Step::Timing,
    Step::Networks,
    Step::Channels,
    Step::Enable,
];
fn station(s: &S, v: PfnVersion) -> Control<D> {
    let mut networks = vec![];
    for (i, (ssid, ch, rssi)) in [
        (NAME.ssid, 0xd024, -70),
        (NAME.ssid, 0xd024, -71),
        (NAME.ssid, 0xd02c, -50),
        (HIDDEN.ssid, 0x5005, -79),
        (b"other".as_slice(), 0x5005, -20),
    ]
    .into_iter()
    .enumerate()
    {
        networks.push(AccessPoint {
            ssid: ssid.to_vec(),
            peer: [2, 0, 0, 0, 0, i as u8],
            channel: ch,
            rssi,
            extra: vec![1, 1, 0x82],
        });
    }
    let mut p = Preferred::new(v);
    p.hidden.push(networks[3].peer);
    let mut station = Station::new(KEY.source.0, networks);
    station.preferred = Some(p);
    s.with_device(|m, _| m.station = Some(station));
    Control::new(s.alloc(256, 128), s.alloc(256, 128))
}
fn running_pfn(s: &S) -> bool {
    s.with_device(|m, _| {
        m.station
            .as_ref()
            .unwrap()
            .preferred
            .as_ref()
            .unwrap()
            .active()
    })
}
fn burst(s: &S, radio: &mut Radio<'_>, expected: usize, status: u32) -> Vec<Vec<u8>> {
    let buffers: Vec<_> = (0..=expected)
        .map(|i| {
            let bytes = s.alloc(512, 64);
            bytes.sync_for_device(0, bytes.len());
            radio
                .post(s, Buffer::Event, segment(&bytes), i as u64)
                .unwrap();
            bytes
        })
        .collect();
    s.with_device(|m, cx| {
        assert_eq!(
            m.station.as_mut().unwrap().scan_preferred(status),
            Some(expected)
        );
        m.work(cx);
    });
    (0..=expected)
        .map(|_| {
            let Poll::Item(Completion::Event {
                cookie,
                offset,
                length,
                status: 0,
                ..
            }) = radio.poll(s, Ring::Control).unwrap()
            else {
                panic!("missing scan event")
            };
            let b = &buffers[cookie as usize];
            let mut bytes = vec![0; usize::from(length)];
            b.sync_for_cpu(usize::from(offset), bytes.len());
            b.read_bytes(usize::from(offset), &mut bytes);
            bytes
        })
        .collect()
}

#[test]
fn timing_abis_channel_encoding_and_table_boundaries() {
    let mut bytes = [0xa5; 256];
    for (v, n) in [(Version::V2, 24), (Version::V3, 28)] {
        assert_eq!(PLAN.parameters(v, &mut bytes), Ok(n));
        assert_eq!(Version::parse(&bytes[..n]), Ok(v));
        assert_eq!(bytes[4..8], 14u32.to_le_bytes());
        assert_eq!(bytes[12..14], 0x1848u16.to_le_bytes());
        assert_eq!(bytes[18..20], [3, 2]);
        assert_eq!(bytes[n], 0xa5);
    }
    assert_eq!(PLAN.encode_networks(&mut bytes), Ok(112));
    assert_eq!(bytes[36..40], [0, (-70i8).cast_unsigned(), 0, 0]);
    assert_eq!(bytes[48..52], [255; 4]);
    assert_eq!(bytes[60..71], *HIDDEN.ssid);
    assert_eq!(bytes[92..96], [4, 0, 0, 0]);
    assert_eq!(PLAN.frequencies(&mut bytes), Ok(140));
    assert_eq!(bytes[8..12], [36, 0xd0, 5, 0x50]);
    assert_eq!(bytes[12..140], [0; 128]);
    let mut p = Plan {
        format: Format::for_major(13),
        ..PLAN
    };
    assert_eq!(p.validate(), Err(Invalid::Channel.into()));
    p.channels = &[RADIO];
    p.frequencies(&mut bytes).unwrap();
    assert_eq!(bytes[8..10], [36, 0]);
    assert_eq!(Format::for_major(14), Format::Chanspec);
    p.exponent = 0;
    p.parameters(Version::V3, &mut bytes).unwrap();
    assert_eq!(bytes[12..14], 0x1808u16.to_le_bytes());
    for invalid in [
        Plan {
            interval: 0,
            ..PLAN
        },
        Plan {
            exponent: 31,
            ..PLAN
        },
        Plan {
            interval: i32::MAX as u32,
            ..PLAN
        },
        Plan { repeat: 0, ..PLAN },
        Plan {
            channels: &[RADIO; 65],
            ..PLAN
        },
        Plan {
            networks: &[NAME; 17],
            ..PLAN
        },
        Plan {
            networks: &[],
            ..PLAN
        },
        Plan {
            networks: &[Network { ssid: b"", ..NAME }],
            ..PLAN
        },
        Plan {
            networks: &[Network {
                minimum: Some(1),
                ..NAME
            }],
            ..PLAN
        },
    ] {
        assert!(Schedule::new(invalid).is_err());
    }
    let before = bytes;
    assert!(PLAN.encode_networks(&mut bytes[..111]).is_err());
    assert!(PLAN.frequencies(&mut bytes[..139]).is_err());
    assert!(PLAN.parameters(Version::V3, &mut bytes[..27]).is_err());
    assert_eq!(bytes, before);
}

#[test]
fn scheduled_matching_full_results_and_cleanup() {
    for firmware in [PfnVersion::V3, PfnVersion::V2, PfnVersion::Legacy] {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 8];
        let (s, mut radio, _) = active(&mut flows, &mut slots);
        let mut control = station(&s, firmware);
        let mut p = Schedule::new(PLAN).unwrap();
        assert_eq!(p.workspace(), 140);
        let mut work = [0; 140];
        {
            let mut c = control.session(&mut radio, &s, 0, |_| panic!());
            s.run(c.scan_privacy(true)).unwrap();
            s.run(c.events(Mask::preferred(), true)).unwrap();
            s.run(c.apply_preferred(&mut p, &mut work)).unwrap();
            assert_eq!(p.step(), Step::Active);
            assert_eq!(
                p.version(),
                Some(if firmware == PfnVersion::V3 {
                    Version::V3
                } else {
                    Version::V2
                })
            );
            assert_eq!(c.begin_preferred(&mut p, &mut work), Ok(false));
        }
        assert!(running_pfn(&s));
        s.with_device(|m, _| {
            assert_eq!(
                m.station.as_ref().unwrap().values[&(0, String::from("scanmac"))],
                [0, 0, 4, 0, 1, 0, 0, 0]
            );
            let preferred = m.station.as_ref().unwrap().preferred.as_ref().unwrap();
            assert_eq!(preferred.channels(), Some(&[0xd024, 0x5005][..]));
            assert_eq!(preferred.timing(), Some((14, 3, 2)));
        });
        let frames = burst(&s, &mut radio, 2, 0);
        for i in 0..2 {
            let event = Event::parse(&frames[i]).unwrap();
            let Notice::Partial { network, bss } = event.preferred().unwrap() else {
                panic!("full result")
            };
            assert_eq!(network.ssid, [NAME.ssid, HIDDEN.ssid][i]);
            assert_eq!(network.bssid, bss.bssid);
            assert_eq!(network.location, Location::Channel(bss.channel));
            assert_eq!(bss.channel.primary(), [RADIO, HIGH][i]);
            assert_eq!(network.rssi, [-70, -79][i]);
            let mut bytes = event.data.to_vec();
            for n in 0..bytes.len() {
                assert!(
                    Event {
                        data: &bytes[..n],
                        ..event
                    }
                    .preferred()
                    .is_err()
                );
            }
            for pos in [8, 20, 60 + 116, 60 + 123] {
                bytes[pos] = 0xff;
                assert!(
                    Event {
                        data: &bytes,
                        ..event
                    }
                    .preferred()
                    .is_err()
                );
                bytes[pos] = event.data[pos];
            }
        }
        assert_eq!(
            Event::parse(&frames[2]).unwrap().preferred(),
            Ok(Notice::Complete {
                status: 0,
                reason: 0
            })
        );
        s.with_device(|m, _| m.station.as_mut().unwrap().networks.clear());
        assert_eq!(
            Event::parse(&burst(&s, &mut radio, 0, 3)[0])
                .unwrap()
                .preferred(),
            Ok(Notice::Complete {
                status: 3,
                reason: 0
            })
        );
        p.stop();
        s.run(
            control
                .session(&mut radio, &s, 0, |_| panic!())
                .apply_preferred(&mut p, &mut []),
        )
        .unwrap();
        assert_eq!(p.step(), Step::Stopped);
        s.run(
            control
                .session(&mut radio, &s, 0, |_| panic!())
                .scan_privacy(false),
        )
        .unwrap();
        assert!(!running_pfn(&s));
        s.with_device(|m, _| assert_eq!(m.station.as_mut().unwrap().scan_preferred(0), None));
    }
}
#[test]
fn stop_drains_every_interrupted_request_before_cleanup() {
    for (n, stage) in STEPS.into_iter().enumerate() {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let (s, mut radio, _) = active(&mut flows, &mut slots);
        let mut control = station(&s, PfnVersion::V3);
        let mut p = Schedule::new(PLAN).unwrap();
        let mut work = [0; 140];
        {
            let mut c = control.session(&mut radio, &s, 0, |_| panic!());
            for _ in 0..n {
                assert!(c.begin_preferred(&mut p, &mut work).unwrap());
                s.run(c.finish_preferred(&mut p)).unwrap();
            }
            assert_eq!(p.step(), stage);
            s.with_device(|m, _| m.inject(Inject::Pause));
            assert!(
                s.run_within(us(1), c.apply_preferred(&mut p, &mut work))
                    .is_none()
            );
            assert!(p.pending());
            assert_eq!(
                c.begin_preferred(&mut p, &mut work),
                Err(Invalid::Busy.into())
            );
        }
        p.stop();
        assert!(control.pending());
        let mut other = control.session(&mut radio, &s, 1, |_| panic!());
        assert_eq!(
            s.run(other.finish_preferred(&mut p)),
            Err(Invalid::State.into())
        );
        assert!(p.pending());
        s.with_device(|m, cx| {
            m.inject(Inject::None);
            m.work(cx);
        });
        s.run(
            control
                .session(&mut radio, &s, 0, |_| panic!())
                .apply_preferred(&mut p, &mut []),
        )
        .unwrap();
        assert_eq!(p.step(), Step::Stopped);
        assert!(!p.pending());
        assert!(!running_pfn(&s));
        s.with_device(|m, _| assert_eq!(m.commands.len(), if n < 2 { 2 } else { n + 3 }));
    }
}

#[test]
fn firmware_rejections_and_restarts_are_explicit() {
    for n in 0..7 {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let (s, mut radio, _) = active(&mut flows, &mut slots);
        let mut control = station(&s, PfnVersion::V3);
        s.with_device(|m, _| m.station.as_mut().unwrap().reject = Some((n, -2)));
        let mut p = Schedule::new(PLAN).unwrap();
        let mut c = control.session(&mut radio, &s, 0, |_| panic!());
        assert!(matches!(
            s.run(c.apply_preferred(&mut p, &mut [0; 140])),
            Err(Error::Device(Fault::Command { status: -2, .. }))
        ));
        assert_eq!(p.step(), Step::Failed);
        p.stop();
        s.run(c.apply_preferred(&mut p, &mut [])).unwrap();
        assert_eq!(p.step(), Step::Stopped);
        assert!(!running_pfn(&s));
    }
}
#[test]
fn preflight_and_invalid_version_do_not_arm() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut ctrl = station(&s, PfnVersion::V3);
    let mut p = Schedule::new(PLAN).unwrap();
    let mut work = [0; 140];
    {
        let mut short = Control::new(s.alloc(147, 64), s.alloc(256, 64));
        let mut c = short.session(&mut radio, &s, 0, |_| panic!());
        assert_eq!(
            c.begin_preferred(&mut p, &mut work),
            Err(Invalid::Dma.into())
        );
    }
    {
        let mut c = ctrl.session(&mut radio, &s, 0, |_| panic!());
        assert_eq!(
            c.begin_preferred(&mut p, &mut work[..139]),
            Err(Invalid::Command.into())
        );
        s.with_device(|m, _| assert_eq!(m.commands.len(), 0));
        for _ in 0..2 {
            assert!(c.begin_preferred(&mut p, &mut work).unwrap());
            s.run(c.finish_preferred(&mut p)).unwrap();
        }
        s.with_device(|m, _| m.replies.push_back((0, vec![3, 0, 12, 0])));
        assert_eq!(
            s.run(c.apply_preferred(&mut p, &mut work)),
            Err(Unsupported::Ipc.into())
        );
        p.stop();
        s.run(c.apply_preferred(&mut p, &mut [])).unwrap();
    }
    assert!(!running_pfn(&s));
    let mut p = Schedule::new(PLAN).unwrap();
    s.run(
        ctrl.session(&mut radio, &s, 0, |_| panic!())
            .apply_preferred(&mut p, &mut work),
    )
    .unwrap();
    s.run(radio.stop(&s, &pci)).unwrap();
    ctrl.reset_stopped(&radio).unwrap();
    radio.drain_stopped(|_, _| panic!()).unwrap();
    s.run(radio.reload(&s, &pci, &image())).unwrap();
    radio.start(&s, DEPTHS, Wake::InBand).unwrap();
    assert_eq!(
        s.run(
            ctrl.session(&mut radio, &s, 0, |_| panic!())
                .apply_preferred(&mut p, &mut work)
        ),
        Err(Invalid::State.into())
    );
    assert!(!running_pfn(&s));
    p.after_reset();
    assert_eq!(p.step(), Step::Stopped);
}

#[test]
fn network_versions_and_strict_batch_bounds() {
    for version in 1u16..=5 {
        let modern = matches!(version, 3 | 5);
        let at = if version == 1 { 12 } else { 16 };
        let stride = if modern { 48 } else { 44 };
        let len = at + 2 * stride;
        let mut bytes = vec![0; len];
        bytes[..2].copy_from_slice(&version.to_le_bytes());
        if version == 5 {
            bytes[2..4].copy_from_slice(&(len as u16).to_le_bytes());
        }
        bytes[4] = 1;
        bytes[8] = 2;
        for i in 0..2 {
            let row = &mut bytes[at + i * stride..];
            if modern {
                row[6..8].copy_from_slice(&0x5005u16.to_le_bytes());
                row[8] = 4;
                row[10] = 1;
                row[12..16].copy_from_slice(&[1, 2, 3, 4]);
            } else {
                row[6] = 36;
                row[7] = 2;
                row[8..10].copy_from_slice(b"ab");
            }
            row[stride - 4..stride - 2].copy_from_slice(&(-44i16).to_le_bytes());
        }
        let batch = Matches::parse(&bytes).unwrap();
        assert_eq!(batch.len(), 2);
        assert!(batch.complete);
        assert!(batch.into_iter().all(|n| n.rssi == -44));
        bytes[at + stride + if modern { 8 } else { 7 }] = 33;
        assert!(Matches::parse(&bytes).is_err());
        bytes[8..12].fill(0xff);
        assert!(Matches::parse(&bytes).is_err());
    }
}

proptest! {
    #[test]
    fn truncated_or_random_data_is_bounded(data in prop::collection::vec(any::<u8>(),0..512)){
        if let Ok(batch)=Matches::parse(&data){
            let n=batch.len();
            prop_assert_eq!(batch.count(),n);
        }
    }
    #[test]
    fn binary_ssids_preserve_order(name in prop::collection::vec(any::<u8>(),1..33),rssi in i8::MIN..0i8,hidden in any::<bool>()){
        let entry=[Network{ssid:&name,minimum:Some(rssi),hidden}];
        let p=Plan{networks:&entry,..PLAN};
        let mut bytes=[0xaa;64];
        prop_assert_eq!(p.encode_networks(&mut bytes),Ok(56));
        prop_assert_eq!(bytes[0],name.len()as u8);
        prop_assert_eq!(&bytes[4..4+name.len()],&name);
        prop_assert_eq!(bytes[36],u8::from(hidden)<<2);
        prop_assert_eq!(bytes[37],rssi.cast_unsigned());
        prop_assert_eq!(&bytes[56..],&[0xaa;8]);
    }
}

#[test]
fn surprise_removal_at_every_access() {
    let n = control::sweep(
        |s| station(s, PfnVersion::V3),
        &async |s, radio, control| {
            let mut session = control.session(radio, s, 0, |_| panic!());
            let mut p = Schedule::new(PLAN)?;
            session.apply_preferred(&mut p, &mut [0; 140]).await?;
            p.stop();
            session.apply_preferred(&mut p, &mut []).await
        },
    );
    println!("PFN {n} accesses");
    assert!(n > 0);
}
