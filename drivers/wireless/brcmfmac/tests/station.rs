//! Firmware command ownership, station operations and event delivery.
mod common;
#[path = "station/mlo.rs"]
mod mlo;
use brcmfmac::{
    Buffer, Completion, Control, Error, Fault, Flow, Invalid, Poll, Power, Ring, Slot, Wait,
    device::station::{MAX_REQUEST, MAX_RESPONSE, PowerSave, Versions},
    wire::wl::{
        Blob, Country, Request, code,
        event::{Event, Kind, Link, Mask, ScanEvent},
        scan::{Action, Dwell, Join, Scan, Target},
        security::{Install, Key, Master},
    },
};
use brcmfmac_model::{AccessPoint, Fault as Inject, Station};
use common::*;
use hw::{
    DmaBuffer,
    time::{ms, us},
};
use wlan::{
    Band, Channel, Definition, Elements, Id,
    rsn::{self, akm, cipher},
};

fn controls(s: &S) -> Control<D> {
    s.with_device(|m, _| {
        m.station = Some(Station::new(
            KEY.source.0,
            vec![AccessPoint {
                peer: KEY.destination.0,
                ssid: b"test".to_vec(),
                channel: 0xd024,
                rssi: -68,
                extra: vec![1, 1, 0x82],
            }],
        ));
    });
    Control::new(s.alloc(MAX_REQUEST, 128), s.alloc(MAX_RESPONSE, 128))
}
fn channel() -> Definition {
    Definition::single(Channel::new(Band::Ghz5, 36).unwrap()).unwrap()
}
fn post(s: &S, d: &mut Radio<'_>) -> [D; 2] {
    core::array::from_fn(|i| {
        let bytes = s.alloc(512, 64);
        bytes.sync_for_device(0, bytes.len());
        d.post(s, Buffer::Event, segment(&bytes), i as u64).unwrap();
        bytes
    })
}
fn frame(s: &S, d: &mut Radio<'_>, buffers: &[D]) -> Vec<u8> {
    let Poll::Item(Completion::Event {
        offset,
        length,
        cookie,
        status: 0,
        ..
    }) = d.poll(s, Ring::Control).unwrap()
    else {
        panic!("expected event");
    };
    let bytes = &buffers[cookie as usize];
    let mut out = vec![0; usize::from(length)];
    bytes.sync_for_cpu(usize::from(offset), out.len());
    bytes.read_bytes(usize::from(offset), &mut out);
    out
}
#[test]
fn identity_regulatory_and_connection_policy() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut d, p) = active(&mut flows, &mut slots);
    let mut c = controls(&s);
    let mut scratch = [0; Blob::SCRATCH];
    let clm = vec![0xb1; Blob::CHUNK * 2 + 7];
    let txcap = [0x80; 160];
    let country = Country {
        abbreviation: *b"XX",
        code: *b"XY",
        revision: -1,
    };
    {
        let mut session = c.session(&mut d, &s, 0, |_| panic!());
        assert_eq!(s.run(session.version()), Ok(2));
        assert_eq!(s.run(session.versions()), Ok(Versions { scan: 4, join: 3 }));
        assert_eq!(s.run(session.address()), Ok(KEY.source));
        assert_eq!(
            s.run(session.set_address(eth::MacAddr::BROADCAST)),
            Err(Invalid::Command.into())
        );
        s.run(session.set_address(KEY.destination)).unwrap();
        assert_eq!(s.run(session.address()), Ok(KEY.destination));
        s.run(session.load(Blob::Clm, &clm, &mut scratch)).unwrap();
        s.run(session.load(Blob::TxCap, &txcap, &mut scratch))
            .unwrap();
        s.run(session.country(country)).unwrap();
        s.run(session.infrastructure()).unwrap();
        s.run(session.up(true)).unwrap();
        s.run(session.power_save(PowerSave::Fast)).unwrap();
        s.run(session.roam_policy(-75, 7, 20)).unwrap();
        s.run(session.roam(true)).unwrap();
        assert_eq!(s.run(session.get_u32("roam_off")), Ok(0));
        s.run(session.up(false)).unwrap();
    }
    s.with_device(|m, _| {
        let radio = m.station.as_ref().unwrap();
        assert!(!radio.up);
        assert_eq!(radio.clm, clm);
        assert_eq!(radio.txcap, txcap);
        assert_eq!(radio.values[&(0, "country".to_owned())], country.encode());
        assert!(
            m.commands
                .iter()
                .any(|(code, input)| *code == 55 && input == &[181, 255, 255, 255, 3, 0, 0, 0])
        );
    });
    assert_eq!(d.outstanding().count(), 0);
    s.run(d.stop(&s, &p)).unwrap();
}

#[test]
fn escan_revisions_and_counted_results() {
    for version in 1..=4 {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let (s, mut d, _) = active(&mut flows, &mut slots);
        let mut c = controls(&s);
        let buffers = post(&s, &mut d);
        {
            let mut session = c.session(&mut d, &s, 0, |_| panic!());
            s.run(session.events(Mask::station(), true)).unwrap();
            s.run(session.up(true)).unwrap();
            let scan = Scan {
                version,
                sync: 37,
                action: Action::Start,
                dwell: Dwell::FIRMWARE,
                passive: true,
                neighbors: version >= 3,
                channels: &[channel()],
                ssids: &[b"first", b"test"],
            };
            s.run(session.scan(scan, &mut [0; 256])).unwrap();
        }
        let packet = frame(&s, &mut d, &buffers);
        let event = Event::parse(&packet).unwrap();
        assert_eq!(
            (event.name, event.kind, event.status),
            (&b"wlan"[..], Kind::ESCAN_RESULT, 8)
        );
        let ScanEvent::Partial(mut result) = event.scan().unwrap() else {
            panic!()
        };
        assert_eq!((result.len(), result.sync), (1, 37));
        let bss = result.next().unwrap();
        assert_eq!(bss.ssid, b"test");
        assert_eq!(bss.channel, channel());
        assert_eq!(bss.rssi, -68);
        assert_eq!(bss.noise, -95);
        assert_eq!(
            Elements::new(bss.ies)
                .first(Id::SSID)
                .unwrap()
                .unwrap()
                .body(),
            Some(&b"test"[..])
        );
        let done = frame(&s, &mut d, &buffers);
        assert_eq!(
            Event::parse(&done).unwrap().scan(),
            Ok(ScanEvent::Done {
                sync: Some(37),
                status: 0
            })
        );
    }
}

#[test]
fn extended_join_rssi_and_linkdown() {
    for version in 0..=3 {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let (s, mut d, _) = active(&mut flows, &mut slots);
        let mut c = controls(&s);
        let buffers = post(&s, &mut d);
        let mut link = Link::new(0, 0);
        let mut scratch = [0; 512];
        {
            let mut session = c.session(&mut d, &s, 0, |_| panic!());
            s.run(session.events(Mask::station(), true)).unwrap();
            s.run(session.up(true)).unwrap();
            s.run(session.security(&[])).unwrap();
            let join = Join {
                version,
                ssid: b"test",
                target: Target::Only(KEY.destination),
                mld: if version == 3 { Some(KEY.source) } else { None },
                dwell: Dwell::join(true),
                channels: &[channel()],
            };
            s.run(session.join(join, &mut scratch)).unwrap();
        }
        for kind in [Kind::SET_SSID, Kind::LINK] {
            let packet = frame(&s, &mut d, &buffers);
            let event = Event::parse(&packet).unwrap();
            assert_eq!(event.kind, kind);
            link.apply(event);
        }
        assert_eq!(link.peer(), Some(KEY.destination));
        assert!(!link.keyed());
        let mut other = Link::new(1, 0);
        let buffers = post(&s, &mut d);
        {
            let mut session = c.session(&mut d, &s, 0, |_| panic!());
            assert_eq!(s.run(session.rssi()), Ok(-68));
            assert_eq!(
                s.run(session.bss(&mut scratch)).unwrap().bssid,
                KEY.destination
            );
            s.run(session.leave(KEY.destination, 3)).unwrap();
        }
        let packet = frame(&s, &mut d, &buffers);
        let event = Event::parse(&packet).unwrap();
        assert!(!other.apply(event));
        assert!(link.apply(event));
        assert_eq!(link.peer(), None);
    }
}

#[test]
fn selected_rsn_algorithms_keys_and_indexing() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut d, p) = active(&mut flows, &mut slots);
    let mut c = controls(&s);
    let mut ie = [0; 28];
    ie[0] = 48;
    ie[1] = rsn::write(
        cipher::CCMP,
        cipher::GCMP_256,
        akm::SAE,
        rsn::MFPC | rsn::MFPR,
        Some(cipher::BIP_GMAC),
        &mut ie[2..],
    )
    .unwrap() as u8;
    let mut master = [0; Master::LEN];
    let mut bytes = [0; Key::LEN];
    {
        let mut session = c.session(&mut d, &s, 0, |_| panic!()).with_bss(3);
        s.run(session.security(&ie)).unwrap();
        s.run(session.supplicant(true)).unwrap();
        s.run(session.master(Master::Pmk(&[0x42; 32]), &mut master))
            .unwrap();
        assert_eq!(master, [0; Master::LEN]);
        let key = Key {
            index: 0,
            peer: Some(KEY.destination),
            install: Some(Install {
                cipher: cipher::GCMP_256,
                bytes: &[0x4d; 32],
                sequence: Some([1, 2, 3, 4, 5, 6]),
            }),
        };
        s.run(session.key(key, &mut bytes)).unwrap();
        assert_eq!(bytes, [0; Key::LEN]);
    }
    s.with_device(|m, _| {
        let values = &m.station.as_ref().unwrap().values;
        let get = |name: &str| &values[&(3, name.to_owned())];
        assert_eq!(get("auth"), &3u32.to_le_bytes());
        assert_eq!(get("wpa_auth"), &0x40000u32.to_le_bytes());
        assert_eq!(get("mfp"), &2u32.to_le_bytes());
        assert_eq!(get("bip"), &[0, 0x0f, 0xac, 11]);
        assert_eq!(&get("wsec_info")[8..12], &[16, 0, 1, 0]);
        let key = get("wsec_key");
        assert_eq!(&key[8..40], &[0x4d; 32]);
        assert_eq!(key[112], 16);
        assert_eq!(&key[140..146], &[3, 4, 5, 6, 1, 2]);
        assert_eq!(&key[156..162], &KEY.destination.0);
    });
    s.run(d.stop(&s, &p)).unwrap();
    let (input, _) = c.into_buffers();
    input.sync_for_cpu(0, input.len());
    let mut buf = [0; Master::LEN];
    input.read_bytes(0, &mut buf);
    assert_eq!(buf, [0; Master::LEN]);
}

#[test]
fn flow_and_unsolicited_sleep_are_delivered_while_waiting() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    let mut c = controls(&s);
    let mut seen = Vec::new();
    d.create(&s, KEY).unwrap();
    s.with_device(|m, cx| m.indicate(cx, 2));
    let mut session = c.session(&mut d, &s, 0, |item| seen.push(item));
    assert_eq!(s.run(session.version()), Ok(2));
    assert!(matches!(
        seen.as_slice(),
        [Completion::Flow { flow: 2, .. }, Completion::Mailbox(_)]
    ));
    assert_eq!(d.power(), Power::Active);
    s.with_device(|m, _| assert_eq!(m.mailbox, [4]));
}

#[test]
fn cancellation_timeout_and_resume_same_command() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    let mut c = controls(&s);
    s.with_device(|m, _| m.inject(Inject::Pause));
    assert!(
        s.run_within(us(1), c.session(&mut d, &s, 0, |_| panic!()).version())
            .is_none()
    );
    assert!(c.pending());
    let mut out = [0; 4];
    {
        let mut session = c.session(&mut d, &s, 0, |_| panic!());
        assert_eq!(s.run(session.version()), Err(Invalid::Busy.into()));
        assert_eq!(s.run(session.finish(&mut [])), Err(Invalid::Command.into()));
        assert!(matches!(
            s.run_within(ms(1), session.finish(&mut out)).unwrap(),
            Err(Error::Timeout {
                waiting_for: Wait::Ioctl,
                ..
            })
        ));
    }
    assert_eq!(d.posted(Buffer::Response), 1);
    s.with_device(|m, cx| {
        m.inject(Inject::None);
        m.work(cx);
    });
    assert_eq!(
        s.run(c.session(&mut d, &s, 0, |_| panic!()).finish(&mut out)),
        Ok(4)
    );
    assert_eq!(u32::from_le_bytes(out), 2);
    assert!(!c.pending());
    assert_eq!(d.outstanding().count(), 0);
}

#[test]
fn short_and_rejected_commands_release_response_ownership() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    let mut c = controls(&s);
    s.with_device(|m, _| m.replies.push_back((0, vec![0])));
    let mut session = c.session(&mut d, &s, 0, |_| panic!());
    assert_eq!(
        s.run(session.version()),
        Err(Fault::Response { code: 1 }.into())
    );
    assert_eq!(
        s.run(session.get_u32("unknown")),
        Err(Fault::Command {
            code: code::GET_VAR,
            status: -23
        }
        .into())
    );
    assert_eq!(s.run(session.version()), Ok(2));
    assert_eq!(
        session.begin(Request::get("err\0name", &[]), 4),
        Err(Invalid::Command.into())
    );
    assert_eq!(
        session.begin(Request::get("x", &[]), MAX_RESPONSE + 1),
        Err(Invalid::Dma.into())
    );
    assert_eq!(d.outstanding().count(), 0);
}

#[test]
fn response_reserved_when_submission_is_backpressured() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    let mut c = controls(&s);
    s.with_device(|m, _| m.inject(Inject::Pause));
    let events: [D; 4] = core::array::from_fn(|_| s.alloc(80, 8));
    for e in &events {
        d.post(&s, Buffer::Event, segment(e), 0).unwrap();
    }
    assert_eq!(
        s.run(c.session(&mut d, &s, 0, |_| panic!()).version()),
        Err(Invalid::Full.into())
    );
    assert!(!c.pending());
    assert_eq!(d.posted(Buffer::Response), 1);
    s.with_device(|m, cx| {
        m.inject(Inject::None);
        m.work(cx);
    });
    assert_eq!(
        s.run(c.session(&mut d, &s, 0, |_| panic!()).version()),
        Ok(2)
    );
    assert_eq!(d.posted(Buffer::Response), 0);
}

#[test]
fn virtual_ap_role_create_enable_delete() {
    use brcmfmac::wire::wl::interface::{Ap, Create, Role};
    for version in 2..=3 {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 5];
        let (s, mut d, _) = active(&mut flows, &mut slots);
        let mut c = controls(&s);
        let events = post(&s, &mut d);
        let created = {
            let mut session = c.session(&mut d, &s, 0, |_| panic!());
            s.run(session.events(Mask::station(), true)).unwrap();
            s.run(session.create_interface(Create {
                version,
                role: Role::AccessPoint,
                address: Some(KEY.destination),
            }))
            .unwrap()
        };
        let added = Event::parse(&frame(&s, &mut d, &events))
            .unwrap()
            .interface_change()
            .unwrap();
        assert_eq!(added.bss, created.bss);
        assert_eq!(added.operation, 1);
        assert_eq!(created.address, KEY.destination);
        if version == 3 {
            assert_eq!(created.interface, Some(added.interface));
        }
        {
            let mut session = c
                .session(&mut d, &s, added.interface, |_| panic!())
                .with_bss(created.bss.into());
            assert_eq!(s.run(session.primary_ap(true)), Err(Invalid::State.into()));
            s.run(session.configure_ap(Ap {
                channel: channel(),
                period: 100,
                dtim: 2,
                hidden: true,
                rsn: &[],
            }))
            .unwrap();
            s.run(session.start_ap(b"ap")).unwrap();
            s.run(session.port(KEY.source, true)).unwrap();
            s.run(session.port(KEY.source, false)).unwrap();
            s.run(session.bss_up(false)).unwrap();
            s.run(session.remove_interface()).unwrap();
        }
        let deleted = Event::parse(&frame(&s, &mut d, &events))
            .unwrap()
            .interface_change()
            .unwrap();
        assert_eq!(deleted.operation, 2);
        assert_eq!(deleted.bss, created.bss);
        s.with_device(|m, _| {
            let v = &m.station.as_ref().unwrap();
            assert!(v.interfaces.is_empty());
            assert_eq!(v.values[&(0, "closednet".to_owned())], 1u32.to_le_bytes());
            assert_eq!(v.values[&(0, "bss".to_owned())], [3, 0, 0, 0, 0, 0, 0, 0]);
            assert!(v.values.contains_key(&(3, "wsec_info".to_owned())));
        });
    }
}

#[test]
fn protocol_offloads_and_wake_policy_survive_suspend() {
    use brcmfmac::wire::wl::offload::{Arp, Indication, KeepAlive, Neighbor, Pattern, WakeOn};
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    let mut c = controls(&s);
    let mut scratch = [0; 256];
    let frame = HEADER.encode();
    {
        let mut station = c.session(&mut d, &s, 0, |_| panic!());
        s.run(station.multicast(&[eth::MacAddr([1, 0, 0x5e, 0, 0, 1])], false, &mut scratch))
            .unwrap();
        s.run(station.arp(&[[192, 0, 2, 1]], Arp::AGENT | Arp::PEER_REPLY))
            .unwrap();
        s.run(station.neighbor(Neighbor::Clear)).unwrap();
        s.run(station.neighbor(Neighbor::Add([1; 16], true)))
            .unwrap();
        s.run(station.discovery(true)).unwrap();
        s.run(station.keep_alive(
            KeepAlive {
                id: 2,
                period: 5000,
                immediate: true,
                retries: 3,
                frame: &frame,
            },
            &mut scratch,
        ))
        .unwrap();
        s.run(station.rekey(&[0x22; 16], &[0x44; 16], &[0x55; 8]))
            .unwrap();
        s.run(station.pattern(
            Pattern {
                id: 7,
                offset: 12,
                mask: &[3],
                pattern: &[0x08, 0x00],
            },
            &mut scratch,
        ))
        .unwrap();
        s.run(station.wake_on(WakeOn::DISCONNECT | WakeOn::PATTERN))
            .unwrap();
    }
    s.with_device(|m, _| {
        let v = &m.station.as_ref().unwrap().values;
        let get = |name: &str| &v[&(0, name.to_owned())];
        assert_eq!(get("arp_ol"), &9u32.to_le_bytes());
        assert_eq!(get("mcast_list"), &[1, 0, 0, 0, 1, 0, 0x5e, 0, 0, 1]);
        assert_eq!(&get("nd_hostip")[..8], &[1, 0, 1, 0, 28, 0, 0, 0]);
        assert_eq!(get("nd_hostip")[24], 1);
        assert_eq!(&get("mkeep_alive")[..4], &[2, 0, 15, 0]);
        assert_eq!(&get("mkeep_alive")[15..], &frame);
        assert_eq!(&get("wowl_pattern")[32..], &[3, 8, 0]);
        assert_eq!(&get("gtk_key_info")[32..], &[0x55; 8]);
        assert_eq!(get("wowl"), &6u32.to_le_bytes());
    });
    s.run(d.suspend(&s, |c| {
        assert_eq!(c, Completion::Mailbox(brcmfmac::Mailbox::D3_ACK));
    }))
    .unwrap();
    s.run(d.resume(&s)).unwrap();
    s.with_device(|m, _| m.replies.push_back((0, vec![1, 0, 0, 0, 2, 0, 0, 0])));
    let mut session = c.session(&mut d, &s, 0, |_| {});
    assert_eq!(
        s.run(session.indication()),
        Ok(Indication {
            pci: true,
            reasons: WakeOn::PATTERN
        })
    );
    s.run(session.clear_wake()).unwrap();
    s.run(session.keep_alive(KeepAlive::stop(2), &mut scratch))
        .unwrap();
}
