//! MLO command, join and event delivery through the actual PCIe rings.
use super::*;
use brcmfmac::wire::wl::mlo::{self, Active, Capabilities, Config, Route, Station as Links};
use brcmfmac_model::{AccessLink, MultiLink};
use eth::MacAddr;
use hw::ByteSource;
use proptest::prelude::*;

const DEVICE: Route = Route {
    interface: 0,
    bss: 0,
};
const PEER: [u8; 6] = [2, 3, 4, 5, 6, 7];
const AP: [AccessLink; 3] = [
    AccessLink {
        id: 13,
        peer: KEY.destination.0,
        channel: 0xd024,
        power: 1,
    },
    AccessLink {
        id: 6,
        peer: [2, 0, 0, 0, 1, 1],
        channel: 0x5005,
        power: 2,
    },
    AccessLink {
        id: 0,
        peer: [2, 0, 0, 0, 2, 1],
        channel: 0x100b,
        power: 3,
    },
];

fn config() -> Config {
    Capabilities::parse(&[1, 0, 8, 0, 3, 2, 3, 1])
        .unwrap()
        .configuration(KEY.source)
        .unwrap()
}

fn radio(s: &S) -> Control<D> {
    let control = controls(s);
    s.with_device(|m, _| {
        let mut radio = MultiLink::new(3, PEER, AP.to_vec());
        radio.features = 0x8080_1004;
        m.station.as_mut().unwrap().multi_link = Some(radio);
    });
    control
}

fn connect(s: &S, control: &mut Control<D>, d: &mut Radio<'_>) -> Links {
    let mut c = control.session(d, s, 0, |_| panic!());
    let cap = s.run(c.mlo_capabilities()).unwrap();
    assert_eq!(cap.maximum, 3);
    assert_eq!(cap.str_links, 2);
    let config = cap.configuration(s.run(c.address()).unwrap()).unwrap();
    let mut mask = Mask::EMPTY;
    mask.set(Kind::MLO_LINK_INFO, true).unwrap();
    mask.set(Kind::LINK, true).unwrap();
    s.run(c.events(mask, true)).unwrap();
    s.run(c.up(true)).unwrap();
    s.run(c.station_eht(true)).unwrap();
    s.run(c.station_eht(true)).unwrap(); // No redundant write
    assert_eq!(s.run(c.eht_features()), Ok(0x8080_1000));
    s.run(c.configure_mlo(config, true)).unwrap();
    let mut links = Links::new(config, DEVICE);
    s.run(c.mlo_status(&mut links)).unwrap();
    assert_eq!(links.links().count(), 0);
    let join = Join {
        version: 3,
        ssid: b"test",
        target: Target::Only(KEY.destination),
        mld: Some(MacAddr(PEER)),
        dwell: Dwell::join(true),
        channels: &[channel()],
    };
    s.run(c.join(join, &mut [0; 512])).unwrap();
    links
}

#[test]
fn connection_roaming_power_and_leave() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    let mut c = radio(&s);
    let buffers = post(&s, &mut d);
    let mut links = connect(&s, &mut c, &mut d);
    let added = frame(&s, &mut d, &buffers);
    let event = Event::parse(&added).unwrap();
    assert_eq!(event.kind, Kind::MLO_LINK_INFO);
    assert!(links.observe(event).unwrap());
    assert_eq!(links.link(0).unwrap().peer, None);
    let mut link = Link::new(0, 0);
    assert!(link.apply(Event::parse(&frame(&s, &mut d, &buffers)).unwrap()));
    assert_eq!(link.peer(), Some(KEY.destination));
    let buffers = post(&s, &mut d);
    {
        let mut session = c.session(&mut d, &s, 0, |_| panic!());
        s.run(session.mlo_status(&mut links)).unwrap();
        assert_eq!(links.mode(), Some(0));
        for (i, p) in [mlo::Power::Active, mlo::Power::Save, mlo::Power::Dormant]
            .into_iter()
            .enumerate()
        {
            let route = Route {
                interface: i as u8 + 4,
                bss: i as u8 + 8,
            };
            let l = *links.routed(route).unwrap();
            assert_eq!(l.index as usize, i);
            assert_eq!(l.id, AP[i].id);
            assert_eq!(l.peer.unwrap().address, MacAddr(AP[i].peer));
            assert_eq!(l.peer.unwrap().mld, Some(MacAddr(PEER)));
            assert_eq!(l.power, p);
        }
        let before = s.run(session.mlo_active()).unwrap();
        for active in [Active::Single, Active::Data, Active::Beacons, before] {
            s.run(session.set_mlo_active(active)).unwrap();
            assert_eq!(s.run(session.mlo_active()), Ok(active));
        }
        // An update after roam invalidates peer state until STATUS.
        let mut raw = event.data.to_vec();
        raw[4] = 3;
        assert!(
            links
                .observe(Event {
                    data: &raw,
                    ..event
                })
                .unwrap()
        );
        assert_eq!(links.link(1).unwrap().peer, None);
        assert_eq!(links.mode(), None);
        s.run(session.mlo_status(&mut links)).unwrap();
        s.run(session.leave(KEY.destination, 3)).unwrap();
    }
    for kind in [Kind::MLO_LINK_INFO, Kind::LINK] {
        let packet = frame(&s, &mut d, &buffers);
        let event = Event::parse(&packet).unwrap();
        assert_eq!(event.kind, kind);
        links.observe(event).unwrap();
        link.apply(event);
        assert_eq!(links.links().count(), 0);
    }
    assert_eq!(link.peer(), None);
    let mut session = c.session(&mut d, &s, 0, |_| panic!());
    s.run(session.configure_mlo(config(), false)).unwrap();
    s.run(session.station_eht(false)).unwrap();
    assert_eq!(s.run(session.eht_features()), Ok(0x8080_1004));
    s.with_device(|m, _| {
        assert_eq!(
            m.station
                .as_ref()
                .unwrap()
                .multi_link
                .as_ref()
                .unwrap()
                .addresses(),
            &[] as &[[u8; 6]]
        );
    });
}

#[test]
fn unsupported_or_malformed_status_preserves_last_valid_links() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    let mut c = controls(&s);
    {
        let mut session = c.session(&mut d, &s, 0, |_| panic!());
        assert_eq!(
            s.run(session.mlo_capabilities()),
            Err(Fault::Command {
                code: code::GET_VAR,
                status: -23
            }
            .into())
        );
    }
    let mut c = radio(&s);
    let mut links = connect(&s, &mut c, &mut d);
    let mut session = c.session(&mut d, &s, 0, |_| panic!());
    s.run(session.mlo_status(&mut links)).unwrap();
    let before = links;
    // No receive event posted. STATUS alone still reveals all peers.
    assert_eq!(links.links().count(), 3);
    assert!(links.links().all(|l| l.route.is_none()));
    s.with_device(|m, _| {
        let radio = m.station.as_mut().unwrap().multi_link.as_mut().unwrap();
        radio.links[2].id = AP[0].id;
    });
    assert!(s.run(session.mlo_status(&mut links)).is_err());
    assert_eq!(links, before);
    let mut wrong = session.with_bss(1);
    assert_eq!(
        s.run(wrong.mlo_status(&mut links)),
        Err(Invalid::Command.into())
    );
    assert_eq!(links, before);
}

fn event(data: &[u8]) -> Event<'_> {
    Event {
        kind: Kind::MLO_LINK_INFO,
        flags: 0,
        status: 0,
        reason: 0,
        auth: 0,
        peer: KEY.destination,
        name: b"radio",
        interface: 0,
        bss: 0,
        data,
    }
}
fn notice(op: u8, slots: &[usize]) -> Vec<u8> {
    let mut d = vec![1, 0, (16 + slots.len() * 12) as u8, 0, op, 1];
    d.extend(KEY.source.0);
    d.extend([slots.len() as u8, 0, 0, 0]);
    for &i in slots {
        d.extend([4 + i as u8, 8 + i as u8, AP[i].id, i as u8]);
        d.extend(config().link_address(i as u8).unwrap().0);
        d.extend(AP[i].channel.to_le_bytes());
    }
    d
}
fn status() -> Vec<u8> {
    let mut d = vec![2, 0, mlo::STATUS_BYTES as u8, 0];
    d.extend(KEY.source.0);
    d.extend([0, 3]);
    for (i, ap) in AP.iter().enumerate() {
        d.extend([ap.id, i as u8]);
        d.extend(config().link_address(i as u8).unwrap().0);
        d.extend(ap.channel.to_le_bytes());
        d.extend([1, ap.power]);
        d.extend(ap.peer);
        d.extend(PEER);
    }
    d
}

#[test]
fn partial_changes_do_not_renumber_or_cross_interfaces() {
    let mut links = Links::new(config(), DEVICE);
    let add = notice(1, &[1, 2, 0]);
    assert!(
        !links
            .observe(Event {
                bss: 1,
                ..event(&add)
            })
            .unwrap()
    );
    assert!(links.observe(event(&add)).unwrap());
    let mut preferred = notice(4, &[]);
    preferred[13] = 1;
    links.observe(event(&preferred)).unwrap();
    assert_eq!(links.preference(), Some(1));
    links.refresh(&status()).unwrap();
    assert_eq!(links.preference(), Some(1));
    assert!(links.observe(event(&notice(6, &[1]))).unwrap());
    assert!(!links.observe(event(&notice(6, &[1]))).unwrap());
    assert_eq!(links.preference(), None);
    assert_eq!(links.link(1), None);
    assert_eq!(links.link(2).unwrap().id, 0);
    // STATUS may arrive before any link route notification.
    let mut refreshed = Links::new(config(), DEVICE);
    refreshed.refresh(&status()).unwrap();
    assert!(refreshed.observe(event(&notice(2, &[0]))).unwrap());
    assert!(refreshed.link(0).is_none());
    assert!(links.observe(event(&notice(5, &[1]))).unwrap());
    let before = links;
    let mut stale = notice(2, &[0, 1]);
    stale[30] = 5;
    assert!(links.observe(event(&stale)).is_err());
    assert_eq!(links, before);
    assert!(links.observe(event(&notice(1, &[0, 0]))).is_err());
    assert_eq!(links, before);
    assert!(
        links
            .observe(Event {
                kind: Kind::LINK,
                ..event(&[])
            })
            .unwrap()
    );
    assert_eq!(links.links().count(), 0);
}

#[test]
fn lengths_identity_and_station_peer_counts_are_strict() {
    let mut links = Links::new(config(), DEVICE);
    let added = notice(1, &[0, 1, 2]);
    let all = status();
    for n in 0..added.len() {
        assert!(links.observe(event(&added[..n])).is_err());
    }
    links.observe(event(&added)).unwrap();
    let before = links;
    for n in 0..all.len() {
        assert!(links.refresh(&all[..n]).is_err());
    }
    for (at, byte) in [
        (0, 1),
        (2, 12),
        (4, 1),
        (11, 4),
        (12, 16),
        (13, 3),
        (22, 0),
        (22, 2),
        (23, 4),
        (30, 1),
        (36, 13),
        (37, 0),
        (58, 0x80),
    ] {
        let mut bad = all.clone();
        bad[at] = byte;
        assert!(links.refresh(&bad).is_err(), "{at}");
        assert_eq!(links, before);
    }
    assert!(Capabilities::parse(&[0; 8]).is_err());
    assert!(Active::parse(4).is_err());
    for n in 0..mlo::CONFIG_BYTES {
        let mut out = vec![7; n];
        assert!(config().encode(true, &mut out).is_err());
        assert_eq!(out, vec![7; n]);
    }
}

proptest! {
    #[test]
    fn link_slot_encoding(last in any::<u8>(), slots in any::<u8>(), enabled in any::<bool>()) {
        let local = MacAddr([0,1,2,3,4,last]);
        let cap = Capabilities { maximum: slots, str_links: 2, emlsr_links: 2, flags: 0 };
        let result = cap.configuration(local);
        prop_assert_eq!(result.is_ok(), (1..=3).contains(&slots));
        if let Ok(cfg) = result {
            let mut arg = [0x55; mlo::CONFIG_BYTES];
            let n = cfg.encode(enabled, &mut arg).unwrap();
            prop_assert_eq!(n, 20+usize::from(slots)*8);
            prop_assert_eq!(usize::from(arg.u16_at(2)), n-4);
            prop_assert_eq!(arg[12], if enabled {slots} else {0});
            prop_assert_eq!(cfg.link_address(slots), None);
            for index in 0..slots {
                let addr = cfg.link_address(index).unwrap();
                let expected = if slots == 1 { local } else { MacAddr([2,1,2,3,4,last.wrapping_add(index+1)]) };
                prop_assert_eq!(addr, expected);
                let at = 20 + usize::from(index) * 8;
                prop_assert_eq!(arg.array_at::<6>(at), if enabled {addr.0} else {[0;6]});
            }
        }
    }
    #[test]
    fn interrupted_status_replacement(at in 0..mlo::STATUS_BYTES, value in any::<u8>()) {
        let mut links = Links::new(config(), DEVICE);
        links.observe(event(&notice(1, &[0,1,2]))).unwrap();
        let before = links;
        let mut d = status();
        d[at] = value;
        if links.refresh(&d).is_err() {
            prop_assert_eq!(links, before);
        } else {
            prop_assert_eq!(links.links().count(), 3);
            for l in links.links() {
                prop_assert_eq!(Some(l.address), config().link_address(l.index));
                prop_assert!(l.peer.is_some());
            }
        }
    }
}
