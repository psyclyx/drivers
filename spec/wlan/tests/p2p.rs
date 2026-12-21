//! Push-button method selection in Wi-Fi Direct Group Owner negotiation.
use proptest::prelude::*;
use wlan::{
    Channel, Error, Id, ie,
    p2p::{Action, Kind, Message, Profile, discovery},
};

fn node(id: u8) -> Profile<'static> {
    Profile {
        device: [2, 3, 4, 5, 6, id],
        interface: [2, 8, 4, 5, 6, id],
        name: "test",
        device_type: [1, 2],
        ssid: if id == 1 {
            b"DIRECT-A1"
        } else {
            b"DIRECT-Z8-peer"
        },
        country: *b"XX",
        timeout: [8, 11],
        intent: id,
        listen: Channel::from_mhz(2437).unwrap(),
        operating: Channel::from_mhz(5200).unwrap(),
    }
}

fn bytes(tx: &Action) -> Vec<u8> {
    let mut dst = [0xcc; 192];
    let len = tx.encode(&mut dst).unwrap();
    assert!(dst[len..].iter().all(|b| *b == 0xcc));
    dst[..len].to_vec()
}
fn receive(tx: &Action) -> Message {
    Message::parse(&bytes(tx)).unwrap().unwrap()
}

#[test]
fn public_action_and_nested_orders() {
    // Independently assembled request, including both vendor domains.
    let header = [4, 9, 0x50, 0x6f, 0x9a, 9, 0, 45];
    let method = [
        221, 15, 0, 0x50, 0xf2, 4, 0x10, 0x4a, 0, 1, 0x10, 0x10, 0x12, 0, 2, 0, 4,
    ];
    let mut value = vec![
        2, 2, 0, 0x04, 0, 4, 1, 0, 3, 5, 2, 0, 8, 11, 6, 5, 0, b'X', b'X', 4, 81, 6, 9, 6, 0, 2, 8,
        4, 5, 6, 1, 11, 10, 0, b'X', b'X', 4, 81, 2, 1, 6, 115, 1, 40, 13, 25, 0, 2, 3, 4, 5, 6, 1,
        0, 0x80, 0, 1, 0, 0x50, 0xf2, 4, 0, 2, 0, 0x10, 0x11, 0, 4, b't', b'e', b's', b't', 17, 5,
        0, b'X', b'X', 4, 115, 40,
    ];
    let make = |v: &[u8]| {
        let mut result = [header.as_slice(), method.as_slice()].concat();
        for part in v.chunks(20) {
            let content = [&[0x50, 0x6f, 0x9a, 9][..], part].concat();
            let mut buf = [0; 28];
            let n = ie::write(Id::VENDOR, &content, &mut buf).unwrap();
            result.extend_from_slice(&buf[..n]);
        }
        result
    };
    let wire = make(&value);
    let parsed = Message::parse(&wire).unwrap().unwrap();
    assert_eq!(parsed.device(), Some(node(1).device));
    assert_eq!(discovery(&wire[8..]).unwrap(), Some(node(1).device));
    let a = Action::response(node(2), node(1).device, parsed).unwrap();
    assert_eq!(
        (a.device(), a.peer(), a.bssid(), a.token()),
        (node(2).device, node(1).device, node(2).device, 45)
    );
    assert_eq!(receive(&a).kind(), Kind::Response);
    value.extend_from_slice(&[4, 1, 0, 0]);
    assert_eq!(Message::parse(&make(&value)), Err(Error::Malformed));
}

#[test]
fn invalid_client_and_ties() {
    let p = node(1);
    let q = node(2);
    for local in [
        Profile { intent: 16, ..p },
        Profile { name: "", ..p },
        Profile { name: "\0", ..p },
        Profile {
            ssid: b"DIRECT--X",
            ..p
        },
        Profile {
            interface: q.device,
            ..p
        },
        Profile {
            listen: p.operating,
            ..p
        },
        Profile {
            country: *b"xx",
            ..p
        },
        Profile {
            operating: Channel::from_mhz(5210).unwrap(),
            ..p
        },
        Profile {
            operating: Channel::from_mhz(5975).unwrap(),
            ..p
        },
    ] {
        assert!(Action::request(local, q.device, 1, false).is_err());
    }
    for peer in [[1, 2, 3, 4, 5, 6], [0; 6], p.device, p.interface] {
        assert!(Action::request(p, peer, 1, true).is_err());
    }
    assert!(Action::request(p, q.device, 0, true).is_err());
    let a = Action::request(Profile { intent: 15, ..p }, q.device, 1, true).unwrap();
    let msg = receive(&a);
    for peer in [
        Profile { intent: 15, ..q },
        Profile {
            operating: p.listen,
            ..q
        },
        Profile {
            interface: p.interface,
            ..q
        },
    ] {
        assert!(Action::response(peer, p.device, msg).is_err());
    }
    assert!(Action::response(q, node(3).device, msg).is_err());
    let mut short = [0xaa; 191];
    let n = bytes(&a).len();
    assert_eq!(a.encode(&mut short[..n - 1]), Err(Error::Space));
    assert_eq!(short, [0xaa; 191]);
}

#[test]
fn refusal_replay_and_altered_group() {
    let a = Action::request(node(1), node(2).device, 0x81, false).unwrap();
    let b = Action::response(node(2), node(1).device, receive(&a)).unwrap();
    let reject = Message::parse(&[
        4, 9, 0x50, 0x6f, 0x9a, 9, 1, 0x81, 221, 8, 0x50, 0x6f, 0x9a, 9, 0, 1, 0, 3,
    ])
    .unwrap()
    .unwrap();
    assert_eq!(reject.status(), 3);
    assert!(a.confirm(reject).is_err());
    assert!(b.confirm(receive(&a)).is_err());
    let c = a.confirm(receive(&b)).unwrap();
    let group = c.confirmed().unwrap();
    assert_eq!(group.owner(), node(2).device);
    assert_eq!(group.ssid(), node(2).ssid);
    assert_eq!(b.accepted(receive(&c)).unwrap().owner(), group.owner());
    let mut altered = bytes(&b);
    let owner = altered.windows(7).position(|w| w == b"DIRECT-").unwrap() - 6;
    altered[owner + 5] = 3;
    assert!(
        a.confirm(Message::parse(&altered).unwrap().unwrap())
            .is_err()
    );
    let mut stale = bytes(&c);
    stale[7] -= 1;
    assert!(
        b.accepted(Message::parse(&stale).unwrap().unwrap())
            .is_err()
    );
    let mut method = bytes(&a);
    method[24] = 1;
    assert_eq!(Message::parse(&method), Err(Error::Unsupported));
}

#[test]
fn strict_truncation_of_required_fields() {
    let a = Action::request(node(1), node(2).device, 1, true).unwrap();
    let b = Action::response(node(2), node(1).device, receive(&a)).unwrap();
    let c = a.confirm(receive(&b)).unwrap();
    for v in [&a, &b, &c] {
        let wire = bytes(v);
        for len in 0..wire.len() {
            assert!(!matches!(Message::parse(&wire[..len]), Ok(Some(_))));
        }
    }
}

proptest! {
    #[test]
    fn election(
        own in 0u8..=15,
        peer in 0u8..=15,
        tie in any::<bool>(),
        token in 1u8..=255,
        name in "[A-Za-z0-9]{1,32}",
        suffix in proptest::collection::vec(any::<u8>(),0..=23),
        freq in prop::sample::select(vec![2412u16,2437,2472,5180,5260,5720,5745,5825,5885]),
    ) {
        let operating=Channel::from_mhz(freq).unwrap();
        let ssid=[b"DIRECT-Q8".as_slice(),suffix.as_slice()].concat();
        let p=Profile{intent:own,name:&name,operating,..node(1)};
        let q=Profile{intent:peer,ssid:&ssid,name:&name,operating,..node(2)};
        let a=Action::request(p,q.device,token,tie).unwrap();
        let b=Action::response(q,p.device,receive(&a));
        if own==15 && peer==15 {
            prop_assert!(b.is_err());
        } else {
            let b=b.unwrap();
            let c=a.confirm(receive(&b)).unwrap();
            let first=c.confirmed().unwrap();
            let second=b.accepted(receive(&c)).unwrap();
            let expected=if own>peer || (own==peer && tie){p}else{q};
            prop_assert_eq!(first.owner(),expected.device);
            prop_assert_eq!(second.owner(),first.owner());
            prop_assert_eq!(first.peer_interface(),q.interface);
            prop_assert_eq!(second.peer_interface(),p.interface);
            prop_assert_eq!(first.ssid(),second.ssid());
            prop_assert_eq!(first.ssid(),expected.ssid);
            prop_assert_eq!(first.channel(),operating);
            prop_assert_eq!(second.channel(),operating);
        }
    }

    #[test]
    fn unsupported_or_malformed_lengths(body in proptest::collection::vec(any::<u8>(),0..640), ty in 0u8..4){
        let mut message=vec![4,9,0x50,0x6f,0x9a,9,ty,7];
        message.extend_from_slice(&body);
        if let Ok(Some(m))=Message::parse(&message){
            prop_assert_eq!(m.token(),7);
            prop_assert_eq!(m.kind() as u8,ty);
        }
        let _=discovery(&body);
    }
}
