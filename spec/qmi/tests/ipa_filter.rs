//! Classifiers and connection control on the packed firmware ABI.
use proptest::prelude::*;
use qmi::{
    Builder, Header, Message, Status,
    ipa::{
        self,
        filter::{
            Add, Firewall, FirewallRule, FirewallStatus, Handle, Index, Install, Installed, Legacy,
            List, Masked, Matches, Range, Remove, Response, Rule, Rules, Wide,
        },
    },
    packed::{Array, Record, Words},
};
fn rule() -> Rule {
    let word = Masked {
        offset: -4,
        mask: 0xff00_0000,
        value: 0x2300_0000,
    };
    let wide = Wide {
        offset: 8,
        mask: [255; 16],
        value: [0x5a; 16],
    };
    let range = Range {
        offset: 2,
        low: 443,
        high: 445,
    };
    let matches = Matches {
        bitmap: 0xffff,
        tos: Some(1),
        protocol: Some(6),
        ranges: [Some(range); 2],
        absolute: [Some(word); 2],
        traffic: Some(0xe0),
        flow: Some(0x3_4567),
        half: Some((-2, 0xabcd)),
        word: Some((4, 0x1234_abcd)),
        transport: [Some(word); 2],
        wide: [Some(wide); 2],
        metadata: Some(word),
        fragment: true,
    };
    Rule {
        family: 2,
        matches,
        action: 3,
        route: Some(7),
        mux: Some(4),
        id: 0x207,
        hashed: true,
    }
}
#[test]
fn all_equations_at_packed_offsets() {
    let m = rule().matches;
    let mut bytes = [0; 150];
    m.write(&mut bytes, 0x16).unwrap();
    assert_eq!(bytes[..12], [255, 255, 1, 1, 1, 6, 2, 2, 187, 1, 189, 1]);
    assert_eq!(bytes[17..27], [2, 252, 0, 0, 0, 255, 0, 0, 0, 0x23]);
    assert_eq!(bytes[36..43], [1, 0xe0, 1, 0x67, 0x45, 3, 0]);
    assert_eq!(
        bytes[43..53],
        [1, 254, 0xcd, 0xab, 1, 4, 0xcd, 0xab, 0x34, 0x12]
    );
    assert_eq!(bytes[53], 2);
    assert_eq!(bytes[72..74], [2, 8]);
    assert_eq!(bytes[74..90], [255; 16]);
    assert_eq!(bytes[90..106], [0x5a; 16]);
    assert_eq!(bytes[123..139], [0x5a; 16]);
    assert_eq!(bytes[139..], [1, 252, 0, 0, 0, 255, 0, 0, 0, 0x23, 1]);
    assert_eq!(Matches::read(&bytes, 0x16), Ok(m));
    for i in [2, 4, 6, 17, 36, 38, 43, 47, 53, 72, 139, 149] {
        let mut bad = bytes;
        bad[i] = 3;
        // Counts have a limit, and a flag is set by any value.
        let count = [6, 17, 53, 72].contains(&i);
        let want = if count { None } else { Some(m) };
        assert_eq!(Matches::read(&bad, 0x16).ok(), want, "{i}");
    }
    let mut bad = m;
    bad.wide[0] = None;
    assert!(bad.write(&mut bytes, 0x16).is_err());
    bad = m;
    bad.ranges[0].as_mut().unwrap().high = 0;
    assert!(bad.write(&mut bytes, 0x16).is_err());
}
#[test]
fn legacy_and_extended_identifiers() {
    let mut value = rule();
    let mut bytes = [0; 173];
    value.write(&mut bytes, 16).unwrap();
    assert_eq!(bytes[..4], [2, 0, 0, 0]);
    assert_eq!(
        bytes[154..],
        [3, 0, 0, 0, 1, 7, 0, 0, 0, 1, 4, 0, 0, 0, 7, 2, 0, 0, 1]
    );
    assert_eq!(Rule::read(&bytes, 16), Ok(value));
    let mut legacy = [0; 172];
    assert!(Legacy(value).write(&mut legacy, 16).is_err());
    value.hashed = false;
    Legacy(value).write(&mut legacy, 16).unwrap();
    assert_eq!(legacy[..4], [7, 2, 0, 0]);
    assert_eq!(legacy[4..], bytes[..168]);
    assert_eq!(Legacy::read(&legacy, 16), Ok(Legacy(value)));
}
#[test]
fn install_list_selection_and_bounds() {
    let mut raw = [0; 512];
    let rules = [rule()];
    let legacy = [Legacy(Rule {
        hashed: false,
        ..rule()
    })];
    for (list, extended, tag) in [
        (List::Legacy(Array::new(&legacy)), false, 0x10),
        (List::Extended(Rules::new(&rules)), false, 0x15),
        (List::Extended(Rules::new(&rules)), true, 0x10),
        (List::PureAck(Rules::new(&rules)), false, 0x16),
        (List::PureAck(Rules::new(&rules)), true, 0x15),
    ] {
        let req = Install {
            source: Some(9),
            ipv4: Some(1),
            ipv6: Some(0),
            extended,
            xlat: Some(Words::new(&[0])),
            firewall: Some(Words::new(&[0])),
            ..Install::new(list)
        };
        let n = req.write(&mut raw, 123).unwrap();
        let msg = Message::parse(&raw[..n]).unwrap();
        assert_eq!(
            msg.header.id,
            if extended {
                ipa::EXTENDED
            } else {
                ipa::INSTALL
            }
        );
        assert_eq!(msg.bytes(tag).unwrap()[0], 1);
        let decoded = Install::parse(msg).unwrap();
        assert_eq!(
            decoded.list.iter().collect::<Vec<_>>(),
            list.iter().collect::<Vec<_>>()
        );
        let mut other = [0; 512];
        assert_eq!(decoded.write(&mut other, 123), Ok(n));
        assert_eq!(raw[..n], other[..n]);
        assert!(
            Install {
                xlat: Some(Words::new(&[1])),
                ..req
            }
            .write(&mut other, 1)
            .is_err()
        );
    }
    let mut w = Builder::new(&mut raw, Header::request(1, ipa::INSTALL)).unwrap();
    w.u8(0x15, 0).unwrap();
    w.u8(0x16, 0).unwrap();
    let n = w.finish().unwrap();
    assert!(Install::parse(Message::parse(&raw[..n]).unwrap()).is_err());
}
#[test]
fn maximum_extended_rules_and_result() {
    let values = vec![rule(); 129];
    let mut bytes = vec![0; 23000];
    let mut req = Install::new(List::Extended(Rules::new(&values[..128])));
    assert!(req.write(&mut bytes, 1).is_err());
    req.extended = true;
    let n = req.write(&mut bytes, 1).unwrap();
    assert_eq!(n, 7 + 4 + 128 * 173);
    let msg = Message::parse(&bytes[..n]).unwrap();
    let decoded = Install::parse(msg).unwrap();
    assert_eq!(decoded.list.get(127), Some(rule()));
    let h = msg.header;
    req.list = List::Extended(Rules::new(&values));
    assert!(req.write(&mut bytes, 2).is_err());
    let ids = [12; 128];
    let reply = Response {
        status: Status::OK,
        handles: None,
        ids: Some(Words::new(&ids)),
    };
    let n = reply.write(&mut bytes, h).unwrap();
    let id = Response::parse(Message::parse(&bytes[..n]).unwrap())
        .unwrap()
        .ids
        .unwrap();
    assert_eq!(id.len(), 128);
    assert_eq!(id.get(127), Some(12));
}
#[test]
fn installed_both_index_widths() {
    let index = Index {
        handle: 45,
        index: 6,
    };
    let mut bytes = [0; 2000];
    let ids = [2; 256];
    let notify = Installed {
        indices: Array::new(core::slice::from_ref(&index)),
        success: false,
        retain: Some(true),
        ids: Some(Words::new(&[255])),
        destinations: Some(Words::new(&[2, 4])),
        extended: Some(Words::new(&ids)),
        ..Installed::new(14)
    };
    let n = notify.write(&mut bytes, 2).unwrap();
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(msg.u16(2), Ok(1));
    assert_eq!(msg.bytes(3).unwrap(), [1, 45, 0, 0, 0, 6, 0, 0, 0]);
    assert_eq!(msg.bytes(0x19).unwrap()[..2], [0, 1]);
    let decoded = Installed::parse(msg).unwrap();
    assert_eq!(decoded.indices.get(0), Some(index));
    assert_eq!(decoded.extended.unwrap().get(255), Some(2));
    assert_eq!(decoded.destinations.unwrap().get(1), Some(4));
}
#[test]
fn add_reply_and_remove_by_handle() {
    let mut b = [0; 320];
    let mut out = [0; 64];
    let mut body = [0; 64];
    let handle = Handle {
        id: 519,
        handle: 25,
    };
    let n = Add {
        rules: Some(Rules::new(&[rule()])),
        mux: Some(7),
        default_mhi: Some(false),
        xlat: Some(Words::new(&[0])),
        ..Default::default()
    }
    .write(&mut b, 4)
    .unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    let decoded = Add::parse(msg).unwrap();
    assert_eq!(decoded.rules.unwrap().get(0), Some(rule()));
    let n = Response {
        status: Status::OK,
        handles: Some(Array::new(&[handle])),
        ids: None,
    }
    .write(&mut out, msg.header)
    .unwrap();
    let reply = Response::parse(Message::parse(&out[..n]).unwrap()).unwrap();
    let n = Remove {
        handles: reply.handles,
        all: Some(false),
    }
    .write(&mut body, 5)
    .unwrap();
    let decoded = Remove::parse(Message::parse(&body[..n]).unwrap()).unwrap();
    assert_eq!(decoded.handles.unwrap().get(0), Some(handle));
    assert_eq!(decoded.all, Some(false));
}
#[test]
fn firewall_request_and_async_status() {
    let mut b = [0; 220];
    let entry = FirewallRule {
        family: 1,
        matches: rule().matches,
    };
    let n = Firewall {
        rules: Array::new(&[entry]),
        mux: 5,
        disable: Some(false),
        blacklist: Some(true),
    }
    .write(&mut b, 4)
    .unwrap();
    let decoded = Firewall::parse(Message::parse(&b[..n]).unwrap()).unwrap();
    assert_eq!(decoded.rules.get(0), Some(entry));
    assert_eq!(decoded.blacklist, Some(true));
    let state = FirewallStatus {
        success: false,
        mux: 5,
    };
    let n = state.indicate(&mut b, 7).unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.bytes(1).unwrap(), [1, 0, 0, 0, 5, 0, 0, 0]);
    assert_eq!(FirewallStatus::parse(msg), Ok(state));
}
proptest! {
#[test]
fn packed_fields(id in any::<u32>(),protocol in any::<u8>(),offset in any::<i8>(),mux in any::<u8>(),mask in any::<u32>(),value in any::<u32>()){
let mut b=[0;173];let mut r=rule();
r.id=id;r.mux=Some(u32::from(mux));r.matches.protocol=Some(protocol);
r.matches.absolute=[Some(Masked{offset,mask,value}),None];
r.write(&mut b,16).unwrap();
prop_assert_eq!(Rule::read(&b,16),Ok(r));
}
}
