//! Subscription, IMS bearer selection and access-specific reports.
use proptest::prelude::*;
use qmi::{
    Header, Message,
    nas::{self, subscription as s},
    packed::Sequence,
    radio::{Method, Notice, Octets, Reply},
};

#[test]
fn standby_roles_use_distinct_request_response_and_event_layouts() {
    let mut b = [0; 96];
    let request = s::Preference {
        mode: Some(2),
        data: Some(1),
        voice: Some(0),
        ..Default::default()
    };
    let n = s::SetStandby.write(&mut b, 4, request).unwrap();
    assert_eq!(&b[7..n], &[16, 1, 0, 2, 18, 1, 0, 1, 19, 1, 0, 0]);
    let current = s::Standby {
        mode: Some(2),
        data: Some(1),
        voice: Some(0),
        ..Default::default()
    };
    let n = s::GetStandby
        .success(&mut b, Header::request(5, 0x5c), current)
        .unwrap();
    assert_eq!(&b[14..n], &[16, 1, 0, 2, 19, 1, 0, 1, 20, 1, 0, 0]);
    let update = s::Changes {
        info: Some(s::StandbyInfo {
            mode: 2,
            priority: 1,
            active: 1,
            data: 1,
        }),
        voice: Some(0),
    };
    let n = s::StandbyChanged.write(&mut b, 0, update).unwrap();
    assert_eq!(&b[7..n], &[16, 4, 0, 2, 1, 1, 1, 17, 1, 0, 0]);
    assert_eq!(
        s::StandbyChanged
            .read(Message::parse(&b[..n]).unwrap())
            .unwrap()
            .info
            .unwrap()
            .data,
        1
    );
}
#[test]
fn registration_report_and_network_preference() {
    let mut b = [0; 70];
    let states = [
        s::Registration {
            kind: 0,
            registered: true,
        },
        s::Registration {
            kind: 1,
            registered: false,
        },
    ];
    let n = s::UpdateIms
        .write(
            &mut b,
            2,
            s::Registrations {
                radio: 8,
                states: Sequence::new(&states),
            },
        )
        .unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(2).unwrap(), &[2, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0]);
    assert!(s::UpdateIms.request(m).unwrap().states.iter().eq(states));
    let preference = s::Access {
        radio: 8,
        services: 3,
    };
    let n = s::GetIms
        .success(
            &mut b,
            Header::request(4, 0x73),
            s::Ims {
                preference: Some(preference),
            },
        )
        .unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(16).unwrap(), &[8, 3, 0, 0, 0, 0, 0, 0, 0]);
    assert!(
        matches!(s::GetIms.reply(m).unwrap(),Reply::Success(data) if data.preference==Some(preference))
    );
    let n = s::ImsChanged
        .write(&mut b, 1, s::ImsEvent { preference })
        .unwrap();
    assert_eq!(&b[7..n], &[1, 9, 0, 8, 3, 0, 0, 0, 0, 0, 0, 0]);
}
#[test]
fn operator_name_and_mode_update() {
    let mut b = [0; 70];
    let v = s::Names {
        provider: Some(s::Provider {
            encoding: 2,
            name: Octets(b"mock"),
        }),
        ..Default::default()
    };
    let n = s::NamesChanged.write(&mut b, 1, v).unwrap();
    assert_eq!(&b[7..n], b"\x11\x06\x00\x02\x04mock");
    let n = s::SelectionChanged
        .write(
            &mut b,
            3,
            nas::selection::Current {
                modes: Some(0x50),
                ..Default::default()
            },
        )
        .unwrap();
    assert_eq!(&b[7..n], &[17, 2, 0, 0x50, 0]);
}
#[test]
fn repeated_temporary_identifiers_reject_wrong_width() {
    let mut b = [0; 32];
    let n = s::TemporaryIdChanged
        .write(&mut b, 2, s::TemporaryId { value: [1; 16] })
        .unwrap();
    assert_eq!(n, 26);
    b[5] -= 1;
    b[8] -= 1;
    assert!(
        s::TemporaryIdChanged
            .read(Message::parse(&b[..n - 1]).unwrap())
            .is_err()
    );
}
proptest! {
#[test]
fn lte_time_preserves_signed_offset(offset in any::<i8>(),absolute in any::<u64>()){
let mut b=[0;42];
let n=s::Sib16Changed.write(&mut b,7,s::Sib16{offset:Some(offset),absolute:Some(absolute),..Default::default()}).unwrap();
let v=s::Sib16Changed.read(Message::parse(&b[..n]).unwrap()).unwrap();
prop_assert_eq!(v.offset,Some(offset));
prop_assert_eq!(v.absolute,Some(absolute));
}
}
