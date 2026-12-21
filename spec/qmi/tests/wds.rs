//! Data session, quality of service and availability messages.
use proptest::prelude::*;
use qmi::{
    Builder, Error, Header, Message, ServiceError, Status,
    data::Endpoint,
    dsd,
    packed::Sequence,
    qos,
    radio::{Empty, Method, Notice, Octets, Reply, Supported},
    wds::{self, events, profile, runtime},
};
#[test]
fn activation_and_handle_wire_vectors() {
    let mut b = [0; 80];
    let settings = wds::StartSettings {
        apn: Some(b"test"),
        family: Some(6),
        profile: Some(3),
        ..Default::default()
    };
    let n = wds::Start.write(&mut b, 0x12ab, settings).unwrap();
    assert_eq!(
        &b[..n],
        &[
            0, 0xab, 0x12, 0x20, 0, 15, 0, 0x14, 4, 0, b't', b'e', b's', b't', 0x19, 1, 0, 6, 0x31,
            1, 0, 3
        ]
    );
    let m = Message::parse(&b[..n]).unwrap();
    let parsed = wds::Start.request(m).unwrap();
    assert_eq!(parsed.apn, Some(&b"test"[..]));
    let h = m.header;
    let n = wds::Start
        .success(
            &mut b,
            h,
            wds::Started {
                handle: 0x1234_5678,
            },
        )
        .unwrap();
    assert_eq!(
        &b[..n],
        &[
            2, 0xab, 0x12, 0x20, 0, 14, 0, 2, 4, 0, 0, 0, 0, 0, 1, 4, 0, 0x78, 0x56, 0x34, 0x12
        ]
    );
    let m = Message::parse(&b[..n]).unwrap();
    assert!(m.header.matches(h));
    assert!(matches!(
        wds::Start.reply(m),
        Ok(Reply::Success(wds::Started {
            handle: 0x1234_5678
        }))
    ));
    assert!(wds::Stop.reply(m).is_err());
    assert!(wds::Start.request(m).is_err());
}
#[test]
fn rejected_activation_has_separate_schema() {
    let mut b = [0; 64];
    let h = Header::request(33, wds::Start::ID);
    let mut w = Builder::new(&mut b, h.response()).unwrap();
    w.status(Status::failure(14)).unwrap();
    w.u16(16, 75).unwrap();
    w.bytes(17, &[3, 0, 0xfa, 0xff]).unwrap();
    let n = w.finish().unwrap();
    let Reply::Rejected(failure) = wds::Start.reply(Message::parse(&b[..n]).unwrap()).unwrap()
    else {
        panic!()
    };
    assert_eq!(failure.status.error, 14);
    assert_eq!(
        failure.detail::<wds::End>().unwrap(),
        wds::End {
            reason: Some(75),
            detail: Some(wds::Reason {
                domain: 3,
                cause: -6
            })
        }
    );
    b[10] = 0;
    assert!(matches!(
        wds::Start.reply(Message::parse(&b[..n]).unwrap()),
        Err(ServiceError::Wire(Error::Missing(1)))
    ));
}
#[test]
fn event_status_requires_exact_width_and_boolean() {
    let mut b = [0; 64];
    let n = wds::StatusChanged
        .write(
            &mut b,
            31,
            wds::LinkChange {
                change: wds::Change {
                    state: wds::CONNECTED,
                    reconfigure: true,
                },
                reason: None,
                detail: None,
                family: Some(wds::IPV4),
                bearer: Some(3),
                xlat: Some(false),
                technology: None,
            },
        )
        .unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.header.transaction, 31);
    assert_eq!(wds::StatusChanged.read(m).unwrap().family, Some(4));
    assert!(wds::GetStatus.reply(m).is_err());
    b[11] = 3;
    assert_eq!(
        wds::StatusChanged.read(Message::parse(&b[..n]).unwrap()),
        Err(ServiceError::Value(1))
    );
    b[11] = 1;
    b[12] = 1;
    assert_eq!(
        wds::StatusChanged.read(Message::parse(&b[..n]).unwrap()),
        Err(ServiceError::Wire(Error::Duplicate(1)))
    );
}
#[test]
fn profile_change_reuses_settings_without_duplicate_key() {
    let mut b = [0; 90];
    let key = profile::Id { kind: 1, index: 23 };
    let mut fields = profile::Settings {
        apn: Some(b"demo"),
        password: Some(b"sample"),
        ..Default::default()
    };
    let n = wds::EditProfile
        .write(
            &mut b,
            3,
            profile::Edit {
                key,
                settings: fields,
            },
        )
        .unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(1), Ok(&[1, 23][..]));
    assert!(wds::CreateProfile.request(m).is_err());
    let r = wds::EditProfile.request(m).unwrap();
    assert_eq!(r.key, key);
    assert_eq!(r.settings.password, fields.password);
    assert!(
        wds::EditProfile
            .write(
                &mut b[..n - 1],
                3,
                profile::Edit {
                    key,
                    settings: fields
                }
            )
            .is_err()
    );
    fields.password = None;
    let n = wds::CreateProfile
        .write(
            &mut b,
            1,
            profile::Create {
                key: 0,
                settings: fields,
            },
        )
        .unwrap();
    assert_eq!(
        wds::CreateProfile
            .request(Message::parse(&b[..n]).unwrap())
            .unwrap()
            .key,
        0
    );
    b[7] = 0x14;
    assert!(
        wds::CreateProfile
            .request(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}
#[test]
fn profile_list_validates_nested_strings() {
    let entries = [
        profile::Entry {
            id: profile::Id { kind: 0, index: 7 },
            name: Octets(b"first"),
        },
        profile::Entry {
            id: profile::Id { kind: 1, index: 2 },
            name: Octets(b"other"),
        },
    ];
    let mut b = [0; 80];
    let n = wds::ListProfiles
        .success(
            &mut b,
            Header::request(1, 0x2a),
            profile::List {
                entries: Sequence::new(&entries),
            },
        )
        .unwrap();
    let Reply::Success(info) = wds::ListProfiles
        .reply(Message::parse(&b[..n]).unwrap())
        .unwrap()
    else {
        panic!()
    };
    assert_eq!(info.entries.len(), 2);
    assert_eq!(info.entries.iter().last().unwrap().name.0, b"other");
    b[n - 6] = 15;
    assert!(
        wds::ListProfiles
            .reply(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}
#[test]
fn active_ipv6_and_multilevel_search_list() {
    let src = [Octets(&b"internal"[..]), Octets(&b"test"[..])];
    let address = runtime::Ipv6 {
        address: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16],
        prefix: 64,
    };
    let mut b = [0; 100];
    let n = wds::GetSettings
        .success(
            &mut b,
            Header::request(10, 0x2d),
            runtime::Settings {
                address6: Some(address),
                search: Some(Sequence::new(&src)),
                mtu: Some(1500),
                ..Default::default()
            },
        )
        .unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(&m.bytes(0x25).unwrap()[..16], address.address);
    assert_eq!(&m.bytes(0x2a).unwrap()[..3], &[2, 8, 0]);
    let Reply::Success(v) = wds::GetSettings.reply(m).unwrap() else {
        panic!()
    };
    assert_eq!(v.address6, Some(address));
    assert_eq!(v.mtu, Some(1500));
    assert!(v.search.unwrap().iter().eq(src));
    b[n - 5] = 1;
    assert!(
        wds::GetSettings
            .reply(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}
#[test]
fn selected_report_carries_nested_systems() {
    let networks = [runtime::Bearer {
        network: 2,
        rat: 0x10,
        options: 0x23,
    }];
    let mut b = [0; 70];
    let n = wds::Event
        .write(
            &mut b,
            1,
            events::Report {
                tx_bytes: Some(1 << 40),
                systems: Some(events::Systems {
                    preferred: 2,
                    networks: Sequence::new(&networks),
                }),
                removed: Some(Sequence::new(&[1, 2])),
                ..Default::default()
            },
        )
        .unwrap();
    let report = wds::Event.read(Message::parse(&b[..n]).unwrap()).unwrap();
    assert_eq!(report.tx_bytes, Some(1 << 40));
    assert!(report.systems.unwrap().networks.iter().eq(networks));
    assert!(report.removed.unwrap().iter().eq([1, 2]));
}
#[test]
fn capability_bit_order_and_bounds() {
    let mut b = [0; 32];
    let n = wds::GetSupported
        .success(
            &mut b,
            Header::request(42, 0x1e),
            Supported {
                bits: Some(Octets(&[0x01, 0x80])),
            },
        )
        .unwrap();
    let Reply::Success(v) = wds::GetSupported
        .reply(Message::parse(&b[..n]).unwrap())
        .unwrap()
    else {
        panic!()
    };
    assert_eq!(v.supports(0), Some(true));
    assert_eq!(v.supports(15), Some(true));
    assert_eq!(v.supports(16), Some(false));
    assert_eq!(Supported::default().supports(0), None);
}
#[test]
fn qos_and_dsd_have_independent_service_numbers() {
    let mut b = [0; 64];
    let n = qos::BindMux
        .write(
            &mut b,
            1,
            qos::Mux {
                endpoint: Some(Endpoint {
                    kind: 4,
                    interface: 8,
                }),
                mux: Some(6),
                direction: Some(1),
            },
        )
        .unwrap();
    assert_eq!(
        &b[7..n],
        &[16, 8, 0, 4, 0, 0, 0, 8, 0, 0, 0, 17, 1, 0, 6, 18, 1, 0, 1]
    );
    assert_eq!(qos::BindMux::SERVICE, 4);
    assert_eq!(dsd::GetSystems::SERVICE, 0x2a);
    let n = dsd::GetSystems.write(&mut b, 7, Empty).unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert!(wds::GetStatistics.request(m).is_err());
    let systems = [dsd::System {
        technology: 1,
        rat: 6,
        options: 1 << 45,
    }];
    let n = dsd::Changed
        .write(
            &mut b,
            8,
            dsd::Systems {
                available: Some(Sequence::new(&systems)),
            },
        )
        .unwrap();
    assert!(
        dsd::Changed
            .read(Message::parse(&b[..n]).unwrap())
            .unwrap()
            .available
            .unwrap()
            .iter()
            .eq(systems)
    );
}
#[test]
fn extensions_must_be_optional() {
    let mut b = [0; 40];
    let mut w = Builder::new(&mut b, Header::request(7, wds::Start::ID)).unwrap();
    w.u32(0x99, 2).unwrap();
    w.u8(0x19, 4).unwrap();
    let n = w.finish().unwrap();
    assert_eq!(
        wds::Start
            .request(Message::parse(&b[..n]).unwrap())
            .unwrap()
            .family,
        Some(4)
    );
    b[7] = 7;
    assert!(matches!(
        wds::Start.request(Message::parse(&b[..n]).unwrap()),
        Err(ServiceError::Wire(Error::Unknown(7)))
    ));
}
proptest! {
    #[test]
    fn flow_round_trip(id in any::<u32>(),status in any::<u8>(),event in any::<u8>()){
        let change=qos::Event{id,status,event};
        let mut b=[0;16];
        let n=qos::Changed.write(&mut b,42,qos::Transition{change}).unwrap();
        prop_assert_eq!(qos::Changed.read(Message::parse(&b[..n]).unwrap()).unwrap().change,change);
    }
    #[test]
    fn counted_access_point(name in proptest::collection::vec(any::<u8>(),0..270),mask in any::<u64>()){
        let mut b=[0;301];
        let roles=dsd::Roles{entry:dsd::Entry{name:Octets(&name),kinds:mask},priority:Some(mask)};
        let result=dsd::SetApn.write(&mut b,1,roles);
        if name.len()<=255{
            let m=Message::parse(&b[..result.unwrap()]).unwrap();
            let r=dsd::SetApn.request(m).unwrap();
            prop_assert_eq!(r.entry.name.0,name.as_slice());
            prop_assert_eq!(r.entry.kinds,mask);
        }else{
            prop_assert_eq!(result,Err(ServiceError::Value(1)));
        }
    }
}
