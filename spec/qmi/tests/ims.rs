//! IMS, persistent configuration and phonebook manager service vectors.
use proptest::prelude::*;
use qmi::{
    Header, Message, ims, imsa, imsdcm, imsp,
    packed::Sequence,
    pbm, pdc,
    radio::{Bind, Bound, Method, Notice, Octets, Reply},
};
#[test]
fn ims_fixed_apn_table_and_shifted_policy() {
    let mut names = ims::Apns::default();
    names.0[0] = Octets(b"ims");
    names.0[5] = Octets(b"x");
    let mut b = [0; 70];
    let settings = ims::Policy {
        apns: Some(names),
        ..Default::default()
    };
    let n = ims::SetPolicy.write(&mut b, 2, settings).unwrap();
    assert_eq!(
        &b[7..n],
        &[0x19, 10, 0, 3, b'i', b'm', b's', 0, 0, 0, 0, 1, b'x']
    );
    let input = ims::SetPolicy
        .request(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert!(input.apns == Some(names));
    b[n - 2] = 2;
    assert!(
        ims::SetPolicy
            .request(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
    let current = ims::Current {
        apns: Some(names),
        ..Default::default()
    };
    let n = ims::GetPolicy
        .success(&mut b, Header::request(2, 0x48), current)
        .unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.bytes(0x1a).unwrap().len(), 10);
    assert_eq!(msg.get(0x19).unwrap(), None);
}
#[test]
fn distinct_binding_and_registration_namespaces() {
    let mut b = [0; 90];
    let n = ims::BindSubscription
        .write(&mut b, 2, Bind { subscription: 1 })
        .unwrap();
    assert_eq!(&b[7..n], &[1, 4, 0, 1, 0, 0, 0]);
    let n = imsa::BindSubscription
        .write(
            &mut b,
            2,
            Bound {
                subscription: Some(1),
            },
        )
        .unwrap();
    assert_eq!(&b[7..n], &[16, 4, 0, 1, 0, 0, 0]);
    let status = Some(imsa::REGISTERED);
    let n = imsa::GetRegistration
        .success(
            &mut b,
            Header::request(3, 0x20),
            imsa::Registration {
                status,
                ..Default::default()
            },
        )
        .unwrap();
    assert_eq!(Message::parse(&b[..n]).unwrap().u32(18), Ok(2));
    let n = imsa::RegistrationChanged
        .write(
            &mut b,
            4,
            imsa::Update {
                status,
                ..Default::default()
            },
        )
        .unwrap();
    assert_eq!(Message::parse(&b[..n]).unwrap().u32(17), Ok(2));
}
#[test]
fn ims_application_services_and_presence() {
    let services = imsa::Services {
        voice: Some(2),
        video: Some(1),
        sms_rat: Some(1),
        ..Default::default()
    };
    let mut b = [0; 64];
    let n = imsa::ServicesChanged.write(&mut b, 0, services).unwrap();
    assert_eq!(
        imsa::ServicesChanged
            .read(Message::parse(&b[..n]).unwrap())
            .unwrap(),
        services
    );
    let n = imsp::GetPresence
        .success(
            &mut b,
            Header::request(8, 0x24),
            imsp::Presence { state: Some(3) },
        )
        .unwrap();
    let result = imsp::GetPresence
        .reply(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert!(matches!(result,Reply::Success(v) if v.state==Some(3)));
}
#[test]
fn ims_data_context_and_sequence() {
    let mut b = [0; 120];
    let connection = imsdcm::Connection {
        apn: Octets(b"example"),
        kind: 0,
        radio: 1,
        family: imsdcm::IPV6,
        profile: 4,
    };
    let input = imsdcm::Request {
        connection,
        sequence: Some(23),
        subscription: None,
        slot: Some(1),
        instance: Some(2),
    };
    let n = imsdcm::Activate.write(&mut b, 0x1234, input).unwrap();
    let req = imsdcm::Activate
        .request(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert_eq!(req.connection.profile, 4);
    assert_eq!(req.sequence, Some(23));
    let data = imsdcm::Context {
        id: 3,
        sequence: Some(23),
        instance: Some(2),
        address: Some(imsdcm::Address {
            family: 1,
            address: Octets(b"2001:db8::5"),
        }),
    };
    let n = imsdcm::Activated.write(&mut b, 1, data).unwrap();
    let event = imsdcm::Activated
        .read(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert_eq!(event.id, 3);
    assert_eq!(event.address.unwrap().address.0, b"2001:db8::5");
}
#[test]
fn pbm_nested_directories() {
    let numbers = [pbm::Number {
        flags: 5,
        digits: Octets(b"test"),
    }];
    let cards = [pbm::Directory {
        session: 2,
        numbers: Sequence::new(&numbers),
    }];
    let value = pbm::Emergency {
        cards: Some(Sequence::new(&cards)),
        ..Default::default()
    };
    let mut b = [0; 55];
    let n = pbm::GetEmergency
        .success(&mut b, Header::request(1, 14), value)
        .unwrap();
    let Reply::Success(v) = pbm::GetEmergency
        .reply(Message::parse(&b[..n]).unwrap())
        .unwrap()
    else {
        panic!()
    };
    let dir = v.cards.unwrap().iter().next().unwrap();
    assert_eq!(dir.session, 2);
    assert_eq!(dir.numbers.iter().next().unwrap().digits.0, b"test");
    b[n - 5] = 7;
    assert!(
        pbm::GetEmergency
            .reply(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}
#[test]
fn phonebook_capacity_lists() {
    let caps = [pbm::Capacity {
        kind: 1,
        used: 3,
        max: 10,
        number: 20,
        name: 22,
    }];
    let session = [pbm::Books {
        session: 1,
        books: Sequence::new(&caps),
    }];
    let out = pbm::All {
        books: Some(Sequence::new(&session)),
        ..Default::default()
    };
    let mut b = [0; 40];
    let n = pbm::GetAll
        .success(&mut b, Header::request(1, 3), out)
        .unwrap();
    let Reply::Success(v) = pbm::GetAll.reply(Message::parse(&b[..n]).unwrap()).unwrap() else {
        panic!()
    };
    let info = v.books.unwrap().iter().next().unwrap();
    assert_eq!(info.books.iter().next().unwrap().used, 3);
}
#[test]
fn configuration_token_and_indication_result() {
    let mut b = [0; 80];
    let request = pdc::Query {
        kind: pdc::SOFTWARE,
        token: Some(77),
    };
    let n = pdc::GetSelected.write(&mut b, 1, request).unwrap();
    assert_eq!(&b[7..n], &[1, 4, 0, 1, 0, 0, 0, 16, 4, 0, 77, 0, 0, 0]);
    let n = pdc::Selection
        .write(
            &mut b,
            8,
            pdc::Selected {
                result: 0,
                token: Some(77),
                active: Some(Octets(&[1, 2])),
                pending: None,
            },
        )
        .unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert!(pdc::GetSelected.reply(msg).is_err());
    let event = pdc::Selection.read(msg).unwrap();
    assert_eq!(event.active.unwrap().0, &[1, 2]);
    assert_eq!(event.token, Some(77));
}
#[test]
fn configuration_segment_and_returned_lengths() {
    let mut b = [0; 80];
    let config = pdc::Id {
        kind: 1,
        id: Octets(b"id"),
    };
    let upload = pdc::Upload {
        frame: pdc::Frame {
            config,
            size: 300,
            data: Octets(&[10, 20, 30]),
        },
        token: Some(3),
    };
    let n = pdc::Load.write(&mut b, 1, upload).unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(
        msg.bytes(1).unwrap(),
        &[1, 0, 0, 0, 2, b'i', b'd', 44, 1, 0, 0, 3, 0, 10, 20, 30]
    );
    assert_eq!(pdc::Load.request(msg).unwrap().frame.size, 300);
    let progress = pdc::Progress {
        result: 0,
        token: Some(3),
        received: Some(3),
        remaining: Some(297),
        reset: Some(0),
    };
    let n = pdc::Loaded.write(&mut b, 22, progress).unwrap();
    let v = pdc::Loaded.read(Message::parse(&b[..n]).unwrap()).unwrap();
    assert_eq!(v.remaining, Some(297));
}
proptest! {
    #[test]
    fn service_selection(voice in any::<bool>(),sms in any::<bool>(),mode in any::<u32>()){
        let options=ims::Settings{voice:Some(voice),sms:Some(sms),mode:Some(mode),..Default::default()};
        let mut b=[0;32];
        let n=ims::SetServices.write(&mut b,42,options).unwrap();
        let v=ims::SetServices.request(Message::parse(&b[..n]).unwrap()).unwrap();
        prop_assert_eq!(v,options);
    }
    #[test]
    fn pdc_completion_result(token in any::<u32>(),result in any::<u16>()){
        let mut b=[0;19];
        let value=pdc::Completion{result,token:Some(token)};
        let n=pdc::Activated.write(&mut b,0,value).unwrap();
        let got=pdc::Activated.read(Message::parse(&b[..n]).unwrap()).unwrap();
        prop_assert_eq!(got.token,Some(token));
        prop_assert_eq!(got.result,result);
    }
}
