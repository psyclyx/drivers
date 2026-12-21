//! Locator, notifier and ADSP low-power service message vectors.
use proptest::prelude::*;
use qmi::{
    Builder, Header, Message, ServiceError, Status,
    pgs::{self, Vote},
    servreg::{
        NAME,
        locator::{self, Entry, List},
        notify::{self, Action, State, Update},
    },
};
#[test]
fn manual_vote() {
    let mut bytes = [0; pgs::REPLY];
    let n = Vote(true).write(&mut bytes, 0x3412).unwrap();
    assert_eq!(n, pgs::REQUEST);
    assert_eq!(bytes[..n], [0, 0x12, 0x34, 1, 0, 4, 0, 1, 1, 0, 1]);
    let message = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(Vote::parse(message), Ok(Vote(true)));
    let request = message.header;
    bytes[n - 1] = 2;
    assert_eq!(
        Vote::parse(Message::parse(&bytes[..n]).unwrap()),
        Err(ServiceError::Value(1))
    );
    let m = pgs::respond(&mut bytes, request, Status::failure(9)).unwrap();
    assert_eq!(m, pgs::REPLY);
    let response = Message::parse(&bytes).unwrap();
    assert_eq!(pgs::status(response), Ok(Status::failure(9)));
    assert!(Vote::parse(response).is_err());
    assert!(pgs::respond(&mut bytes, request.response(), Status::OK).is_err());
}
#[test]
fn domain_lookup() {
    let mut bytes = [0; locator::MAX_QUERY];
    for request in [
        locator::Request::Lookup {
            service: b"service",
            offset: Some(16),
        },
        locator::Request::Lookup {
            service: b"service",
            offset: None,
        },
        locator::Request::Indications(None),
        locator::Request::Indications(Some(false)),
        locator::Request::Indications(Some(true)),
    ] {
        let n = request.write(&mut bytes, 7).unwrap();
        let message = Message::parse(&bytes[..n]).unwrap();
        assert_eq!(locator::Request::parse(message), Ok(request));
    }
    let n = locator::Request::Lookup {
        service: &[b'a'; NAME],
        offset: Some(u32::MAX),
    }
    .write(&mut bytes, 0)
    .unwrap();
    assert_eq!(n, locator::MAX_QUERY);
    let n = locator::update(&mut bytes, 2).unwrap();
    assert_eq!(
        locator::updated(Message::parse(&bytes[..n]).unwrap()),
        Ok(())
    );
}
#[test]
fn nested_lists() {
    let mut bytes = [0; locator::MAX_RESPONSE];
    let entries = [
        Entry {
            name: b"a",
            instance: 7,
            data: None,
        },
        Entry {
            name: b"ab",
            instance: 16,
            data: Some(0x4433_2211),
        },
    ];
    let page = locator::Response {
        status: Status::OK,
        total: Some(7),
        revision: Some(12),
        domains: Some(List::new(&entries).unwrap()),
    };
    let n = page
        .write(&mut bytes, Header::request(3, locator::LOOKUP))
        .unwrap();
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(
        msg.bytes(0x12).unwrap(),
        &[
            2, 1, b'a', 7, 0, 0, 0, 0, 0, 0, 0, 0, 2, b'a', b'b', 16, 0, 0, 0, 1, 0x11, 0x22, 0x33,
            0x44
        ]
    );
    let parsed = locator::Response::parse(msg).unwrap();
    assert_eq!(parsed, page);
    let mut second = [0; locator::MAX_RESPONSE];
    let n2 = parsed
        .write(&mut second, Header::request(3, locator::LOOKUP))
        .unwrap();
    assert_eq!(bytes[..n], second[..n2]);
    assert!(
        parsed
            .write(&mut second, Header::request(0, locator::REGISTER))
            .is_err()
    );
}
#[test]
fn list_maxima() {
    let name = &[b'x'; NAME];
    let item = Entry {
        name,
        instance: 0x1234,
        data: Some(7),
    };
    let entries = [item; locator::MAX_ENTRIES];
    let list = List::new(&entries).unwrap();
    let reg = locator::Request::Register {
        domain: name,
        services: list,
    };
    let mut request = [0; locator::MAX_REQUEST];
    assert_eq!(reg.write(&mut request, 9), Ok(request.len()));
    assert_eq!(
        locator::Request::parse(Message::parse(&request).unwrap()),
        Ok(reg)
    );
    assert!(reg.write(&mut request[1..], 0).is_err());
    let mut reply = [0; locator::MAX_RESPONSE];
    let page = locator::Response {
        status: Status::OK,
        total: Some(200),
        revision: Some(7),
        domains: Some(list),
    };
    assert_eq!(
        page.write(&mut reply, Header::request(0, locator::LOOKUP)),
        Ok(reply.len())
    );
    let response = locator::Response::parse(Message::parse(&reply).unwrap()).unwrap();
    assert_eq!(
        response.domains.unwrap().iter().collect::<Vec<_>>(),
        entries
    );
    assert!(List::new(&[item; 33]).is_err());
    assert!(
        List::new(&[Entry {
            name: b"bad\0",
            ..item
        }])
        .is_err()
    );
}
#[test]
fn malformed_nested_lists() {
    for data in [
        &[][..],
        &[0, 0],
        &[33],
        &[1],
        &[1, 65],
        &[1, 1, b'x', 0, 0, 0, 0, 3, 0, 0, 0, 0],
        &[1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0],
    ] {
        let mut reply = [0; 64];
        let mut b =
            Builder::new(&mut reply, Header::request(0, locator::LOOKUP).response()).unwrap();
        b.status(Status::OK).unwrap();
        b.bytes(0x12, data).unwrap();
        let n = b.finish().unwrap();
        assert!(locator::Response::parse(Message::parse(&reply[..n]).unwrap()).is_err());
    }
}
#[test]
fn listener_messages() {
    let name = &[b't'; NAME];
    let mut bytes = [0; notify::MAX_RECEIVE];
    for action in [
        Action::Register(true),
        Action::Register(false),
        Action::Query,
        Action::Restart,
        Action::Acknowledge(7),
    ] {
        let request = notify::Request { name, action };
        let n = request.write(&mut bytes, 35).unwrap();
        let msg = Message::parse(&bytes[..n]).unwrap();
        assert_eq!(notify::Request::parse(msg), Ok(request));
        let header = msg.header;
        let state = matches!(action, Action::Register(_) | Action::Query);
        let result = notify::Response {
            status: Status::OK,
            current: state.then_some(State::Up),
        };
        let n = result.write(&mut bytes, header).unwrap();
        assert_eq!(
            notify::Response::parse(Message::parse(&bytes[..n]).unwrap()),
            Ok(result)
        );
        if !state {
            assert!(
                notify::Response {
                    current: Some(State::Down),
                    ..result
                }
                .write(&mut bytes, header)
                .is_err()
            );
        }
    }
    for bad in [&[][..], b"embedded\0nul", &[b'u'; 65]] {
        assert!(
            notify::Request {
                name: bad,
                action: Action::Query
            }
            .write(&mut bytes, 0)
            .is_err()
        );
    }
}
proptest! {
 #[test]
 fn update_acknowledges_nested_transaction(header in any::<u16>(),transaction in any::<u16>(),idx in 0usize..4){
 let mut bytes=[0;notify::MAX_RECEIVE];
 let update=Update{name:&[b'c';64],current:[State::Down,State::EarlyDown,State::Up,State::Uninitialized][idx],transaction};
 prop_assert_eq!(update.write(&mut bytes,header),Ok(notify::MAX_RECEIVE));
 let decoded=Update::parse(Message::parse(&bytes).unwrap()).unwrap();
 prop_assert_eq!(decoded,update);
 let mut request=[0;notify::MAX_REQUEST];
 prop_assert_eq!(decoded.acknowledge().write(&mut request,header),Ok(notify::MAX_REQUEST));
 let parsed=notify::Request::parse(Message::parse(&request).unwrap()).unwrap();
 prop_assert_eq!(parsed.action,Action::Acknowledge(transaction));
 }
 #[test]
 fn list_decoder_never_reads_past_value(data in proptest::collection::vec(any::<u8>(),0..128)){
 let mut bytes=[0;256];
 let mut w=Builder::new(&mut bytes,Header::request(0,locator::REGISTER)).unwrap();
 w.bytes(1,b"domain").unwrap();
 w.bytes(2,&data).unwrap();
 let n=w.finish().unwrap();
 if let Ok(locator::Request::Register{services,..})=locator::Request::parse(Message::parse(&bytes[..n]).unwrap()){
 let lengths=services.iter().map(|e|10+e.name.len()).sum::<usize>();
 prop_assert_eq!(lengths+1,data.len());
 prop_assert_eq!(services.len(),data[0] as usize);
 prop_assert!(services.len()<=32);
 }
 }
}
