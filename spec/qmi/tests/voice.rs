//! Voice, supplementary services and wireless messaging.
use proptest::prelude::*;
use qmi::{
    Builder, Header, Message, Status,
    packed::Sequence,
    radio::{Method, Notice, Octets, Reply, Wide},
    voice, wms,
};
const CALL: voice::Call = voice::Call {
    id: 7,
    state: voice::state::INCOMING,
    kind: 2,
    direction: 2,
    mode: 4,
    multipart: 0,
    line: 0,
};
fn message() -> wms::Pdu<'static> {
    wms::Pdu {
        format: wms::POINT_TO_POINT,
        data: Octets(&[0x55, 0x81, 0x20]),
    }
}

#[test]
fn call_inventory_query_and_indication() {
    let calls = [CALL];
    let parties = [voice::Party {
        id: 7,
        presentation: 0,
        digits: Octets(b"sample"),
    }];
    let mut b = [0; 70];
    let data = voice::Update {
        parties: Some(Sequence::new(&parties)),
        ..voice::Update::new(Sequence::new(&calls))
    };
    let n = voice::CallsChanged.write(&mut b, 8, data).unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.bytes(1).unwrap(), &[1, 7, 2, 2, 2, 4, 0, 0]);
    assert_eq!(&msg.bytes(16).unwrap()[..4], &[1, 7, 0, 6]);
    let observed = voice::CallsChanged.read(msg).unwrap();
    assert!(observed.calls.iter().eq(calls));
    assert_eq!(
        observed.parties.unwrap().iter().next().unwrap().digits.0,
        b"sample"
    );
    let reply = voice::Calls {
        calls: Some(data.calls),
        parties: data.parties,
        ..Default::default()
    };
    let n = voice::GetCalls
        .success(&mut b, Header::request(1, 0x2f), reply)
        .unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.bytes(16).unwrap(), &[1, 7, 2, 2, 2, 4, 0, 0]);
    assert!(msg.get(1).unwrap().is_none());
}
#[test]
fn outgoing_number_and_dtmf_widths() {
    let mut b = [0; 55];
    let n = voice::Dial
        .write(
            &mut b,
            12,
            voice::Number {
                digits: b"abc",
                ..Default::default()
            },
        )
        .unwrap();
    assert_eq!(&b[7..n], b"\x01\x03\x00abc");
    let input = voice::Burst {
        sequence: voice::Digits {
            id: 2,
            digits: Octets(b"AB*"),
        },
    };
    let n = voice::SendBurst.write(&mut b, 12, input).unwrap();
    assert_eq!(&b[7..n], b"\x01\x05\x00\x02\x03AB*");
    b[11] = 4;
    assert!(
        voice::SendBurst
            .request(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}
#[test]
fn ussd_payload_and_unicode_code_units() {
    let payload = voice::Payload {
        encoding: 1,
        data: Octets(b"test"),
    };
    let data = voice::UssdPrompt {
        action: 2,
        payload: Some(payload),
        unicode: Some(Sequence::new(&[0x03a3, 0x03c2])),
    };
    let mut b = [0; 64];
    let n = voice::Prompt.write(&mut b, 2, data).unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.bytes(17).unwrap(), &[2, 0xa3, 3, 0xc2, 3]);
    let prompt = voice::Prompt.read(msg).unwrap();
    assert_eq!(prompt.action, voice::ACTION_REQUIRED);
    assert!(prompt.unicode.unwrap().iter().eq([0x03a3, 0x03c2]));
    assert_eq!(prompt.payload.unwrap().data.0, b"test");
}
#[test]
fn supplementary_service_and_call_waiting() {
    let change = voice::Change {
        action: 2,
        reason: 1,
    };
    let mut b = [0; 48];
    let n = voice::SetService
        .write(&mut b, 5, voice::ServiceRequest::new(change))
        .unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.bytes(1).unwrap(), &[2, 1]);
    let n = voice::GetWaiting
        .success(
            &mut b,
            Header::request(5, 0x34),
            voice::Waiting {
                classes: Some(0x82),
            },
        )
        .unwrap();
    let response = voice::GetWaiting
        .reply(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert!(matches!(response,Reply::Success(v) if v.classes==Some(0x82)));
}
#[test]
fn raw_submission_and_refusal_causes() {
    let mut b = [0; 80];
    let data = wms::Send {
        pdu: message(),
        dedicated: None,
        follow: None,
        timer: None,
        ims: Some(true),
    };
    let n = wms::Submit.write(&mut b, 0x2222, data).unwrap();
    assert_eq!(&b[7..n], &[1, 6, 0, 6, 3, 0, 0x55, 0x81, 0x20, 19, 1, 0, 1]);
    let header = Message::parse(&b[..n]).unwrap().header;
    let mut builder = Builder::new(&mut b, header.response()).unwrap();
    builder.status(Status::failure(54)).unwrap();
    builder.bytes(18, &[1, 2, 3]).unwrap();
    let n = builder.finish().unwrap();
    let result = wms::Submit.reply(Message::parse(&b[..n]).unwrap()).unwrap();
    let Reply::Rejected(failure) = result else {
        panic!()
    };
    assert_eq!(
        failure.detail::<wms::Failure>().unwrap().gsm,
        Some(wms::Cause {
            relay: 0x0201,
            transport: 3
        })
    );
}
#[test]
fn incoming_delivery_transaction_and_ack() {
    let mut b = [0; 80];
    let transfer = wms::Transfer {
        ack: wms::ACK,
        transaction: 0xa0b0_c0d0,
        pdu: message(),
    };
    let data = wms::Delivery {
        transfer: Some(transfer),
        mode: Some(1),
        ims: Some(false),
        ..Default::default()
    };
    let n = wms::Incoming.write(&mut b, 9, data).unwrap();
    let incoming = wms::Incoming
        .read(Message::parse(&b[..n]).unwrap())
        .unwrap();
    let observed = incoming.transfer.unwrap();
    assert_eq!(observed.pdu.data.0, message().data.0);
    let ack = wms::Ack {
        receipt: wms::Receipt {
            transaction: observed.transaction,
            protocol: 1,
            success: true,
        },
        cdma: None,
        gsm: None,
        ims: incoming.ims,
    };
    let n = wms::Acknowledge.write(&mut b, 7, ack).unwrap();
    assert_eq!(
        Message::parse(&b[..n]).unwrap().bytes(1).unwrap(),
        &[0xd0, 0xc0, 0xb0, 0xa0, 1, 1]
    );
}
#[test]
fn stored_pdu_and_tag() {
    let mut b = [0; 60];
    let data = wms::Tagged {
        tag: 2,
        pdu: message(),
    };
    let n = wms::ReadRaw
        .success(
            &mut b,
            Header::request(4, 0x22),
            wms::Content { message: data },
        )
        .unwrap();
    let Reply::Success(v) = wms::ReadRaw
        .reply(Message::parse(&b[..n]).unwrap())
        .unwrap()
    else {
        panic!()
    };
    assert_eq!(v.message.tag, 2);
    assert_eq!(v.message.pdu.data.0, message().data.0);
    let change = wms::Change {
        location: wms::Location {
            storage: 1,
            index: 7,
        },
        tag: 3,
    };
    let n = wms::SetTag
        .write(
            &mut b,
            3,
            wms::Tag {
                change,
                mode: Some(1),
            },
        )
        .unwrap();
    assert_eq!(
        Message::parse(&b[..n]).unwrap().bytes(1).unwrap(),
        &[1, 7, 0, 0, 0, 3]
    );
}
#[test]
fn stored_message_list_uses_four_byte_count() {
    let entries = [
        wms::Entry {
            index: 0x1234,
            tag: 3,
        },
        wms::Entry { index: 4, tag: 1 },
    ];
    let list = wms::List {
        entries: wms::Entries(Sequence::new(&entries)),
    };
    let mut b = [0; 64];
    let n = wms::ListMessages
        .success(&mut b, Header::request(1, 0x31), list)
        .unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(
        msg.bytes(1).unwrap(),
        &[2, 0, 0, 0, 0x34, 0x12, 0, 0, 3, 4, 0, 0, 0, 1]
    );
    let Reply::Success(v) = wms::ListMessages.reply(msg).unwrap() else {
        panic!()
    };
    assert!(v.entries.0.iter().eq(entries));
    b[17..21].fill(0xff);
    assert!(
        wms::ListMessages
            .reply(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}
#[test]
fn routing_and_cell_broadcast() {
    let routes = [wms::Route {
        kind: 0,
        class: 1,
        storage: 0xff,
        action: 2,
    }];
    let value = wms::Routes {
        routes: Wide(Sequence::new(&routes)),
        reports: Some(1),
    };
    let mut b = [0; 64];
    let n = wms::SetRoutes.write(&mut b, 0xabcd, value).unwrap();
    let v = wms::SetRoutes
        .request(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert!(v.routes.0.iter().eq(routes));
    let channels = [wms::Range {
        first: 3,
        last: 5,
        selected: true,
    }];
    let data = wms::Current {
        cdma: None,
        state: Some(wms::BroadcastState {
            enabled: true,
            channels: Wide(Sequence::new(&channels)),
        }),
    };
    let n = wms::GetChannels
        .success(&mut b, Header::request(7, 0x3e), data)
        .unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.bytes(16).unwrap(), &[1, 1, 0, 3, 0, 5, 0, 1]);
    let Reply::Success(result) = wms::GetChannels.reply(msg).unwrap() else {
        panic!()
    };
    assert!(result.state.unwrap().channels.0.iter().eq(channels));
}
proptest! {
    #[test]
    fn dial_reference(tx in any::<u16>(),id in any::<u8>()){
        let mut b=[0;18];
        let n=voice::Dial.success(&mut b,Header::request(tx,0x20),voice::Selected{id:Some(id)}).unwrap();
        let msg=Message::parse(&b[..n]).unwrap();
        let result=voice::Dial.reply(msg).unwrap();
        prop_assert_eq!(msg.header.transaction,tx);
        prop_assert!(matches!(result,Reply::Success(v) if v.id==Some(id)));
    }
    #[test]
    fn arbitrary_delivery_payload(raw in proptest::collection::vec(any::<u8>(),0..550)){
        let mut b=[0;600];
        let pdu=wms::Pdu{format:0,data:Octets(&raw)};
        let data=wms::Save{message:wms::Stored{storage:1,pdu}};
        let n=wms::Write.write(&mut b,1,data).unwrap();
        let got=wms::Write.request(Message::parse(&b[..n]).unwrap()).unwrap();
        prop_assert_eq!(got.message.pdu.data.0,raw.as_slice());
    }
}
