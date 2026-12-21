//! Extended telephony layouts checked against independently assembled field bytes.
use proptest::prelude::*;
use qmi::{
    Builder, Header, Message, Status,
    packed::{self, Sequence},
    pbm::{self, records as book},
    pdc,
    radio::{Method, Notice, Octets, Reply, Wide},
    uim::{self, channel, extended as sim},
    voice::{self, extended as v},
    wms::{self, extended as sms},
};

#[test]
fn long_apdu_refusal_retains_reassembly_key() {
    let mut b = [0; 64];
    let mut w = Builder::new(&mut b, Header::request(19, 0x3b).response()).unwrap();
    w.status(Status::failure(5)).unwrap();
    w.bytes(0x11, &[0, 8, 4, 3, 2, 1]).unwrap();
    let n = w.finish().unwrap();
    let Reply::Rejected(err) = uim::SendApdu
        .reply(Message::parse(&b[..n]).unwrap())
        .unwrap()
    else {
        panic!()
    };
    let response = err.detail::<channel::Response>().unwrap();
    assert!(response.split().is_none());
    assert_eq!(
        response.long,
        Some(channel::Pending {
            size: 2048,
            token: 0x0102_0304
        })
    );
    let part = sim::Part {
        token: 0x0102_0304,
        size: 2048,
        offset: 2046,
        data: Octets(&[0x90, 0]),
    };
    let n = sim::ApduPart.write(&mut b, 0, sim::Chunk { part }).unwrap();
    assert_eq!(
        &b[7..n],
        &[1, 12, 0, 4, 3, 2, 1, 0, 8, 254, 7, 2, 0, 0x90, 0]
    );
    let chunk = sim::ApduPart
        .read(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert_eq!(chunk.part.range(), Some(2046..2048));
    b[n - 4] = 3;
    assert!(
        sim::ApduPart
            .read(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}

#[test]
fn deferred_file_and_pin_events_are_distinct() {
    let mut b = [0; 80];
    let mut w = Builder::new(&mut b, Header::indication(0x21)).unwrap();
    w.u32(1, 9).unwrap();
    w.bytes(0x10, &[0x90, 0]).unwrap();
    w.bytes(0x11, &[2, 0, 1, 2]).unwrap();
    w.bytes(0x12, &[2, 0, 3, 4, 5, 6]).unwrap();
    let n = w.finish().unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    let records = sim::RecordRead.read(msg).unwrap();
    assert!(sim::FileRead.read(msg).is_err());
    assert_eq!(records.status.unwrap().value(), 0x9000);
    assert_eq!(records.first.unwrap().0, &[1, 2]);
    assert!(
        records
            .additional
            .unwrap()
            .records()
            .unwrap()
            .eq([[3, 4], [5, 6]])
    );
    let result = sim::Pin {
        token: 9,
        remaining: None,
        status: records.status,
    };
    let n = sim::ProtectionSet.write(&mut b, 0, result).unwrap();
    assert_eq!(&b[7..n], &[1, 4, 0, 9, 0, 0, 0, 0x12, 2, 0, 0x90, 0]);
    assert!(
        sim::PinChanged
            .read(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}

#[test]
fn card_authentication_uses_u16_length_and_opaque_session() {
    let mut b = [0; 322];
    let bytes = [0x42; 256];
    let arg = sim::Authentication {
        session: uim::Session {
            kind: 0,
            aid: Octets(&[2, 3]),
        },
        data: sim::Challenge {
            context: 3,
            data: Octets(&bytes),
        },
        token: Some(9),
    };
    let n = sim::Authenticate.write(&mut b, 4, arg).unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(1).unwrap(), &[0, 2, 2, 3]);
    assert_eq!(&m.bytes(2).unwrap()[..3], &[3, 0, 1]);
    let got = sim::Authenticate.request(m).unwrap();
    assert_eq!(got.data.data.0, &bytes);
    assert_eq!(got.token, Some(9));
}

#[test]
fn configuration_metadata_prefixes_and_deferred_limits() {
    let mut b = [0; 96];
    let mut w = Builder::new(&mut b, Header::indication(0x2a)).unwrap();
    w.u16(1, 0).unwrap();
    w.u32(0x10, 70).unwrap();
    w.bytes(0x13, b"\x03foo").unwrap();
    let n = w.finish().unwrap();
    let data = pdc::DefaultInfo
        .read(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert_eq!(data.description.unwrap().0, b"foo");
    let capacity = pdc::Capacity {
        result: 0,
        token: data.token,
        max: Some(1 << 35),
        current: Some(1 << 33),
    };
    let n = pdc::Storage.write(&mut b, 0, capacity).unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(0x11).unwrap(), &[0, 0, 0, 0, 8, 0, 0, 0]);
    assert_eq!(pdc::Storage.read(m).unwrap().current, Some(1 << 33));
}

#[test]
fn inventory_tags_move_between_query_and_indication() {
    let mut b = [0; 120];
    let calls = [voice::Call {
        id: 8,
        state: voice::state::ENDED,
        kind: v::VOIP,
        direction: 1,
        mode: 4,
        multipart: 0,
        line: 0,
    }];
    let reasons = [v::EndReason {
        id: 8,
        cause: 0x123,
    }];
    let audio = [v::Media {
        id: 8,
        mask: v::TX | v::RX,
    }];
    let uris = [v::Uri {
        id: 8,
        uri: Octets(b"sample"),
    }];
    let status = voice::Update {
        reasons: Some(Sequence::new(&reasons)),
        uris: Some(Sequence::new(&uris)),
        audio: Some(Sequence::new(&audio)),
        ..voice::Update::new(Sequence::new(&calls))
    };
    let n = voice::CallsChanged.write(&mut b, 0, status).unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.bytes(0x14).unwrap(), &[1, 8, 0x23, 1]);
    assert_eq!(msg.bytes(0x1b).unwrap(), &[1, 8, 3, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(msg.bytes(0x1e).unwrap(), b"\x01\x08\x06sample");
    let got = voice::CallsChanged.read(msg).unwrap();
    assert!(got.reasons.unwrap().iter().eq(reasons));
    let q = voice::Calls {
        calls: Some(status.calls),
        reasons: status.reasons,
        audio: status.audio,
        uris: status.uris,
        ..Default::default()
    };
    let n = voice::GetCalls
        .success(&mut b, Header::request(1, 0x2f), q)
        .unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.bytes(0x18).unwrap(), &[1, 8, 0x23, 1]);
    assert_eq!(msg.bytes(0x1f).unwrap(), &[1, 8, 3, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(msg.bytes(0x22).unwrap(), b"\x01\x08\x06sample");
}

#[test]
fn ip_call_sip_controls_and_speech_codec() {
    let mut b = [0; 92];
    let target = voice::Number {
        digits: b"sample",
        kind: Some(v::VOIP),
        audio: Some(v::TX | v::RX),
        ..Default::default()
    };
    let n = voice::Dial.write(&mut b, 2, target).unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(1).unwrap(), b"sample");
    assert_eq!(m.bytes(0x18).unwrap(), &3u64.to_le_bytes());
    let ip = v::Management {
        action: 1,
        id: Some(3),
        video: Some(v::RX),
        uri: Some(b"sip:mock"),
        ..Default::default()
    };
    let n = v::ManageIp.write(&mut b, 8, ip).unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(0x13).unwrap(), &2u64.to_le_bytes());
    assert_eq!(m.bytes(0x14).unwrap(), b"sip:mock");
    let codec = v::Codec {
        network: Some(4),
        codec: Some(7),
        id: Some(3),
        rate: Some(16_000),
    };
    let n = v::Speech.write(&mut b, 0, codec).unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(0x12).unwrap(), &[128, 62, 0, 0]);
    assert_eq!(v::Speech.read(m).unwrap(), codec);
}

#[test]
fn forwarding_rule_and_tone_event() {
    let mut b = [0; 96];
    let rules = [v::Rule {
        active: true,
        classes: 1,
        number: Octets(b"test"),
        timeout: 8,
    }];
    let n = v::GetForwarding
        .success(
            &mut b,
            Header::request(4, 0x38),
            v::Forwarding {
                rules: Some(Sequence::new(&rules)),
                ..Default::default()
            },
        )
        .unwrap();
    assert_eq!(
        Message::parse(&b[..n]).unwrap().bytes(16).unwrap(),
        b"\x01\x01\x01\x04test\x08"
    );
    let tone = v::Tones {
        event: v::Signal {
            id: 2,
            kind: 4,
            digits: Octets(b"#"),
        },
        timing: Some(v::Timing {
            width: 1,
            interval: 2,
        }),
    };
    let n = v::Dtmf.write(&mut b, 0, tone).unwrap();
    assert_eq!(&b[7..n], b"\x01\x04\x00\x02\x04\x01#\x10\x02\x00\x01\x02");
}

#[test]
fn sms_delivery_token_and_error_cause() {
    let mut b = [0; 80];
    let value = sms::Outcome {
        result: 1,
        token: Some(0x0099_9988),
        gsm: Some(wms::Cause {
            relay: 0x120,
            transport: 8,
        }),
        alpha: Some(Octets(&[42])),
        ..Default::default()
    };
    let n = sms::Submitted.write(&mut b, 3, value).unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(0x13).unwrap(), &[0x20, 1, 8]);
    assert_eq!(m.bytes(0x16).unwrap(), &[1, 42]);
    assert_eq!(m.bytes(0x17).unwrap(), &[0x88, 0x99, 0x99, 0]);
    assert_eq!(sms::Submitted.read(m).unwrap().gsm, value.gsm);
    assert!(sms::StoredSent.read(m).is_err());
}

#[test]
fn center_address_and_storage_queries() {
    let mut b = [0; 60];
    let n = sms::SetCenter
        .write(
            &mut b,
            1,
            sms::ChangeCenter {
                digits: b"test",
                kind: Some(b"123"),
            },
        )
        .unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(1).unwrap(), b"test");
    let n = sms::GetCenter
        .success(
            &mut b,
            Header::request(2, 0x34),
            wms::Center {
                address: wms::Address {
                    digits: Octets(b"test"),
                    kind: *b"123",
                },
            },
        )
        .unwrap();
    assert_eq!(
        Message::parse(&b[..n]).unwrap().bytes(1).unwrap(),
        b"123\x04test"
    );
    let n = sms::GetCapacity
        .success(
            &mut b,
            Header::request(3, 0x36),
            sms::Capacity {
                max: 300,
                free: Some(200),
            },
        )
        .unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(1).unwrap(), &[44, 1, 0, 0]);
    assert_eq!(m.bytes(16).unwrap(), &[200, 0, 0, 0]);
}

#[test]
fn radio_service_state_and_broadcast_categories() {
    let mut b = [0; 70];
    let input = wms::Registration {
        layer: Some(true),
        ready: Some(true),
        channels: Some(false),
        ..Default::default()
    };
    let n = wms::Register.write(&mut b, 1, input).unwrap();
    assert_eq!(&b[7..n], &[16, 1, 0, 1, 19, 1, 0, 1, 20, 1, 0, 0]);
    let categories = [sms::Category {
        category: 6,
        language: 2,
        selected: true,
    }];
    let carrier = sms::Broadcast {
        mode: 0,
        state: None,
        cdma: Some(sms::CdmaState {
            enabled: true,
            categories: Wide(Sequence::new(&categories)),
        }),
    };
    let n = sms::ChannelsChanged.write(&mut b, 0, carrier).unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(17).unwrap(), &[1, 1, 0, 6, 0, 2, 0, 1]);
    assert!(
        sms::ChannelsChanged
            .read(m)
            .unwrap()
            .cdma
            .unwrap()
            .categories
            .0
            .iter()
            .eq(categories)
    );
}

#[test]
fn pbm_record_sequence_and_byte_counted_names() {
    let mut b = [0; 90];
    let phonebook = pbm::Phonebook {
        session: 1,
        kind: 2,
    };
    let key = book::Span {
        phonebook,
        first: 2,
        last: 0x105,
    };
    let n = book::Read
        .write(&mut b, 4, book::Range { span: key })
        .unwrap();
    assert_eq!(&b[7..n], &[1, 7, 0, 1, 2, 0, 2, 0, 5, 1]);
    let mut w = Builder::new(&mut b, Header::indication(4)).unwrap();
    w.bytes(
        1,
        &[2, 0, 1, 2, 0, 1, 4, 0, 1, 1, 2, 65, 66, 4, 65, 0, 66, 3],
    )
    .unwrap();
    w.bytes(0x11, &[1, 4, 0, 1, 2, 1, 1, 65, 7]).unwrap();
    let n = w.finish().unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    let records = book::Records.read(m).unwrap();
    let row = records.batch.records.iter().next().unwrap();
    assert_eq!(records.batch.phonebook, phonebook);
    assert_eq!(row.number.digits.0, b"AB");
    assert!(row.name.units().eq([65, 0x342]));
    let extra = records.numbers.unwrap().iter().next().unwrap();
    assert_eq!(extra.entries.iter().next().unwrap().tag, 7);
    b[23] = 3;
    assert!(
        book::Records
            .read(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}

#[test]
fn pbm_group_edit_and_session_event() {
    let mut b = [0; 72];
    let edit = book::Edit {
        session: 2,
        operation: 1,
        label: book::Label {
            id: 3,
            name: book::Name::new(b"A\0").unwrap(),
        },
    };
    let n = book::SetGroup
        .write(&mut b, 44, book::ChangeGroup { edit })
        .unwrap();
    assert_eq!(&b[7..n], &[1, 6, 0, 2, 1, 3, 2, 65, 0]);
    let sessions = [pbm::Phonebook {
        session: 2,
        kind: 0x104,
    }];
    let n = book::AllReady
        .write(
            &mut b,
            0,
            book::Available {
                sessions: Sequence::new(&sessions),
            },
        )
        .unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(1).unwrap(), &[1, 2, 4, 1]);
    assert!(book::AllReady.read(m).unwrap().sessions.iter().eq(sessions));
}

proptest! {
#[test]
fn apdu_part_extent(size in any::<u16>(),offset in any::<u16>(),n in 0..512usize){
let data=[0u8;512];
let part=sim::Part{size,token:2,offset,data:Octets(&data[..n])};
let end=usize::from(offset)+n;
prop_assert_eq!(part.range().is_some(),n!=0 && end<=usize::from(size));
}
#[test]
fn arbitrary_record_name(bytes in proptest::collection::vec(any::<u8>(),0..280)){
let valid=bytes.len()<256 && bytes.len().is_multiple_of(2);
let mut field=Vec::from([bytes.len() as u8]);
field.extend_from_slice(&bytes);
let got=packed::read::<book::Name<'_>>(&field,1);
prop_assert_eq!(got.is_ok(),valid);
if let Ok(name)=got{
prop_assert_eq!(name.units().count()*2, bytes.len());
prop_assert_eq!(name.bytes(),bytes.as_slice());
}
}
#[test]
fn repeated_record_boundaries(width in any::<u16>(),n in 0..180usize){
let bytes=[0;180];
let opt=sim::Records{width,data:&bytes[..n]}.records();
prop_assert_eq!(opt.is_some(),width!=0 && n.is_multiple_of(usize::from(width)));
}
}
