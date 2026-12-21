//! Modem operating modes, UIM command layout and card inventory bounds.
use proptest::prelude::*;
use qmi::{
    Builder, Header, Message, ServiceError, Status,
    dms::modem,
    packed::Sequence,
    radio::{Method, Notice, Octets, Reply, Wide},
    uim::{self, card, channel, file, pin},
};
const SESSION: uim::Session<'static> = uim::Session {
    kind: 0,
    aid: Octets(&[]),
};
const PIN: card::Pin = card::Pin {
    state: 2,
    attempts: 3,
    unblock: 7,
};
fn app(aid: &[u8]) -> card::App<'_> {
    card::App {
        kind: 2,
        state: 7,
        personalization: 0,
        feature: 0,
        verify: 0,
        unblock: 0,
        aid: Octets(aid),
        universal: false,
        pin1: PIN,
        pin2: PIN,
    }
}
#[test]
fn operating_mode_vector() {
    let mut b = [0; 64];
    let n = modem::SetMode
        .write(
            &mut b,
            3,
            modem::Mode {
                mode: modem::LOW_POWER,
            },
        )
        .unwrap();
    assert_eq!(&b[..n], &[0, 3, 0, 0x2e, 0, 4, 0, 1, 1, 0, 1]);
    let n = modem::Changed
        .write(
            &mut b,
            11,
            modem::Report {
                mode: Some(0),
                power: Some(modem::Power {
                    flags: 3,
                    level: 82,
                }),
                ..Default::default()
            },
        )
        .unwrap();
    let r = modem::Changed
        .read(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert_eq!(r.mode, Some(modem::ONLINE));
    assert_eq!(r.power.unwrap().level, 82);
}
#[test]
fn six_byte_count_and_wide_bands() {
    let mut b = [0; 90];
    let time = modem::DeviceTime {
        ticks: [1, 2, 3, 4, 5, 6],
        source: 1,
    };
    let n = modem::GetTime
        .success(
            &mut b,
            Header::request(1, 0x2f),
            modem::Time {
                device: time,
                system: Some(42),
                user: None,
            },
        )
        .unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(1), Ok(&[1, 2, 3, 4, 5, 6, 1, 0][..]));
    let Reply::Success(v) = modem::GetTime.reply(m).unwrap() else {
        panic!()
    };
    assert_eq!(v.device.count(), 0x0605_0403_0201);
    let bands = modem::Bands {
        legacy: 1,
        lte: Some(3),
        extended: None,
        nr: Some(Wide(Sequence::new(&[77, 78, 257]))),
    };
    let n = modem::GetBands
        .success(&mut b, Header::request(2, 0x45), bands)
        .unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(m.bytes(0x13), Ok(&[3, 0, 77, 0, 78, 0, 1, 1][..]));
    let Reply::Success(v) = modem::GetBands.reply(m).unwrap() else {
        panic!()
    };
    assert!(v.nr.unwrap().0.iter().eq([77, 78, 257]));
}
#[test]
fn nested_inventory_and_provisioning() {
    let first = [app(&[1])];
    let second = [app(&[2]), app(&[3, 4])];
    let cards = [
        card::Card {
            state: 1,
            pin: PIN,
            error: 0,
            apps: Sequence::new(&first),
        },
        card::Card {
            state: 1,
            pin: PIN,
            error: 0,
            apps: Sequence::new(&second),
        },
    ];
    let inventory = card::Inventory {
        primary: 0,
        primary_1x: card::INVALID,
        secondary: 0x0101,
        secondary_1x: card::INVALID,
        cards: Sequence::new(&cards),
    };
    let mut b = [0; 160];
    let n = uim::CardChanged
        .write(
            &mut b,
            2,
            card::Status {
                inventory: Some(inventory),
            },
        )
        .unwrap();
    let info = uim::CardChanged
        .read(Message::parse(&b[..n]).unwrap())
        .unwrap()
        .inventory
        .unwrap();
    assert_eq!(info.cards.len(), 2);
    assert_eq!(info.application(info.primary).unwrap().aid.0, &[1]);
    assert_eq!(info.application(info.secondary).unwrap().aid.0, &[3, 4]);
    assert!(info.application(info.secondary_1x).is_none());
    assert!(info.application(0x0200).is_none());
    assert_eq!(info.application(0x0101).unwrap().pin2, PIN);
    b[18] = 3;
    assert!(
        uim::CardChanged
            .read(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}
#[test]
fn physical_mapping_and_identifiers() {
    let slots = [card::Physical {
        card: 1,
        state: 1,
        logical: 2,
        iccid: Octets(&[0x98, 0x76]),
    }];
    let info = [card::Info {
        protocol: 2,
        applications: 3,
        atr: Octets(&[0x3b, 0]),
        euicc: true,
    }];
    let ids = [Octets(&[1, 2, 3])];
    let message = card::Slots {
        slots: Some(Sequence::new(&slots)),
        info: Some(Sequence::new(&info)),
        eids: Some(Sequence::new(&ids)),
    };
    let mut b = [0; 100];
    let n = uim::SlotChanged.write(&mut b, 8, message).unwrap();
    let v = uim::SlotChanged
        .read(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert_eq!(v.slots.unwrap().iter().next().unwrap().logical, 2);
    assert!(v.info.unwrap().iter().next().unwrap().euicc);
    assert!(v.eids.unwrap().iter().eq(ids));
}
#[test]
fn transparent_read_wire_order() {
    let mut path = [0; 4];
    let file = file::File::new(0x6f42, &[0x3f00, 0x7f20], &mut path).unwrap();
    let args = file::Read {
        session: SESSION,
        file,
        extent: file::Extent {
            offset: 3,
            length: 5,
        },
        token: None,
        encrypt: None,
    };
    let mut b = [0; 64];
    let n = uim::ReadFile.write(&mut b, 2, args).unwrap();
    assert_eq!(
        &b[7..n],
        &[
            1, 2, 0, 0, 0, 2, 7, 0, 0x42, 0x6f, 4, 0, 0x3f, 0x20, 0x7f, 3, 4, 0, 3, 0, 5, 0
        ]
    );
    let input = uim::ReadFile
        .request(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert!(input.file.directories().unwrap().eq([0x3f00, 0x7f20]));
    assert_eq!(input.extent, args.extent);
    let odd = file::File {
        id: 4,
        path: Octets(&[1]),
    };
    assert!(odd.directories().is_none());
    assert!(file::File::new(4, &[1; 128], &mut [0; 256]).is_none());
}
#[test]
fn update_payload_has_nested_little_endian_length() {
    let mut b = [0; 400];
    let body = [0x55; 260];
    let input = file::Write {
        session: SESSION,
        file: file::File {
            id: 5,
            path: Octets(&[]),
        },
        data: file::Data {
            offset: 10,
            bytes: Octets(&body),
        },
        token: None,
    };
    let n = uim::WriteRecord.write(&mut b, 3, input).unwrap();
    let m = Message::parse(&b[..n]).unwrap();
    assert_eq!(&m.bytes(3).unwrap()[..4], &[10, 0, 4, 1]);
    assert_eq!(uim::WriteRecord.request(m).unwrap().data.bytes.0, body);
    assert!(uim::WriteFile.request(m).is_err());
}
#[test]
fn submitted_code_and_rejection_detail() {
    let input = pin::Verify {
        session: SESSION,
        code: pin::Code {
            id: 1,
            value: Octets(b"test"),
        },
        token: None,
    };
    let mut b = [0; 40];
    let n = uim::VerifyPin.write(&mut b, 0x3333, input).unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.bytes(2).unwrap(), b"\x01\x04test");
    let header = msg.header;
    let mut w = Builder::new(&mut b, header.response()).unwrap();
    w.status(Status::failure(12)).unwrap();
    w.bytes(16, &[2, 7]).unwrap();
    let n = w.finish().unwrap();
    let Reply::Rejected(failure) = uim::VerifyPin
        .reply(Message::parse(&b[..n]).unwrap())
        .unwrap()
    else {
        panic!()
    };
    let response = failure.detail::<pin::Result>().unwrap();
    assert_eq!(
        response.remaining.unwrap(),
        pin::Remaining {
            verify: 2,
            unblock: 7
        }
    );
}
#[test]
fn response_apdu_status_and_truncation() {
    let v = channel::Response {
        data: Some(Octets(&[1, 2, 3, 0x90, 0])),
        long: None,
    };
    let mut b = [0; 32];
    let n = uim::SendApdu
        .success(&mut b, Header::request(1, 0x3b), v)
        .unwrap();
    let Reply::Success(r) = uim::SendApdu
        .reply(Message::parse(&b[..n]).unwrap())
        .unwrap()
    else {
        panic!()
    };
    let (data, status) = r.split().unwrap();
    assert_eq!(data, &[1, 2, 3]);
    assert_eq!(status.value(), 0x9000);
    assert!(
        channel::Response {
            data: Some(Octets(&[0x90])),
            long: None,
        }
        .split()
        .is_none()
    );
    b[n - 7] = 4;
    assert!(
        uim::SendApdu
            .reply(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}
#[test]
fn refresh_registration_checks_vote() {
    let files = [file::File {
        id: 9,
        path: Octets(&[0, 0x3f]),
    }];
    let input = file::Watch {
        session: SESSION,
        selection: file::Selection {
            enabled: true,
            vote: false,
            files: Wide(Sequence::new(&files)),
        },
    };
    let mut b = [0; 64];
    let n = uim::WatchRefresh.write(&mut b, 1, input).unwrap();
    let args = uim::WatchRefresh
        .request(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert!(args.selection.files.0.iter().eq(files));
    b[16] = 2;
    assert!(matches!(
        uim::WatchRefresh.request(Message::parse(&b[..n]).unwrap()),
        Err(ServiceError::Value(2))
    ));
}
proptest! {
    #[test]
    fn directory_encoding(dirs in proptest::collection::vec(any::<u16>(),0..132)){
        let mut buf=[0;260];
        let v=file::File::new(5,&dirs,&mut buf);
        prop_assert_eq!(v.is_some(),dirs.len()<=127);
        if let Some(v)=v{prop_assert!(v.directories().unwrap().eq(dirs.iter().copied()));}
    }
    #[test]
    fn slot_switch(logical in 1..=5u8, physical in 1..=5u32){
        let mut b=[0;18];
        let input=uim::Switch{logical,physical};
        let n=uim::SwitchSlot.write(&mut b,1,input).unwrap();
        prop_assert_eq!(n,b.len());
        prop_assert_eq!(uim::SwitchSlot.request(Message::parse(&b).unwrap()).unwrap(),input);
    }
}
