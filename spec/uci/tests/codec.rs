//! Four-byte wire packets through complete replies and notifications.
use proptest::prelude::*;
use uci::{
    Assembler, Command, Error, Frame, Frames, Id, Kind, Message, Notice, Peer, Reply, Response,
    Tlv,
    command::Scope,
    data::Data,
    response::{DeviceInfo, Power, Tlvs},
};

fn message(raw: &[u8]) -> Message<'_> {
    let f = Frame::parse(raw).unwrap();
    assert!(!f.more);
    Message {
        id: f.id,
        payload: f.payload,
    }
}
fn reply<'a>(cmd: Command<'_>, raw: &'a [u8]) -> Reply<'a> {
    Response::parse(message(raw), cmd.id())
        .unwrap()
        .success()
        .unwrap()
}

#[test]
fn headers_and_aggregate_validation() {
    let packet = [0x21, 0, 0, 5, 7, 0, 0, 0, 1];
    let mut dst = [0; 20];
    assert_eq!(
        Command::Init {
            id: 7,
            session_type: 1
        }
        .encode(&mut dst),
        Ok(9)
    );
    assert_eq!(dst[..9], packet);
    for n in 0..packet.len() {
        assert!(Frame::parse(&packet[..n]).is_err());
    }
    for b in [
        [0x20, 64, 0, 0],
        [0x20, 0, 1, 0],
        [0x01, 1, 0, 0],
        [0x30, 0, 0, 0],
    ] {
        assert!(Frame::parse(&b).is_err());
    }
    assert_eq!(Command::DeviceInfo.encode(&mut dst[9..]), Ok(4));
    let ids: Vec<_> = Frames::new(&dst[..13]).unwrap().map(|f| f.id).collect();
    assert_eq!(ids, [Id::command(1, 0), Id::command(0, 2)]);
    assert!(Frames::new(&dst[..12]).is_err());
    assert!(Frame::parse(&dst[..13]).is_err());
    assert!(Frames::new(&[]).is_err());
    let vendor = [0xa4, 0xed, 1, 0, 77];
    let packet = message(&vendor);
    assert_eq!(packet.id.kind, Kind::Extended(5));
    packet.encode(&mut dst).unwrap();
    assert_eq!(dst[..5], vendor);
}

#[test]
fn fragmented_set_and_mismatch_recovery() {
    let p = Tlv {
        id: 4,
        value: &[3; 255],
    };
    let cmd = Command::Set(Scope::Session(0x120), &[p]);
    let mut dst = [0x55; 300];
    assert_eq!(cmd.encode(&mut dst), Err(Error::Length));
    assert_eq!(dst, [0x55; 300]);
    let m = cmd.message(&mut dst).unwrap();
    assert_eq!(&m.payload[..7], &[0x20, 1, 0, 0, 1, 4, 255]);
    let mut parts = m.fragments(500).unwrap();
    assert_eq!(parts.len(), 2);
    let first = parts.next().unwrap();
    let last = parts.next().unwrap();
    assert!(first.more && !last.more);
    assert_eq!(first.payload.len(), 255);
    let mut rx = [0; 262];
    let mut a = Assembler::new(&mut rx);
    assert_eq!(a.push(first), Ok(None));
    let other = Frame {
        id: Id::command(1, 7),
        ..last
    };
    assert_eq!(a.push(other), Err(Error::Mismatch));
    assert_eq!(a.push(first), Err(Error::Short));
    assert_eq!(a.pending(), Some((cmd.id(), 255)));
    assert_eq!(a.push(last), Ok(Some(m)));
    assert!(a.pending().is_none());
}
#[test]
fn device_core_and_power() {
    assert_eq!(
        reply(
            Command::DeviceInfo,
            &[0x40, 2, 0, 12, 0, 1, 2, 3, 4, 5, 6, 7, 8, 2, 0xca, 0xfe]
        ),
        Reply::Device(DeviceInfo {
            uci: 0x201,
            mac: 0x403,
            phy: 0x605,
            test: 0x807,
            vendor: &[0xca, 0xfe]
        })
    );
    let Reply::Values(mut list) = reply(
        Command::Capabilities,
        &[0x40, 3, 0, 9, 0, 2, 4, 2, 8, 9, 10, 1, 3],
    ) else {
        panic!()
    };
    assert_eq!(list.len(), 2);
    assert_eq!(list.next().unwrap().value, [8, 9]);
    assert_eq!(list.next().unwrap().id, 10);
    assert_eq!(
        reply(
            Command::Power,
            &[
                0x4c, 0, 0, 17, 0, 1, 0, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0, 4, 0, 0, 0
            ]
        ),
        Reply::Power(Power {
            idle: 1,
            tx: 2,
            rx: 3,
            wakes: 4
        })
    );
    assert_eq!(
        Notice::parse(message(&[0x60, 1, 0, 1, 2])),
        Ok(Notice::Device(2))
    );
    assert_eq!(
        reply(
            Command::Timestamp,
            &[0x40, 8, 0, 9, 0, 3, 0, 0, 0, 4, 0, 0, 0]
        ),
        Reply::Timestamp(0x4_0000_0003)
    );
}
#[test]
fn session_versions_and_status() {
    let init = Command::Init {
        id: 7,
        session_type: 0,
    };
    assert_eq!(reply(init, &[0x41, 0, 0, 1, 0]), Reply::Session(None));
    assert_eq!(
        reply(init, &[0x41, 0, 0, 5, 0, 1, 0, 2, 3]),
        Reply::Session(Some(0x0302_0001))
    );
    assert_eq!(
        Response::parse(message(&[0x41, 1, 0, 1, 0]), init.id()),
        Err(Error::Mismatch)
    );
    let set = Command::Set(Scope::Device, &[Tlv { id: 1, value: &[1] }]);
    let response = Response::parse(message(&[0x40, 4, 0, 4, 1, 1, 1, 9]), set.id()).unwrap();
    assert_eq!(response.settings(), Ok(&[[1, 9]][..]));
    assert_eq!(response.success(), Err(Error::Status(1)));
    assert_eq!(
        reply(Command::DataSize(7), &[0x41, 11, 0, 7, 7, 0, 0, 0, 0, 0, 2]),
        Reply::DataSize {
            token: 7,
            bytes: 512
        }
    );
    let s = Notice::parse(message(&[0x61, 2, 0, 6, 7, 0, 0, 0, 2, 42])).unwrap();
    assert_eq!(
        s,
        Notice::Session {
            token: 7,
            state: 2,
            reason: 42
        }
    );
}

#[test]
fn commands_and_validation_before_writes() {
    let mut buf = [0; 50];
    let peers = [Peer {
        address: 0x2211,
        subsession: 19,
    }];
    let change = Command::Multicast {
        token: 4,
        remove: false,
        peers: &peers,
    };
    assert_eq!(change.encode(&mut buf), Ok(16));
    assert_eq!(
        buf[..16],
        [0x21, 7, 0, 12, 4, 0, 0, 0, 0, 1, 17, 34, 19, 0, 0, 0]
    );
    let token = 7;
    for cmd in [
        Command::Reset,
        Command::DeviceInfo,
        Command::Capabilities,
        Command::Set(Scope::Device, &[]),
        Command::Get(Scope::Device, &[3, 5]),
        Command::Get(Scope::Session(7), &[5, 4]),
        Command::Deinit(token),
        Command::Count,
        Command::State(token),
        Command::DataSize(token),
        Command::Start(token),
        Command::Stop(token),
        Command::RangingCount(token),
        Command::Country(*b"GB"),
        Command::Power,
        change,
    ] {
        let n = cmd.encode(&mut buf).unwrap();
        let mut storage = [0; 50];
        assert_eq!(message(&buf[..n]), cmd.message(&mut storage).unwrap());
        let before = buf;
        assert_eq!(cmd.encode(&mut buf[..n - 1]), Err(Error::Short));
        assert_eq!(buf, before);
    }
    assert_eq!(
        Command::Get(Scope::Device, &[0; 256]).encode(&mut buf),
        Err(Error::Length)
    );
    assert_eq!(
        Command::Set(
            Scope::Device,
            &[Tlv {
                id: 0,
                value: &[0; 256]
            }]
        )
        .encode(&mut buf),
        Err(Error::Length)
    );
}

#[test]
fn wide_data_and_completion() {
    let data = Data {
        token: 9,
        peer: 0x8081,
        sequence: 0x17f,
        bytes: &[0x52; 260],
    };
    let mut raw = [0; 400];
    let tx = data.send(&mut raw).unwrap();
    let mut encoded = [0; 400];
    let n = tx.encode(&mut encoded).unwrap();
    assert_eq!(n, 280);
    assert_eq!(encoded[..4], [1, 0, 20, 1]);
    encoded.copy_within(8..n, 9);
    encoded[0] = 2;
    encoded[2] = 21;
    encoded[8] = 0;
    assert_eq!(Data::receive(message(&encoded[..=n])), Ok((0, data)));
    let notice = message(&[0x62, 5, 0, 8, 9, 0, 0, 0, 127, 1, 2, 5]);
    assert_eq!(
        Notice::parse(notice),
        Ok(Notice::Transfer {
            token: 9,
            sequence: 383,
            status: 2,
            count: 5
        })
    );
    assert_eq!(
        Notice::parse(message(&[0x62, 4, 0, 5, 9, 0, 0, 0, 1])),
        Ok(Notice::Credit {
            token: 9,
            available: true
        })
    );
}
proptest! {
    #[test]
    fn packet_or_error(raw in prop::collection::vec(any::<u8>(),0..400)){
        if let Ok((f,tail))=Frame::split(&raw){
            let mut buf=[0;400];let n=f.encode(&mut buf).unwrap();
            prop_assert_eq!(&buf[..n],&raw[..n]);
            prop_assert_eq!(n+tail.len(),raw.len());
        }
        if let Ok(values)=Tlvs::parse(&raw){
            prop_assert_eq!(values.len(),values.count());
        }
    }
    #[test]
    fn fragment_roundtrip(raw in prop::collection::vec(any::<u8>(),0..600),limit in 1usize..512,data:bool){
        let id=if data{Id{kind:Kind::Data,group:1,opcode:0}}else{Id::command(15,61)};
        let m=Message{id,payload:&raw};
        let mut storage=[0;600];let mut a=Assembler::new(&mut storage);
        let mut completed=0;
        for part in m.fragments(limit).unwrap(){
            let mut out=[0;640];
            let n=part.encode(&mut out).unwrap();
            if let Some(got)=a.push(Frame::parse(&out[..n]).unwrap()).unwrap(){
                prop_assert_eq!(got,m);
                completed+=1;
            }
        }
        prop_assert_eq!(completed,1);
    }
}
