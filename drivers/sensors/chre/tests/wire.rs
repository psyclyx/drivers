//! Schema interoperability, nested vectors and packed log integrity.
use chre::{
    ACK_BYTES, Binary32, Code, Envelope, Error, Fault, Message, Tag, Unsupported,
    image::{self, Header, Image, Loader},
    logs::{Data, Records},
    wire::{
        App, Change, CloseSocket, Connected, Database, Delivery, Details, Directory, DumpResult,
        Endpoint, EndpointId, EndpointType, Format, HostKind, Hub, HubInfo, LeCoc, Load,
        LoadResult, Logs, Metric, Nanoapp, OpenSession, Reason, Rpc, Sequence, Service,
        SessionClosed, SessionDelivery, SessionMessage, Setting, Socket, SocketResult, Unload,
        UnloadResult, VendorHub,
    },
};
use flatbuffers::{Builder, Field};
use proptest::prelude::*;

#[test]
fn cpp_nanoapp_message() {
    // AOSP C++ CreateNanoappMessage and FinishMessageContainerBuffer.
    let packet = [
        0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x0e, 0x00, 0x07, 0x00, 0x08, 0x00, 0x0c,
        0x00, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x1c, 0x00, 0x00, 0x00, 0x16, 0x00,
        0x16, 0x00, 0x28, 0x00, 0x1c, 0x00, 0x08, 0x00, 0x06, 0x00, 0x0c, 0x00, 0x10, 0x00, 0x14,
        0x00, 0x04, 0x00, 0x05, 0x00, 0x18, 0x00, 0x16, 0x00, 0x00, 0x00, 0x01, 0x01, 0x15, 0x00,
        0x55, 0x66, 0x77, 0x88, 0x1c, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00,
        0x00, 0x15, 0x00, 0x00, 0x00, 0x11, 0xff, 0xee, 0xdd, 0x78, 0x56, 0x34, 0x12, 0x00, 0x00,
        0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x14, 0x88, 0x23, 0x41, 0x19, 0x00, 0x00, 0x00,
    ];
    let envelope = Envelope::parse(&packet).unwrap();
    assert_eq!(envelope.client, 22);
    let Message::Nanoapp(m) = envelope.message else {
        panic!()
    };
    assert_eq!(m.app, 0x1234_5678_ddee_ff11);
    assert_eq!(m.kind, 0x8877_6655);
    assert_eq!(m.endpoint, 21);
    assert_eq!(m.data, &[0x14, 0x88, 0x23, 0x41, 0x19]);
    assert_eq!((m.message_permissions, m.permissions), (3, 5));
    assert!(!m.declared());
    assert!(m.woke_host && m.reliable);
    assert_eq!(m.sequence, 21);
}
#[test]
fn all_union_members_in_schema_order() {
    let delivery = Delivery {
        sequence: 4007,
        code: Code::NO_MEMORY,
    };
    let info = HubInfo {
        name: Some(c"Example"),
        vendor: Some(c"Lab"),
        toolchain: Some(c"Tool"),
        platform_version: 9,
        toolchain_version: 10,
        peak_mips: Binary32::from_bits(0x4120_0000),
        stopped_power: Binary32::from_scaled(1, 8).unwrap(),
        sleep_power: Binary32::from_scaled(2, 3).unwrap(),
        peak_power: Binary32::from_scaled(8, 1).unwrap(),
        max_message: 31_000,
        platform_id: 456,
        version: 0x0204_0000,
        reliable: true,
    };
    let rpc = [
        Rpc {
            id: 0x1234_5678_9988_7766,
            version: 7,
        },
        Rpc { id: 8, version: 37 },
    ];
    let apps = [
        App {
            id: 200,
            version: 9,
            enabled: true,
            system: false,
            permissions: 123,
            rpc: Sequence::new(&rpc),
        },
        App {
            id: 300,
            version: 10,
            enabled: false,
            system: true,
            permissions: 456,
            rpc: Sequence::default(),
        },
    ];
    let metrics = [Metric {
        id: 21,
        data: b"metric",
    }];
    let channel = LeCoc {
        local_cid: 1,
        remote_cid: 2,
        psm: 3,
        local_mtu: 4,
        remote_mtu: 5,
        local_mps: 6,
        remote_mps: 7,
        receive_credits: 8,
        transmit_credits: 9,
    };
    let hubs = [
        Hub {
            id: 20,
            details: Details::Chre(info),
        },
        Hub {
            id: -3,
            details: Details::Vendor(VendorHub {
                name: b"vendor",
                version: 7,
                extended: &[1, 2],
            }),
        },
    ];
    let local = EndpointId {
        hub: 20,
        endpoint: 1,
    };
    let remote = EndpointId {
        hub: -3,
        endpoint: 42,
    };
    let services = [Service {
        format: Format::PW_RPC,
        descriptor: b"service",
        major: 3,
        minor: 4,
    }];
    let endpoints = [Endpoint {
        id: local,
        kind: EndpointType::NATIVE,
        name: b"test",
        version: 49,
        permissions: 44,
        services: Sequence::new(&services),
    }];
    let messages = [
        Message::Nanoapp(Nanoapp {
            app: 7,
            kind: 44,
            endpoint: 18,
            data: b"hello",
            message_permissions: 1,
            permissions: 3,
            woke_host: true,
            reliable: true,
            sequence: 74,
        }),
        Message::QueryHub,
        Message::Hub(info),
        Message::ListApps,
        Message::Apps(Sequence::new(&apps)),
        Message::Load(Load {
            transaction: 88,
            app: 2,
            version: 1,
            target_api: 0x0103_0000,
            binary: &[1, 2, 3, 4],
            fragment: 1,
            total: 10,
            file: None,
            flags: 4,
            early: true,
        }),
        Message::Loaded(LoadResult {
            transaction: 88,
            success: true,
            fragment: 3,
        }),
        Message::Unload(Unload {
            transaction: 89,
            app: 2,
            allow_system: true,
        }),
        Message::Unloaded(UnloadResult {
            transaction: 89,
            success: true,
        }),
        Message::Log(b"legacy"),
        Message::Time(-22),
        Message::Dump,
        Message::DumpData(b"dump"),
        Message::DumpResult(DumpResult {
            success: true,
            count: 3,
        }),
        Message::QueryTime,
        Message::AcquireMic,
        Message::ReleaseMic,
        Message::Setting(Change {
            setting: Setting::BLE,
            enabled: true,
        }),
        Message::Logs(Logs {
            data: b"logs",
            dropped: 2,
        }),
        Message::SelfTest,
        Message::Tested(true),
        Message::Connected(Connected {
            endpoint: 5,
            kind: HostKind::NATIVE,
            package: Some(c"test"),
            attribution: Some(c"tag"),
        }),
        Message::Disconnected(5),
        Message::Metric(metrics[0]),
        Message::Metrics(Sequence::new(&metrics)),
        Message::NanRequest(true),
        Message::NanUpdate(true),
        Message::DebugConfiguration(true),
        Message::Pulse,
        Message::PulseResponse,
        Message::TokenDatabase(Database {
            instance: 1,
            app: 2,
            offset: 3,
            size: 4,
        }),
        Message::Delivery(delivery),
        Message::OpenSocket(Socket {
            id: 77,
            name: b"socket",
            acl: 14,
            channel,
            hub: 55,
            endpoint: 11,
        }),
        Message::SocketResult(SocketResult {
            id: 77,
            status: 1,
            reason: Some(c"failed"),
        }),
        Message::CloseSocket(CloseSocket {
            id: 78,
            reason: Some(c"closed"),
        }),
        Message::SocketClosed(78),
        Message::Discover,
        Message::Directory(Directory {
            hubs: Sequence::new(&hubs),
            endpoints: Sequence::new(&endpoints),
        }),
        Message::RegisterHub(hubs[0]),
        Message::UnregisterHub(hubs[0].id),
        Message::RegisterEndpoint(endpoints[0]),
        Message::UnregisterEndpoint(local),
        Message::OpenSession(OpenSession {
            id: 5,
            from: local,
            to: remote,
            descriptor: b"rpc",
        }),
        Message::SessionOpened(5),
        Message::SessionClosed(SessionClosed {
            id: 5,
            reason: Reason::GONE,
        }),
        Message::SessionMessage(SessionMessage {
            id: 5,
            kind: 4,
            permissions: 1,
            data: b"data",
            flags: 1,
            sequence: 4007,
        }),
        Message::SessionDelivery(SessionDelivery { id: 5, delivery }),
    ];
    assert_eq!(messages.len(), 47);
    for (idx, message) in messages.into_iter().enumerate() {
        let envelope = Envelope {
            client: 27,
            message,
        };
        let mut first = [0; 2048];
        let n = envelope.encode(&mut first).unwrap();
        let bytes = &first[..n];
        let (client, tag, _) = Envelope::inspect(bytes).unwrap();
        assert_eq!(client, 27);
        assert_eq!(tag as usize, idx + 1);
        assert_eq!(Tag::from_wire(tag), Some(message.tag()));
        let e = Envelope::parse(bytes).unwrap();
        assert_eq!(e.message.tag(), message.tag());
        let mut other = [0x5a; 2048];
        let m = e.encode(&mut other).unwrap();
        assert_eq!(bytes, &other[..m]);
        match e.message {
            Message::Apps(list) => {
                assert_eq!(list.len(), 2);
                assert_eq!(list.get(0).unwrap().rpc.get(0), Ok(rpc[0]));
                assert!(!list.get(1).unwrap().enabled);
                assert!(list.get(0).unwrap().enabled);
                assert!(list.get(2).is_err());
            }
            Message::Directory(index) => {
                assert_eq!(index.hubs.get(1), Ok(hubs[1]));
                let endpoint = index.endpoints.get(0).unwrap();
                assert_eq!(endpoint.services.get(0), Ok(services[0]));
            }
            _ => {}
        }
    }
}
#[test]
fn required_tables_vectors_host_address_and_unknown_type() {
    let mut data = [0; 96];
    for tag in [1u8, 5, 6, 33, 41, 44, 255] {
        let mut b = Builder::new(&mut data);
        let body = b.table(&[]).unwrap();
        let root = b
            .table(&[Field::U8(tag), body.into(), Field::U16(0).when(tag != 44)])
            .unwrap();
        let packet = b.finish(root).unwrap();
        if tag == 255 {
            assert!(matches!(
                Envelope::parse(packet),
                Err(Error::Unsupported(Unsupported::Tag(255)))
            ));
            assert_eq!(Envelope::inspect(packet).unwrap().1, 255);
        } else {
            assert!(Envelope::parse(packet).is_err());
        }
    }
    let mut b = Builder::new(&mut data);
    let root = b
        .table(&[Field::U8(1), Field::Absent, Field::U16(0)])
        .unwrap();
    assert!(Envelope::parse(b.finish(root).unwrap()).is_err());
}
#[test]
fn delivery_status_fits_minimum_scratch() {
    let delivery = Delivery {
        sequence: u32::MAX,
        code: Code(255),
    };
    for message in [
        Message::Delivery(delivery),
        Message::SessionDelivery(SessionDelivery {
            id: u16::MAX,
            delivery,
        }),
    ] {
        let mut packet = [0; ACK_BYTES];
        let n = Envelope {
            client: u16::MAX,
            message,
        }
        .encode(&mut packet)
        .unwrap();
        assert_eq!(
            Envelope::parse(&packet[..n]).unwrap().message.tag(),
            message.tag()
        );
    }
}
#[test]
fn logs_walk_variable_records_and_stop_on_error() {
    let legacy = [4, 33, 0, 0, 0, 0, 0, 0, 0, b'a', 0];
    let record = Records::legacy(&legacy).next().unwrap().unwrap();
    assert_eq!(
        (record.level, record.timestamp, record.data),
        (4, 33, Data::Text(c"a"))
    );
    for end in 1..legacy.len() {
        assert!(Records::legacy(&legacy[..end]).next().unwrap().is_err());
    }
    let bytes = [
        3, 1, 0, 0, 0, b'a', 0, 0x14, 2, 0, 0, 0, 2, 7, 8, 0x25, 3, 0, 0, 0, 1, 1, 9, 0x31, 4, 0,
        0, 0, 3, 0x12, 2, 1, 2, 0x31, 5, 0, 0, 0, 4,
    ];
    let mut records = Records::v2(&bytes);
    assert_eq!(records.next().unwrap().unwrap().data, Data::Text(c"a"));
    let second = records.next().unwrap().unwrap();
    assert_eq!(second.timestamp, 2_000_000);
    assert_eq!(second.data, Data::Tokens(&[7, 8]));
    assert_eq!(
        records.next().unwrap().unwrap().data,
        Data::Bluetooth(1, &[9])
    );
    assert_eq!(
        records.next().unwrap().unwrap().data,
        Data::App(0x1203, &[1, 2])
    );
    assert_eq!(records.next(), Some(Err(Error::Device(Fault::Log))));
    assert!(records.next().is_none());
    assert!(records.next().is_none());
}
#[test]
fn checked_image_and_fragment_cursor() {
    let mut bytes = [0; image::HEADER + 9];
    bytes[0] = 1;
    bytes[4..8].copy_from_slice(b"NANO");
    bytes[8] = 88;
    bytes[16] = 2;
    bytes[20] = image::SIGNED as u8;
    bytes[24] = 9;
    bytes[32] = 1;
    bytes[33] = 12;
    for end in 0..=image::HEADER {
        assert!(Image::parse(&bytes[..end]).is_err());
    }
    let image = Image::parse(&bytes).unwrap();
    assert_eq!(
        image.header,
        Header {
            app: 88,
            version: 2,
            flags: 1,
            hardware: 9,
            target_api: 0x010c_0000
        }
    );
    assert!(Loader::new(image, 1, 0, false).is_err());
    let mut job = Loader::new(image, 45, 4, true).unwrap();
    for fragment in 1..=3 {
        let part = job.request().unwrap();
        assert_eq!(part.fragment, fragment);
        assert!(part.early);
        assert_eq!(part.total, if fragment == 1 { 9 } else { 0 });
        assert_eq!(part.version, if fragment == 1 { 2 } else { 0 });
        let reply = LoadResult {
            transaction: 45,
            success: true,
            fragment,
        };
        assert!(
            job.accept(LoadResult {
                fragment: 0,
                ..reply
            })
            .is_err()
        );
        assert_eq!(job.request(), Some(part));
        job.accept(reply).unwrap();
    }
    assert!(job.complete());
    assert_eq!(job.offset(), 9);
    assert!(job.request().is_none());
    bytes[0] = 2;
    assert!(matches!(
        Header::parse(&bytes),
        Err(Error::Unsupported(Unsupported::Header(2)))
    ));
    bytes[4] = 0;
    assert!(Header::parse(&bytes).is_err());
}
proptest! {
 #[test]
 fn worst_case_load_matches_transport_limit(mtu in 112usize..4096){
 let payload=vec![0xaa;Loader::capacity(mtu)];
 let mut data=vec![0;mtu];
 let message=Message::Load(Load{transaction:u32::MAX,app:u64::MAX,version:1,target_api:1,binary:&payload,fragment:1,total:4096,file:None,flags:1,early:true});
 let packet=Envelope{client:9,message};
 let n=packet.encode(&mut data).unwrap();
 prop_assert!(n<=mtu);
 prop_assert_eq!(n,payload.len()+104);
 }
 #[test]
 fn arbitrary_messages_and_logs_are_bounded(bytes in proptest::collection::vec(any::<u8>(),0..240)){
 let _=Envelope::parse(&bytes);
 for records in [Records::legacy(&bytes),Records::v2(&bytes)]{
 prop_assert!(records.count()<=bytes.len());
 }
 }
}
