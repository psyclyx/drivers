//! Firmware service v1 vectors from the packed element descriptions.
use proptest::prelude::*;
use qmi::{
    Builder, Error, Header, Message, ServiceError, Status, code,
    wlfw::{
        self, Calibration, Capabilities, Chip, Clients, ConfigView, Configuration, DeviceMemory,
        Diagnostic, Direction, Features, Firmware, Fragment, HostCapabilities, Indication, Mode,
        Msi, Pins, Pipe, Region, Regions, Registration, Reply, Request, Response, Restart,
        ServicePipe, Shadow, id,
    },
};

fn command(req: Request<'_>) {
    let mut bytes = [0; wlfw::MAX_MESSAGE];
    let n = req.write(&mut bytes, 0x1234).unwrap();
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(msg.header, Header::request(0x1234, req.id()));
    assert_eq!(Request::parse(msg), Ok(req));
}
fn response(res: Response<'_>) {
    let mut bytes = [0; wlfw::MAX_MESSAGE];
    let n = res.write(&mut bytes, 0x1234).unwrap();
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert!(msg.header.matches(Header::request(0x1234, res.reply.id())));
    assert_eq!(Response::parse(msg), Ok(res));
}

#[test]
fn registration_layout() {
    let req = Request::Register(Registration {
        client: Some(wlfw::CLIENT),
        ready: Some(true),
        msa: Some(true),
        restart: Some(1),
        ..Registration::default()
    });
    let mut bytes = [0; 29];
    let n = req.write(&mut bytes, 0x4567).unwrap();
    assert_eq!(
        bytes[..n],
        [
            0, 0x67, 0x45, 0x20, 0, 22, 0, 0x10, 1, 0, 1, 0x13, 1, 0, 1, 0x15, 4, 0, 0x4c, 0x45,
            0x4e, 0x4b, 0x19, 4, 0, 1, 0, 0, 0
        ]
    );
    command(req);
    response(Response::ok(Reply::Registered(Some(
        wlfw::status::ALREADY_REGISTERED | wlfw::status::FW_READY,
    ))));
    for clients in [Clients::Count(0), Clients::Byte(0)] {
        command(Request::Host(HostCapabilities {
            clients: Some(clients),
            ..HostCapabilities::default()
        }));
    }
}
#[test]
fn memory_regions_and_error_paths() {
    let r = Region {
        address: 0x1234_5678_9876,
        size: 0x4000,
        secure: true,
    };
    let mut bytes = [0; 48];
    let req = Request::MsaInfo {
        address: r.address,
        size: r.size,
    };
    let n = req.write(&mut bytes, 2).unwrap();
    assert_eq!(
        bytes[..n],
        [
            0, 2, 0, 0x2d, 0, 18, 0, 1, 8, 0, 0x76, 0x98, 0x78, 0x56, 0x34, 0x12, 0, 0, 2, 4, 0, 0,
            0x40, 0, 0
        ]
    );
    command(req);
    command(Request::MsaReady);
    assert_eq!(Regions::new(&[r; 3]), Err(ServiceError::Value(3)));
    let reply = Response::ok(Reply::Regions(
        Regions::new(&[
            r,
            Region {
                address: r.address + r.size as u64,
                secure: false,
                ..r
            },
        ])
        .unwrap(),
    ));
    response(reply);
    let n = reply.write(&mut bytes, 2).unwrap();
    assert_eq!(n, 44);
    assert_eq!(&bytes[14..18], &[3, 27, 0, 2]);
    bytes[30] = 2;
    assert_eq!(
        Response::parse(Message::parse(&bytes[..n]).unwrap()),
        Err(ServiceError::Value(3))
    );
    bytes[17] = 1;
    assert_eq!(
        Response::parse(Message::parse(&bytes[..n]).unwrap()),
        Err(ServiceError::Wire(Error::Width(3)))
    );
    response(Response::failure(id::MSA_INFO, code::NOT_SUPPORTED));
    let n = Response::ok(Reply::Ack(id::MSA_INFO))
        .write(&mut bytes, 2)
        .unwrap();
    assert_eq!(
        Response::parse(Message::parse(&bytes[..n]).unwrap()),
        Err(ServiceError::Wire(Error::Missing(3)))
    );
}
#[test]
fn version_string_inside_struct_has_own_length() {
    let cap = Capabilities {
        chip: Some(Chip { id: 7, family: 1 }),
        board: Some(0xab),
        soc: Some(10),
        build: Some(b"sample"),
        firmware: Some(Firmware {
            version: 0x1234_5678,
            timestamp: b"test",
        }),
        memory: Some(
            [DeviceMemory {
                start: 0x100_0000,
                size: 0x8000,
            }; 4],
        ),
        foundry: Some(b"fab"),
        flags: Some(1 << 34),
        ..Capabilities::default()
    };
    let reply = Response::ok(Reply::Capabilities(cap));
    response(reply);
    let mut bytes = [0; 346];
    let n = reply.write(&mut bytes, 3).unwrap();
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(msg.bytes(0x13).unwrap(), b"\x78\x56\x34\x12\x04test");
    assert_eq!(msg.bytes(0x14).unwrap(), b"sample");
    bytes[46] += 1;
    assert!(Response::parse(Message::parse(&bytes[..n]).unwrap()).is_err());
    let bad = Capabilities {
        build: Some(&[b'x'; 129]),
        ..cap
    };
    assert_eq!(
        Response::ok(Reply::Capabilities(bad)).write(&mut bytes, 3),
        Err(ServiceError::Value(0x14))
    );
    command(Request::Capabilities);
    command(Request::Host(HostCapabilities {
        clients: Some(Clients::Count(1)),
        platform: Some(b"sim"),
        ranges: Some([DeviceMemory::default(); 3]),
        board: Some(true),
        calibrated: Some(false),
        features: Some(17),
        enable_delay: Some(120),
        ..HostCapabilities::default()
    }));
}

#[test]
fn copy_engine_and_shadow_tables_at_limits() {
    let pipe = Pipe {
        number: 3,
        direction: Direction::Out,
        entries: 128,
        max_bytes: 2048,
        flags: 8,
    };
    let route = ServicePipe {
        service: 0x100,
        direction: Direction::In,
        pipe: 2,
    };
    let shadow = Shadow {
        engine: 3,
        offset: 0x3c,
    };
    let msi = Msi {
        engine: 2,
        vector: 4,
    };
    let cfg = Configuration {
        version: Some(b"0123456789abcdef"),
        engines: &[pipe; 12],
        routes: &[route; 24],
        shadow: Some(&[shadow; 24]),
        shadow_v2: Some(&[0x100; 36]),
        read_indices: Some(0x1_0000_0000),
        msi: Some(&[msi; 12]),
    };
    let mut bytes = [0; wlfw::MAX_CONFIG];
    let n = cfg.write(&mut bytes, 7).unwrap();
    assert_eq!(n, bytes.len());
    let msg = Message::parse(&bytes).unwrap();
    let view = ConfigView::parse(msg).unwrap();
    assert_eq!(view.version, cfg.version);
    assert_eq!(view.read_indices, cfg.read_indices);
    assert!(view.engines().eq([pipe; 12]));
    assert!(view.routes().eq([route; 24]));
    assert!(view.shadow().unwrap().eq([shadow; 24]));
    assert!(view.shadow_v2().unwrap().eq([0x100; 36]));
    assert!(view.msi().unwrap().eq([msi; 12]));
    let engines = msg.bytes(0x11).unwrap();
    assert_eq!(&engines[..13], &[12, 3, 0, 0, 0, 2, 0, 0, 0, 128, 0, 0, 0]);
    bytes[34] = 4;
    let view = ConfigView::parse(Message::parse(&bytes).unwrap()).unwrap();
    assert_eq!(
        view.engines().next().unwrap().direction,
        Direction::HostOnly
    );
    bytes[34] = 5;
    assert_eq!(
        ConfigView::parse(Message::parse(&bytes).unwrap()),
        Err(ServiceError::Value(0x11))
    );
    assert_eq!(
        Configuration {
            engines: &[pipe; 13],
            ..cfg
        }
        .write(&mut bytes, 7),
        Err(ServiceError::Value(0x11))
    );
}
#[test]
fn maximum_calibration_and_board_fragments() {
    let data = [0xa7; wlfw::MAX_DATA];
    let fragment = Fragment {
        file: 3,
        total: 6144,
        segment: 0,
        data: &data,
        last: true,
    };
    let mut bytes = [0; wlfw::MAX_MESSAGE];
    let reply = Response::ok(Reply::Update {
        fragment,
        location: Some(7),
    });
    let n = reply.write(&mut bytes, 3).unwrap();
    assert_eq!(n, bytes.len());
    response(reply);
    let board = Request::Board {
        fragment,
        kind: Some(1),
    };
    let n = board.write(&mut bytes, 3).unwrap();
    assert_eq!(n, qmi::HEADER + 6182);
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(&msg.bytes(0x13).unwrap()[..2], &[0, 24]);
    assert_eq!(Request::parse(msg), Ok(board));
    let short = Request::Board {
        fragment: Fragment {
            total: 1,
            ..fragment
        },
        kind: None,
    };
    assert_eq!(short.write(&mut bytes, 3), Err(ServiceError::Value(0x13)));
    command(Request::Report(Calibration::default()));
    command(Request::Download {
        fragment,
        location: Some(0x100),
    });
    command(Request::Update {
        file: 3,
        segment: 1,
    });
    response(Response::ok(Reply::Board(None)));
}
#[test]
fn simple_commands() {
    for req in [
        Request::Mode {
            mode: Mode::Mission,
            debug: Some(false),
        },
        Request::Mode {
            mode: Mode::Off,
            debug: None,
        },
        Request::Logging(true),
        Request::Battery(3_700_000),
        Request::Mac([2, 3, 4, 5, 6, 7]),
        Request::Features(None),
        Request::Features(Some(u64::MAX)),
        Request::RestartAck,
        Request::Shutdown(true),
        Request::Antenna,
        Request::Grant(1),
        Request::Wake(true),
        Request::PowerSave(false),
        Request::RestartLevel(2),
    ] {
        command(req);
    }
    response(Response::ok(Reply::Ack(id::WLAN_MODE)));
    response(Response::ok(Reply::Antenna(Some(2))));
    response(Response::ok(Reply::Features(Features {
        previous: Some(4),
        current: Some(7),
    })));
    let mut raw = [0; 16];
    let n = Request::Wake(true).write(&mut raw, 4).unwrap();
    assert_eq!(Message::parse(&raw[..n]).unwrap().u32(0x10).unwrap(), 0);
    raw[10] = 2;
    assert_eq!(
        Request::parse(Message::parse(&raw[..n]).unwrap()),
        Err(ServiceError::Value(0x10))
    );
}
#[test]
fn firmware_events() {
    for event in [
        Indication::Ready,
        Indication::MsaReady(Diagnostic {
            offset: Some(42),
            length: Some(32),
        }),
        Indication::InitDone(Diagnostic::default()),
        Indication::MemoryReady,
        Indication::Pins(Pins {
            power: Some(3),
            phy: Some(5),
            rf: Some(7),
        }),
        Indication::Restart(Restart {
            cause: Some(11),
            subsystem: Some(2),
            line: Some(42),
            function: Some(b"main"),
        }),
        Indication::Xo(7),
        Indication::Download {
            file: 1,
            size: Some(99),
            location: None,
        },
        Indication::Update {
            file: 2,
            size: 8192,
            location: Some(42),
        },
        Indication::Calibrated(Some(2048)),
    ] {
        let mut raw = [0; 256];
        let n = event.write(&mut raw, 3).unwrap();
        let msg = Message::parse(&raw[..n]).unwrap();
        assert_eq!(msg.header.transaction, 3);
        assert_eq!(Indication::parse(msg), Ok(event));
        assert!(matches!(
            Response::parse(msg),
            Err(ServiceError::Unexpected(_))
        ));
    }
}
#[test]
fn repeated_tags_and_unknown_mandatory_fields() {
    let mut buf = [0; 64];
    for (tag, error) in [(0x10, Error::Duplicate(0x10)), (3, Error::Unknown(3))] {
        let mut w =
            Builder::new(&mut buf, Header::request(1, id::IND_REGISTER).response()).unwrap();
        w.status(Status::OK).unwrap();
        w.u64(0x10, 0).unwrap();
        w.u64(tag, 0).unwrap();
        let n = w.finish().unwrap();
        assert_eq!(
            Response::parse(Message::parse(&buf[..n]).unwrap()),
            Err(ServiceError::Wire(error))
        );
    }
}

proptest! {
    #[test]
    fn calibration_report_set(mask in 0u8..32, xo in proptest::option::of(any::<u8>())){
        let req=Request::Report(Calibration{available:mask,xo,removal:Some(false),download_size:Some(7)});
        let mut bytes=[0;64];
        let n=req.write(&mut bytes,1).unwrap();
        let msg=Message::parse(&bytes[..n]).unwrap();
        let mut expected=vec![u8::try_from(mask.count_ones()).unwrap()];
        for i in 0u32..5{if mask&(1<<i)!=0{expected.extend_from_slice(&i.to_le_bytes());}}
        prop_assert_eq!(msg.bytes(1).unwrap(),expected);
        prop_assert_eq!(Request::parse(msg),Ok(req));
    }
    #[test]
    fn region_records(address in any::<u64>(), size in any::<u32>(), secure in any::<bool>()){
        let r=Region{address,size,secure};
        let reply=Response::ok(Reply::Regions(Regions::new(&[r]).unwrap()));
        let mut raw=[0;31];
        reply.write(&mut raw,2).unwrap();
        prop_assert_eq!(&raw[18..26],&address.to_le_bytes());
        prop_assert_eq!(&raw[26..30],&size.to_le_bytes());
        prop_assert_eq!(raw[30],u8::from(secure));
        prop_assert_eq!(Response::parse(Message::parse(&raw).unwrap()),Ok(reply));
    }
    #[test]
    fn routed_pipes(count in 0usize..=12,number in any::<u32>(), entries in any::<u32>(), flags in any::<u32>()){
        let pipe=Pipe{number,direction:Direction::Both,entries,max_bytes:2048,flags};
        let pipes=[pipe;12];
        let cfg=Configuration{version:None,engines:&pipes[..count],routes:&[],shadow:Some(&[]),shadow_v2:None,read_indices:None,msi:None};
        let mut bytes=[0;wlfw::MAX_CONFIG];
        let n=cfg.write(&mut bytes,1).unwrap();
        prop_assert_eq!(n,qmi::HEADER+count*20+12);
        let view=ConfigView::parse(Message::parse(&bytes[..n]).unwrap()).unwrap();
        prop_assert!(view.engines().eq(cfg.engines.iter().copied()));
        prop_assert!(view.shadow().is_some_and(|t|t.len()==0));
        prop_assert!(view.shadow_v2().is_none());
    }
    #[test]
    fn untrusted_count_prefix(count in any::<u8>(),payload in proptest::collection::vec(any::<u8>(),0..=256)){
        let mut bytes=[0;320];
        let mut b=Builder::new(&mut bytes,Header::request(1,id::WLAN_CFG)).unwrap();
        let field=b.reserve(0x11,1+payload.len()).unwrap();
        field[0]=count;
        field[1..].copy_from_slice(&payload);
        b.u8(0x12,0).unwrap();
        let n=b.finish().unwrap();
        let view=ConfigView::parse(Message::parse(&bytes[..n]).unwrap());
        let model=count<=12 && payload.len()==usize::from(count)*20 && payload.as_chunks::<20>().0.iter().all(|r|r[4]<=4 && r[5..8]==[0;3]);
        prop_assert_eq!(view.is_ok(),model);
    }
}
