//! Checked FlatBuffer fields and independently packed sample rows.
use flatbuffers::{Builder, Field, Table};
use google_usf::{
    Accuracy, Binary32, ClockPair, Command, Compact, DisplayInfo, DisplayState, Error, Fault, Mode,
    Sampling, Sensor, SensorInfo, Unsupported, kind, uuid,
    wire::{self, Assembly, Call, Fragment, Frame, Key, Reply},
};
use google_usf_model::{Row, report};
use proptest::prelude::*;

fn request<'a>(cmd: Command<'_>, dst: &'a mut [u8]) -> Call<'a> {
    let n = cmd.encode(7, dst).unwrap();
    let Frame::Request(call) = Frame::parse(&dst[..n]).unwrap() else {
        panic!()
    };
    assert_eq!(call.server, cmd.server());
    assert_eq!(
        call.key,
        Key {
            opcode: cmd.opcode(),
            request: 7
        }
    );
    call
}
#[test]
fn uuid_and_omitted_success() {
    let mut buf = [0; 256];
    let call = request(Command::Lookup(uuid::SENSORS), &mut buf);
    assert_eq!(call.server, 1);
    assert_eq!(call.key.opcode, 3);
    let t = Table::root(call.payload.unwrap()).unwrap();
    assert_eq!(
        t.required_bytes(0).unwrap(),
        &[
            0x6b, 0x31, 0xcb, 0xf0, 0x74, 0x4a, 0x14, 0xa1, 0xd4, 0xe8, 0xae, 0x8a, 0x3e, 0x09,
            0xfc, 0x4d
        ]
    );
    let reply = Reply {
        key: call.key,
        status: 0,
        payload: None,
    };
    let n = reply.encode(&mut buf).unwrap();
    let envelope = Table::root(&buf[..n]).unwrap().nested(1).unwrap().unwrap();
    assert_eq!(envelope.slots(), 2);
    let Frame::Response(r) = Frame::parse(&buf[..n]).unwrap() else {
        panic!()
    };
    assert_eq!(r, reply);
    for cmd in [
        Command::List(3),
        Command::Info(7),
        Command::Time(4),
        Command::Active(9),
    ] {
        assert!(request(cmd, &mut buf).payload.is_none());
    }
}
#[test]
fn all_sampling_options_in_schema_order() {
    let mut buf = [0; 256];
    let cfg = Sampling {
        mode: Mode::OnChange,
        client: 0x1234_5678_9abc_def0,
        period_ns: 2_000_000,
        latency_ns: 5_000_000_000,
        convert: true,
        passive: true,
        non_wake: true,
        channel: 8,
        transform: 0,
        host_time: true,
        low_power: true,
        bias: true,
        unclamped: true,
    };
    let sensor = Sensor {
        handle: 81,
        kind: kind::LIGHT,
    };
    let call = request(Command::Start(sensor, cfg), &mut buf);
    let t = Table::root(call.payload.unwrap()).unwrap();
    assert_eq!(call.key.opcode, 8);
    assert_eq!(call.server, 81);
    assert_eq!(t.scalar(0, 0u32).unwrap(), 2);
    assert_eq!(t.get(1), Ok(Some(cfg.period_ns)));
    assert_eq!(t.get(2), Ok(Some(cfg.latency_ns)));
    for slot in [3, 4, 5, 11, 12, 13, 14] {
        assert_eq!(t.get(slot), Ok(Some(true)));
    }
    assert_eq!(t.get(6), Ok(Some(cfg.channel)));
    for slot in [7, 8, 16] {
        assert!(!t.has(slot).unwrap());
    }
    assert_eq!(t.get(9), Ok(Some(0u32)));
    assert_eq!(t.get(10), Ok(Some(cfg.client)));
    assert_eq!(t.get(15), Ok(Some(1u32)));
    let defaults = Sampling::new(Mode::Continuous, 0, 0);
    let call = request(Command::Start(sensor, defaults), &mut buf);
    let t = Table::root(call.payload.unwrap()).unwrap();
    for slot in 1..15 {
        assert!(!t.has(slot).unwrap());
    }
}
#[test]
fn display_omissions_and_invalid_arguments() {
    let mut buf = [0; 256];
    let mut d = DisplayInfo {
        brightness: 0,
        state: DisplayState::Off,
        refresh_hz: 0,
        display: 0,
        leakage: Binary32::default(),
        luma: Binary32::default(),
        operation_hz: 0,
        te2_hz: 0,
    };
    let call = request(Command::Display(11, d), &mut buf);
    assert_eq!(Table::root(call.payload.unwrap()).unwrap().slots(), 0);
    d.luma = Binary32::from_bits(0x7fc0_0123);
    for cmd in [
        Command::Display(11, d),
        Command::Info(0),
        Command::Extension {
            server: 1,
            opcode: 8,
            payload: None,
        },
        Command::Start(
            Sensor {
                handle: 9,
                kind: 65_536,
            },
            Sampling::new(Mode::Count, 0, 0),
        ),
    ] {
        assert!(cmd.encode(1, &mut buf).is_err());
    }
    assert!(Command::Lookup(uuid::TIME).encode(0, &mut buf).is_err());
}
#[test]
fn sensor_c_strings_need_the_terminator_inside_vector() {
    for bad in [&b""[..], b"abc", b"ab\0cd\0"] {
        let mut buf = [0; 192];
        let mut builder = Builder::new(&mut buf);
        let name = builder.bytes(bad).unwrap();
        let vendor = builder.bytes(b"Vendor\0").unwrap();
        let mut fields = [Field::Absent; 8];
        fields[0] = name.into();
        fields[1] = Field::U32(5);
        fields[7] = vendor.into();
        let root = builder.table(&fields).unwrap();
        assert_eq!(
            SensorInfo::parse(1, builder.finish(root).unwrap()),
            Err(Error::Device(Fault::Envelope))
        );
    }
}
#[test]
fn unaligned_large_formats_and_reserved_accuracy() {
    for count in [1, 63, 64, 1023] {
        let values = (0..count)
            .map(|n| Binary32::from_scaled(n, 2).unwrap())
            .collect::<Vec<_>>();
        let rows = [
            Row {
                stamp: (1 << 60) - 1,
                accuracy: 15,
                values: &values,
            },
            Row {
                stamp: 2,
                accuracy: 4,
                values: &values,
            },
        ];
        let bytes = report(99, 2, 1, &rows);
        assert_eq!(bytes[0], if count < 64 { 1 } else { 2 });
        let matrix = Compact::parse(&bytes).unwrap();
        assert_eq!(matrix.len(), 2);
        assert_eq!(matrix.width(), usize::try_from(count).unwrap());
        let first = matrix.samples().next().unwrap();
        assert_eq!(first.timestamp, (1 << 60) - 1);
        assert_eq!(first.accuracy, Accuracy::Other(15));
        assert_eq!(first.values().collect::<Vec<_>>(), values);
        assert_eq!(
            matrix.samples().next_back().unwrap().accuracy,
            Accuracy::High
        );
        assert_eq!(first.value(usize::MAX), None);
        assert!(Compact::parse(&bytes[..bytes.len() - 1]).is_err());
    }
    let mut data = report(0, 4, 10, &[]);
    assert!(Compact::parse(&data).unwrap().is_empty());
    data[0] = 3;
    assert_eq!(
        Compact::parse(&data),
        Err(Error::Unsupported(Unsupported::Format(3)))
    );
    data[0] = 2;
    assert!(Compact::parse(&data).is_err());
}
#[test]
fn ordered_restart_and_capacity() {
    let bytes = b"01234567";
    let mut dst = [0; 8];
    let mut receiver = Assembly::new(&mut dst);
    let first = Fragment {
        offset: 0,
        total: 8,
        bytes: &bytes[..4],
    };
    let next = Fragment {
        offset: 4,
        total: 8,
        bytes: &bytes[4..],
    };
    assert!(receiver.append(next).is_err());
    assert_eq!(receiver.append(first), Ok(None));
    assert_eq!(receiver.buffered(), 4);
    assert!(receiver.append(Fragment { total: 9, ..next }).is_err());
    assert_eq!(receiver.buffered(), 0);
    assert!(receiver.append(Fragment { total: 9, ..first }).is_err());
    assert!(
        receiver
            .append(Fragment {
                offset: u32::MAX,
                ..first
            })
            .is_err()
    );
    assert!(
        receiver
            .append(Fragment {
                bytes: &[],
                ..first
            })
            .is_err()
    );
    assert_eq!(receiver.append(first), Ok(None));
    assert_eq!(receiver.append(first), Ok(None));
    assert_eq!(receiver.append(next), Ok(Some(bytes.as_slice())));
    assert_eq!(receiver.buffered(), 0);
}
#[test]
fn clock_midpoints() {
    let pair = ClockPair::midpoint(u64::MAX - 20, 11, u64::MAX).unwrap();
    assert_eq!(pair.host_ns, u64::MAX - 10);
    assert_eq!(pair.to_host(21), Some(u64::MAX));
    assert_eq!(pair.to_host(22), None);
    assert_eq!(ClockPair::midpoint(9, 2, 8), None);
    assert_eq!(
        ClockPair {
            host_ns: 0,
            hub_ns: 7
        }
        .to_host(6),
        None
    );
}
proptest! {
 #[test]
 fn fragment_maximum_fits(mtu in 72usize..=wire::MTU){
 let bytes=[7;1100];
 let mut dest=[0;wire::MTU];
 let part=Fragment::next(&bytes,0,mtu).unwrap();
 let n=part.encode(&mut dest[..mtu]).unwrap();
 prop_assert!(n<=mtu);
 let Frame::Fragment(decoded)=Frame::parse(&dest[..n]).unwrap()else{panic!()};
 prop_assert_eq!(decoded,part);
 }
 #[test]
 fn packed_matrix_preserves_bits(words in proptest::collection::vec(any::<u32>(),0..80), client in any::<u32>(), id in 1u32.., stamp in 0u64..1<<60){
 let data=words.iter().copied().map(Binary32::from_bits).collect::<Vec<_>>();
 let bytes=report(client,id,4,&[Row{stamp,accuracy:2,values:&data}]);
 let parsed=Compact::parse(&bytes).unwrap();
 let sample=parsed.samples().next().unwrap();
 prop_assert_eq!(sample.timestamp,stamp);
 prop_assert_eq!(sample.values().map(Binary32::to_bits).collect::<Vec<_>>(),words);
 prop_assert_eq!(sample.accuracy,Accuracy::Low);
 }
 #[test]
 fn arbitrary_datagrams(data in proptest::collection::vec(any::<u8>(),0..192)){
 let _=Frame::parse(&data);
 if let Ok(grid)=Compact::parse(&data){
 prop_assert_eq!(grid.samples().len(),grid.len());
 for row in grid.samples(){prop_assert_eq!(row.values().len(),grid.width());}
 }
 }
}

#[test]
fn cpp_descriptor() {
    // Constructed with the AOSP C++ FlatBufferBuilder, with the
    // payload, envelope and outer frame each finished independently.
    let packet = [
        0x0c, 0x00, 0x00, 0x00, 0x08, 0x00, 0x0c, 0x00, 0x04, 0x00, 0x08, 0x00, 0x08, 0x00, 0x00,
        0x00, 0x02, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x6c, 0x00, 0x00, 0x00, 0x10, 0x00,
        0x00, 0x00, 0x0c, 0x00, 0x10, 0x00, 0x04, 0x00, 0x08, 0x00, 0x00, 0x00, 0x0c, 0x00, 0x0c,
        0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x7b, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00,
        0x48, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x14, 0x00, 0x1c,
        0x00, 0x04, 0x00, 0x08, 0x00, 0x0c, 0x00, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x10, 0x00, 0x14, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x80, 0x40, 0x0c, 0x00, 0x00, 0x00, 0x98, 0xb1, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x04, 0x00, 0x00, 0x00, 0x4c, 0x61, 0x62, 0x00, 0x04, 0x00, 0x00, 0x00, 0x44, 0x65, 0x76,
        0x00,
    ];
    let Frame::Response(reply) = Frame::parse(&packet).unwrap() else {
        panic!()
    };
    assert_eq!(
        reply.key,
        Key {
            opcode: 4,
            request: 123
        }
    );
    assert_eq!(reply.status, 0);
    let info = SensorInfo::parse(7, reply.payload.unwrap()).unwrap();
    assert_eq!(info.sensor, Sensor { handle: 7, kind: 9 });
    assert_eq!((info.name, info.vendor, info.path), (c"Dev", c"Lab", None));
    assert_eq!(info.minimum_ns, 111_000);
    assert_eq!(info.range.scaled(1), Some(4));
}
