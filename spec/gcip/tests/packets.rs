//! Independent wire offsets and queue invariants.
use gcip::{
    Error,
    extra::{Additional, Intermediate, View},
    kci::{self, Assignment, Command, Dma, Notice, Opcode, Request, Response, Status},
    ring::Ring,
    uci, vii,
};
use hw::{BusAddr, ByteSource, Segment};
use proptest::prelude::*;

fn seg(addr: u64, len: u32) -> Segment {
    Segment::new(BusAddr(addr), len)
}
fn compile(request: Request<'_>) -> (Command, [u8; 256]) {
    let mut params = [0xee; 256];
    let cmd = request.compile(seg(0x9000, 4096), &mut params).unwrap();
    (cmd, params)
}

#[test]
fn queue_full_empty_and_invalid_positions() {
    let r = Ring::new(3, Ring::TPU).unwrap();
    assert_eq!(r.count(2, 2), Ok(0));
    assert_eq!(r.count(2, 1026), Ok(3));
    assert_eq!(r.count(1026, 2), Ok(3));
    assert_eq!(r.advance(1026, 1), Ok(0));
    assert_eq!(r.advance(2, 4), Err(Error::Ring));
    assert_eq!(r.count(2, 0), Err(Error::Ring));
    assert_eq!(r.count(0, 1026), Err(Error::Ring));
    assert_eq!(r.index(3), Err(Error::Ring));
    assert_eq!(r.index(2048), Err(Error::Ring));
    assert_eq!(r.bytes(u32::MAX), Err(Error::Size));
    for (n, wrap) in [(0, 1024), (1024, 1024), (4, 6), (1, 1 << 31)] {
        assert_eq!(Ring::new(n, wrap), Err(Error::Ring));
    }
}

#[test]
fn kci_headers_and_acknowledgements() {
    let (cmd, _) = compile(Request::Exchange(kci::DSP_VERSION));
    let packet = cmd.encode(17).unwrap();
    assert_eq!(packet.u64_at(0), 17);
    assert_eq!(packet.u64_at(8), 11);
    assert_eq!(packet.u64_at(16), 0x9000);
    assert_eq!(packet.u32_at(24), 56);
    assert_eq!(packet.u32_at(28), 0x0001_0021);
    assert_eq!(cmd.encode(0), Err(Error::Value));
    assert_eq!(cmd.encode(kci::REVERSE), Err(Error::Value));
    let mut r = [0; 16];
    r[0] = 3;
    r[8] = 7;
    let mut resp = Response::parse(&r);
    assert_eq!(resp.status(), Some(Status::PermissionDenied));
    assert_eq!(resp.notice(), None);
    assert_eq!(Command::acknowledge(resp), Err(Error::Value));
    r[7] = 128;
    resp = Response::parse(&r);
    assert_eq!(resp.notice(), Some(Notice::Crash));
    assert_eq!(resp.status(), None);
    let ack = Command::acknowledge(resp).unwrap();
    assert_eq!(ack.u64_at(0), kci::REVERSE + 3);
    assert_eq!(ack.u64_at(8), 256);
    assert_eq!(ack[16..], [0; 16]);
}

#[test]
fn reverse_legacy_codes_and_bus_votes() {
    let mut r = Response {
        sequence: kci::REVERSE + 1,
        code: 3,
        argument: 4,
        value: 0x1234_0056,
    };
    let q = r.qos().unwrap();
    assert_eq!(q.scenario, Some(4));
    assert_eq!(q.interconnect, Some(4_660_000));
    assert_eq!(q.memory, Some(86_000));
    r.argument = u16::MAX;
    r.value = u32::MAX;
    assert_eq!(r.qos().unwrap().scenario, None);
    assert_eq!(r.qos().unwrap().interconnect, None);
    for (i, n) in [
        Notice::Crash,
        Notice::Lockup,
        Notice::Debug,
        Notice::Inactivity,
        Notice::Telemetry,
        Notice::Unknown,
    ]
    .into_iter()
    .enumerate()
    {
        r.code = 0x8000 + i as u16;
        assert_eq!(r.notice(), Some(n));
        assert_eq!(r.qos(), None);
    }
}

#[test]
fn dsp_and_tpu_context_bytes() {
    for (assignment, params) in [
        (Assignment::Dsp { cores: 3 }, [3, 4, 1, 0]),
        (Assignment::Tpu { first_party: true }, [0, 4, 1, 1]),
    ] {
        let (cmd, p) = compile(Request::Allocate {
            client: 0x1234,
            slice: 4,
            first: true,
            assignment,
        });
        assert_eq!(cmd.opcode, Opcode::Allocate);
        assert_eq!(cmd.dma.size, 64);
        assert_eq!(p.u32_at(0), 0x1234);
        assert_eq!(&p[4..8], &params);
        assert_eq!(p[8..64], [0; 56]);
        assert_eq!(p[64..], [0xee; 192]);
    }
    let open = kci::Open {
        privilege: 2,
        context: 11,
        first: true,
    };
    let (cmd, p) = compile(Request::Open(7, Some(open)));
    assert_eq!(p[..8], [2, 0, 11, 0, 15, 0, 0, 0]);
    assert_eq!(cmd.dma.flags, 7);
    assert_eq!(cmd.dma.size, 8);
    assert_eq!(compile(Request::Open(7, None)).0.dma, Dma::values(0, 7));
    for link in [true, false] {
        let (cmd, p) = compile(Request::Offload {
            client: 12,
            peer: 17,
            link,
        });
        assert_eq!(cmd.opcode, if link { Opcode::Link } else { Opcode::Unlink });
        assert_eq!(p.u32_at(0), 12);
        assert_eq!(p.u32_at(4), 17);
    }
    assert_eq!(compile(Request::Release(9)).1.u32_at(0), 9);
    assert_eq!(compile(Request::Close(3)).0.dma, Dma::values(0, 3));
}

#[test]
fn kci_transfer_shapes_and_properties() {
    let (cmd, p) = compile(Request::Mitigation([
        None,
        Some(12),
        None,
        Some(0),
        None,
        None,
        None,
    ]));
    assert_eq!(cmd.dma.size, 32);
    assert_eq!(p.u32_at(0), 1);
    assert_eq!(p.u32_at(4), 0xdead_feed);
    assert_eq!(p.u32_at(8), 12);
    assert_eq!(p.u32_at(16), 0);
    let props = [0x89; 256];
    assert_eq!(compile(Request::Properties(&props)).1, props);
    let (cmd, _) = compile(Request::Usage(kci::Metrics::V3));
    assert_eq!(cmd.dma.size, 4096);
    assert_eq!(cmd.dma.flags, 3);
    for (b, op) in [
        (kci::Buffer::Log, Opcode::Log),
        (kci::Buffer::Trace, Opcode::Trace),
        (kci::Buffer::HardwareTrace, Opcode::HardwareTrace),
    ] {
        let (cmd, _) = compile(Request::Map(b, seg(0x1000, 65536)));
        assert_eq!(cmd.opcode, op);
        assert_eq!(cmd.dma.address, 0x1000);
    }
    for (request, op, sz, flags) in [
        (Request::Shutdown, Opcode::Shutdown, 0, 0),
        (Request::Throttling(3), Opcode::Throttling, 0, 3),
        (Request::BlockBus(true), Opcode::BusControl, 0, 1),
        (Request::Thermal(false), Opcode::Thermal, 0, 0),
        (
            Request::Frequency { min: 11, max: 42 },
            Opcode::Frequency,
            11,
            42,
        ),
        (Request::Tracing(7), Opcode::Tracing, 0, 7),
    ] {
        let (cmd, _) = compile(request);
        assert_eq!(
            cmd,
            Command {
                opcode: op,
                dma: Dma::values(sz, flags)
            }
        );
    }
    let mut info = [0; 56];
    info[0] = 77;
    info[8] = 3;
    info[12] = 41;
    let i = kci::Info::parse(&info).unwrap();
    assert_eq!(i.timestamp, 77);
    assert_eq!(
        kci::Flavor::from_raw(i.flavor),
        Some(kci::Flavor::Production)
    );
    assert_eq!(i.change, 41);
    assert_eq!(kci::Info::parse(&info[..55]), Err(Error::Length));
}

#[test]
fn refuse_invalid_command_parameters() {
    for r in [
        Request::Close(0),
        Request::Open(0, None),
        Request::Open(
            1 << 31,
            Some(kci::Open {
                privilege: 1,
                context: 2,
                first: false,
            }),
        ),
        Request::Allocate {
            client: 7,
            slice: 8,
            first: false,
            assignment: Assignment::Dsp { cores: 0 },
        },
    ] {
        assert_eq!(
            r.compile(seg(0x8000, 256), &mut [0; 256]),
            Err(Error::Value)
        );
    }
    assert_eq!(
        Request::Exchange(1).compile(seg(0x8000, 55), &mut [0; 256]),
        Err(Error::Space)
    );
    assert_eq!(
        Request::Usage(kci::Metrics::V2).compile(seg(0x8000, 4095), &mut [0; 256]),
        Err(Error::Space)
    );
    assert_eq!(Dma::memory(seg(u64::MAX, 1), 0), Err(Error::Address));
}

#[test]
fn uci_runtime_and_supplementary_packets() {
    let p = uci::Power { dsp: 6, memory: 4 };
    let cmd = uci::Command::core(seg(0x1_0000_0000, 125), 3, p).unwrap();
    let data = cmd
        .encode(0xfedc_ba98, 9, Some(seg(0xffff_ffb0, 80)))
        .unwrap();
    assert_eq!(data.u32_at(0), 0xfedc_ba98);
    assert_eq!(data.u32_at(4), 0xffff_ffb0);
    assert_eq!(data.u32_at(8), 9);
    assert_eq!(data[12..16], [0, 0, 80, 0]);
    assert_eq!(data.u64_at(16), 0x1_0000_0000);
    assert_eq!(data.u32_at(24), 125);
    assert_eq!(data[28..32], [3, 6, 4, 0]);
    assert_eq!(
        uci::Command::wakelock(p).encode(1, 2, None).unwrap()[12..18],
        [1, 0, 0, 0, 6, 4]
    );
    assert_eq!(uci::unblock(0, 258)[12..18], [2, 0, 0, 0, 2, 1]);
    assert_eq!(
        cmd.encode(2, 1, Some(seg(0x101, 80))),
        Err(Error::Alignment)
    );
    assert_eq!(
        cmd.encode(2, 1, Some(seg(0xffff_ffb0, 96))),
        Err(Error::Address)
    );
    assert_eq!(cmd.encode(2, 1, Some(seg(0x100, 65536))), Err(Error::Size));
    let r = uci::Response::parse(&core::array::from_fn(|i| i as u8));
    assert_eq!(r.client, 0x0b0a_0908);
    assert_eq!(r.code, 0x0d0c);
    assert_eq!(r.opaque[0], 16);
}

#[test]
fn extra_arrays_end_aligned_relative_to_root() {
    let a = Additional {
        inputs: &[33, 34],
        outputs: &[56],
        timeout_ms: 120,
        runtime: &[7; 17],
        mid_inputs: &[Intermediate { handle: 55, id: 67 }],
        mid_outputs: &[Intermediate { handle: 89, id: 91 }],
    };
    let mut buf = [0xee; 256];
    assert_eq!(a.write(&mut buf), Ok(208));
    assert_eq!(buf.u64_at(0), 0);
    assert_eq!(buf.u64_at(8), 16);
    let fields = [
        64, 76, 2, 94, 1, 120, 111, 17, 140, 1, 158, 1, 172, 1, 190, 1,
    ];
    for (i, v) in fields.into_iter().enumerate() {
        assert_eq!(buf.u32_at(16 + i * 4), v);
    }
    assert_eq!(buf[80..92], [0; 12]);
    assert_eq!(buf.u32_at(92), 0x0022_0021);
    assert_eq!(buf.u16_at(110), 56);
    assert_eq!(buf[127..144], [7; 17]);
    assert_eq!(buf.u32_at(156), 55);
    assert_eq!(buf.u16_at(174), 67);
    assert_eq!(buf.u32_at(188), 89);
    assert_eq!(buf.u16_at(206), 91);
    assert_eq!(buf[208..], [0xee; 48]);
    let v = View::parse(&buf[..208]).unwrap();
    assert!(v.mid_inputs().eq(a.mid_inputs.iter().copied()));
    assert!(v.mid_outputs().eq(a.mid_outputs.iter().copied()));
    assert_eq!(v.timeout_ms(), 120);
}

#[test]
fn invalid_or_truncated_extra_leaves_destination_intact() {
    let mut dst = [0xaa; 80];
    assert_eq!(
        Additional {
            inputs: &[1],
            ..Additional::default()
        }
        .write(&mut dst),
        Err(Error::Space)
    );
    assert_eq!(
        Additional {
            outputs: &[1; 5],
            ..Additional::default()
        }
        .write(&mut dst),
        Err(Error::Size)
    );
    assert_eq!(dst, [0xaa; 80]);
    let runtime = vec![0; 65441];
    assert_eq!(
        Additional {
            runtime: &runtime,
            ..Additional::default()
        }
        .layout(),
        Err(Error::Size)
    );
    assert_eq!(
        Additional {
            runtime: &runtime[..65440],
            ..Additional::default()
        }
        .layout()
        .unwrap()
        .bytes(),
        65520
    );
    Additional::default().write(&mut dst).unwrap();
    View::parse(&dst).unwrap();
    dst[20] = 0;
    assert_eq!(View::parse(&dst).unwrap_err(), Error::Header);
    assert_eq!(View::parse(&dst[..79]).unwrap_err(), Error::Length);
}

#[test]
fn vii_priority_and_completion() {
    let cmd = vii::Command {
        code: 775,
        priority: 11,
        buffers: Some(seg(0x2345, 901)),
        flags: 88,
        qos: 7,
        clusters: 3,
        atomic: true,
    };
    let d = cmd.encode(55, 42).unwrap();
    assert_eq!(d.u64_at(0), 55);
    assert_eq!(d.u64_at(8), 0x000b_0307);
    assert_eq!(d.u64_at(16), 0x2345);
    assert_eq!(d.u32_at(24), 901);
    assert_eq!(d.u32_at(28), 88);
    assert_eq!(d.u64_at(32), 0);
    assert_eq!(d.u32_at(40), 42);
    assert_eq!(d[44..], [7, 3, 1, 0]);
    assert_eq!(
        vii::Command {
            priority: 12,
            ..cmd
        }
        .encode(1, 2),
        Err(Error::Value)
    );
    let mut raw = core::array::from_fn(|i| i as u8);
    raw[10] = 255;
    let r = vii::Response::parse(&raw);
    assert_eq!(r.cluster, -1);
    assert_eq!(r.code, 0x0908);
    assert_eq!(r.client, 0x0f0e_0d0c);
    assert_eq!(r.value, 0x1716_1514_1312_1110);
}

proptest! {
    #[test]
    fn queue_paths_match_modulo_oracle(n in 1u32..1024,head in any::<u16>(),inc in any::<u16>(),dsp in any::<bool>()){
        let wrap=if dsp{Ring::DSP}else{Ring::TPU};
        let r=Ring::new(n,wrap).unwrap();
        let start=u32::from(head)%(2*n);
        let steps=u32::from(inc)%(n+1);
        let pointer=|v|v%n+((v/n)&1)*wrap;
        let h=pointer(start);
        let t=pointer(start+steps);
        prop_assert_eq!(r.advance(h,steps),Ok(t));
        prop_assert_eq!(r.count(h,t),Ok(steps));
    }
    #[test]
    fn supplementary_roundtrip(inputs in prop::collection::vec(any::<u16>(),0..6),outputs in prop::collection::vec(any::<u16>(),0..5),runtime in prop::collection::vec(any::<u8>(),0..323),timeout_ms in any::<u32>()){
        let a=Additional{inputs:&inputs,outputs:&outputs,runtime:&runtime,timeout_ms,..Additional::default()};
        let mut buf=[0x77;512];
        let size=usize::from(a.write(&mut buf).unwrap());
        prop_assert_eq!(size%16,0);
        let v=View::parse(&buf[..size]).unwrap();
        prop_assert!(v.inputs().eq(inputs.iter().copied()));
        prop_assert!(v.outputs().eq(outputs.iter().copied()));
        prop_assert_eq!(v.runtime(),&runtime);
    }
}
