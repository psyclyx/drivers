//! Observation capabilities, native commands, filters and polling frames.
use i2c_model::{SimI2c, TargetBus};
use nci::{Response, Tag, op};
use sim::{DMA_BASE, FlatRegs, Sim};
use st21nfc::{
    ADDRESS, Config, Controller, Fault, Port,
    firmware::{Chip, Router},
    observe::{
        self, Annotation, Exit, Filter, Frames, Kind, Mode, Support, Technologies, Technology,
    },
};
use st21nfc_model::{ModelConfig, Script, St21};

#[test]
fn capabilities() {
    let mut router = Router {
        chip: Chip::ST54L,
        nci: 0x20,
        manufacturer: 2,
        firmware: 0x0205_0001,
        loader: 0,
        customer: 0,
        uwb: 0,
    };
    assert_eq!(Support::detect(router), Support::Technologies);
    router.firmware = 0x0106_0001;
    assert_eq!(Support::detect(router), Support::Global);
    router.firmware = 0x0206_0100;
    assert_eq!(Support::detect(router), Support::ExitFrames);
    router.chip = Chip::ST54J;
    let legacy = Support::detect(router);
    assert_eq!(legacy, Support::Global);
    let mask = Mode::Selected(Technologies::A | Technologies::V);
    let mut out = [0; 4];
    assert!(legacy.set(&mut out, mask).is_err());
    assert_eq!(legacy.get().opcode, op::GET_CONFIG);
    assert_eq!(legacy.get().payload, [1, 0xa3]);
    let cmd = legacy.set(&mut out, Mode::On).unwrap();
    assert_eq!(cmd.opcode, op::SET_CONFIG);
    assert_eq!(cmd.payload, [1, 0xa3, 1, 1]);
    assert_eq!(
        legacy.mode(Response::parse(&[0, 1, 0xa3, 1, 0]).unwrap()),
        Ok(Mode::Off)
    );
    assert_eq!(
        legacy.mode(Response::parse(&[0, 1, 0xa3, 1, 1]).unwrap()),
        Ok(Mode::On)
    );
    assert_eq!(
        legacy.mode(Response::parse(&[0, 1, 0xa3, 0, 1]).unwrap()),
        Err(Fault::Response.into())
    );
    let rf = Support::Technologies;
    assert_eq!(
        rf.mode(Response::parse(&[4]).unwrap()),
        Err(Fault::Status(4).into())
    );
    assert_eq!(
        rf.mode(Response::parse(&[0, 16]).unwrap()),
        Err(Fault::Response.into())
    );
    assert_eq!(rf.set(&mut out, Mode::On).unwrap().payload, [7]);
    assert!(rf.set(&mut out, Mode::Selected(Technologies(0))).is_err());
}
#[test]
fn transmitted_and_suspended() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut target = St21::new(ModelConfig::default());
    target.max_control(8);
    let mut bus = SimI2c::new(TargetBus::new().with(ADDRESS, target));
    let mut ctrl = Controller::new(Config::new(ADDRESS));
    let mut buf = [0; 258];
    h.run(ctrl.start(&mut bus, &h, &mut buf, |_| {})).unwrap();
    let peer = bus.bus.target_mut::<St21>(ADDRESS).unwrap();
    peer.script(Script::expect(0x116, &[9]).reply(&[0]));
    peer.script(Script::expect(0x117, &[]).reply(&[0, 9]));
    peer.script(
        Script::expect(0xf19, &[0, 7, 8, 1, 0, 9, 4, 5, 6, 0, 0, 255, 15, 0, 0])
            .reply(&[0])
            .notify(0xf1b, &[1, 4, 5, 6, 7, 8])
            .notify(0xf1c, &[]),
    );
    let mut notices = [0; 32];
    let mut s = ctrl.session(&mut notices).unwrap();
    let mut io = Port::new(&mut bus, &h, &mut buf);
    let mut scratch = [0; 4];
    let mut dst = [0; 16];
    let support = Support::ExitFrames;
    let mode = Mode::Selected(Technologies::A | Technologies::V);
    let cmd = support.set(&mut scratch, mode).unwrap();
    assert_eq!(
        h.run(s.command(&mut io, cmd, &mut dst, |_| panic!()))
            .unwrap()
            .status,
        0
    );
    let rsp = h
        .run(s.command(&mut io, support.get(), &mut dst, |_| panic!()))
        .unwrap();
    assert_eq!(support.mode(rsp), Ok(mode));
    let mut table = [0; 16];
    let filter = Filter {
        technology: Technology::A,
        prefix: false,
        power: 4,
        bytes: &[5, 6],
        mask: &[255, 15],
    };
    let cmd = observe::filters(&mut table, [7, 8], &[filter]).unwrap();
    assert_eq!(
        h.run(s.command(&mut io, cmd, &mut dst, |_| panic!()))
            .unwrap()
            .status,
        0
    );
    let mut seen = vec![];
    for _ in 0..2 {
        assert!(
            h.run(s.pump(&mut io, |p| {
                seen.push(p.tag);
                if p.tag == Tag::Notification(observe::SUSPENDED) {
                    let exit = Exit::parse(p.payload).unwrap();
                    assert_eq!(exit.selector, 1);
                    assert_eq!(exit.bytes, [5, 6]);
                    assert_eq!(exit.crc, [7, 8]);
                }
            }))
            .unwrap()
        );
    }
    assert_eq!(
        seen,
        [
            Tag::Notification(observe::SUSPENDED),
            Tag::Notification(observe::RESUMED)
        ]
    );
    let peer = bus.bus.target_mut::<St21>(ADDRESS).unwrap();
    assert_eq!(peer.invalid, 0);
    assert_eq!(peer.remaining(), 0);
}
#[test]
fn exact_prefix_and_annotation() {
    let mut out = [0; 255];
    let bytes = b"123456789";
    let check = Technology::A.checksum(bytes);
    assert_eq!(check, [0x05, 0xbf]);
    assert_eq!(Technology::B.checksum(bytes), [0x91, 0x6f]);
    let first = Filter {
        technology: Technology::B,
        prefix: false,
        power: 3,
        bytes,
        mask: &[0xff; 9],
    };
    let prefix = Filter {
        prefix: true,
        bytes: &[0x26],
        mask: &[0xf0],
        ..first
    };
    let cmd = observe::filters(&mut out, [1, 2], &[first, prefix]).unwrap();
    assert_eq!(cmd.opcode, 0xf19);
    assert_eq!(&cmd.payload[..7], [0, 1, 2, 2, 1, 23, 3]);
    assert_eq!(&cmd.payload[7..16], bytes);
    assert_eq!(&cmd.payload[16..18], [0x91, 0x6f]);
    assert_eq!(&cmd.payload[18..29], [255; 11]);
    assert_eq!(&cmd.payload[29..], [0x11, 3, 3, 0x26, 0xf0]);
    assert_eq!(
        observe::filters(&mut out, [0, 0], &[]).unwrap().payload,
        [0; 4]
    );
    let cmd = observe::annotate(
        &mut out,
        Some(Annotation {
            position: 3,
            wait: 20,
            bytes,
        }),
    )
    .unwrap();
    assert_eq!(cmd.opcode, 0xf1d);
    assert_eq!(&cmd.payload[..4], [1, 3, 12, 20]);
    assert_eq!(&cmd.payload[4..13], bytes);
    assert_eq!(&cmd.payload[13..], check);
    assert_eq!(observe::annotate(&mut out, None).unwrap().payload, [0]);
}
#[test]
fn report() {
    let bytes = [
        0x30, 0, 0, 0x77, 2, 0, 0, 0x10, 4, 0, 0, 1, 3, 0x09, 12, 1, 0xb1, 0, 0, 15, 0, 0x52, 77,
        0, 0, 1, 4, 0x11, 4, 0xff, 0xff, 0xff, 0xff,
    ];
    let mut records = Frames::parse(Chip::ST54J, &bytes).unwrap();
    let field = records.next().unwrap().unwrap();
    assert_eq!(field.kind, Kind::Field(true));
    assert_eq!(field.micros, 1024);
    assert!(field.gain.is_none());
    let f = records.next().unwrap().unwrap();
    assert_eq!(f.kind, Kind::A);
    assert_eq!(f.gain, Some(11));
    assert!(f.short);
    assert_eq!(f.bytes, [0x52]);
    let field = records.next().unwrap().unwrap();
    assert_eq!(field.kind, Kind::Field(false));
    assert_eq!(field.ticks, u32::MAX);
    assert!(field.micros > u64::from(u32::MAX));
    assert!(records.next().is_none());
    let mut bytes = bytes;
    bytes[0] = 0;
    let normal = Frames::parse(Chip::ST54L, &bytes)
        .unwrap()
        .nth(1)
        .unwrap()
        .unwrap();
    assert_eq!(normal.bytes, [0x52, 77]);
    assert_eq!(normal.micros, 1189);
    for (tag, code, first, error, kind) in [
        (9, 7, 5, 0, Kind::B),
        (9, 12, 0, 0, Kind::Unknown),
        (9, 9, 0, 0, Kind::F),
        (9, 10, 0, 0, Kind::V),
        (9, 10, 0, 2, Kind::Unknown),
        (0x19, 10, 0, 0, Kind::Unknown),
    ] {
        let one = [
            0, 0, 0, tag, 13, code, 0, 0, error, 3, 0, first, 0, 0, 0, 0, 0, 28,
        ];
        let f = Frames::parse(Chip::ST54L, &one)
            .unwrap()
            .next()
            .unwrap()
            .unwrap();
        assert_eq!(f.kind, kind);
        assert_eq!(f.error, error);
        assert_eq!(f.micros, 128);
    }
}
#[test]
fn bad_lengths_are_terminal() {
    let mut out = [0x5a; 255];
    let f = Filter {
        technology: Technology::B,
        prefix: false,
        power: 1,
        bytes: &[1; 122],
        mask: &[2; 122],
    };
    assert!(observe::filters(&mut out[..254], [0, 0], &[f]).is_err());
    assert!(observe::filters(&mut out, [0, 0], &[f, f]).is_err());
    assert!(observe::filters(&mut out, [0, 0], &[Filter { mask: &[], ..f }]).is_err());
    assert!(
        observe::annotate(
            &mut out,
            Some(Annotation {
                position: 0,
                wait: 0,
                bytes: &[0; 250]
            })
        )
        .is_err()
    );
    assert_eq!(out, [0x5a; 255]);
    assert_eq!(
        observe::filters(&mut out, [0, 0], &[f])
            .unwrap()
            .payload
            .len(),
        255
    );
    assert!(Exit::parse(&[0, 3, 1, 2]).is_err());
    assert!(Exit::parse(&[0, 1, 1]).is_err());
    assert!(Frames::parse(Chip::ST54L, &[0, 1]).is_err());
    for tail in [&[9][..], &[9, 0], &[9, 5, 0, 0, 0, 0, 0], &[0x11, 6, 0, 1]] {
        let mut packet = vec![0; 3];
        packet.extend_from_slice(tail);
        let mut it = Frames::parse(Chip::ST54L, &packet).unwrap();
        assert!(it.next().unwrap().is_err());
        assert!(it.next().is_none());
    }
}
