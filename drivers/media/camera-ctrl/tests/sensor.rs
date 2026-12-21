//! Identity, page qualification, mode preflight and control effects.
mod common;
use camera_ctrl::{
    Chip, Command, Error, Fault, FrameQueue, Invalid, Register, Sensor, State, Unsupported, Width,
    sensor::{Controls, Defects, Gain, Isocell, Orientation, Retries, Timeouts},
};
use camera_ctrl_model::{
    Fault as ByteFault,
    sensor::{Fault as SensorFault, at},
};
use common::{ADDRESS, CHIPS, bring_up, mode, request, setup, table, target, world};
use hw::{
    Bound,
    time::{ms, us},
};
use i2c::{Addr, ErrorKind};
use i2c_model::Fault as AdapterFault;

#[test]
fn all_profiles_stream_and_change_exposure_in_both_directions() {
    let codes = [
        (512, 256),
        (512, 256),
        (512, 1024),
        (32, 0),
        (2, 1030),
        (64, 256),
        (64, 0),
        (512, 0),
    ];
    for (chip, (analog, digital)) in CHIPS.into_iter().zip(codes) {
        let (sim, mut bus, mut camera) = bring_up(chip);
        assert_eq!(camera.detected(), Some(chip.identity().1));
        assert_eq!(camera.mode(), Some(mode(chip)));
        assert_eq!(camera.controls(), Some(request()));
        assert_eq!(camera.state(), State::Ready);
        sim.run(camera.stream_on(&mut bus, &sim)).unwrap();
        let f = target(&mut bus).frame().unwrap();
        assert_eq!((f.width, f.height), (1600, 1200));
        assert_eq!((f.lines, f.coarse), (1400, 990));
        assert_eq!((f.analog, f.digital), (analog, digital), "{chip:?}");
        for (id, frame, exposure) in [(1, 1800, 1600), (3, 1280, 800)] {
            let controls = Controls {
                frame,
                exposure,
                gain: Gain::minimum(chip),
            };
            sim.run(camera.update(&mut bus, &sim, id, controls))
                .unwrap();
            let f = target(&mut bus).frame().unwrap();
            assert_eq!((f.lines, f.coarse), (frame, exposure), "{chip:?}");
            assert_eq!(camera.last_frame(), Some(id));
            assert_eq!(camera.controls(), Some(controls));
            assert_eq!(
                sim.run(camera.update(&mut bus, &sim, id, controls)),
                Err(Invalid::Frame(id).into())
            );
        }
        assert_eq!(target(&mut bus).violation(), None);
        let before = sim.now();
        sim.run(camera.stream_off(&mut bus, &sim)).unwrap();
        if chip == Chip::Ov02b10 {
            assert!(sim.now() >= before + ms(70));
        }
        assert_eq!(camera.last_frame(), None);
        assert!(target(&mut bus).frame().is_none());
        sim.run(camera.stream_on(&mut bus, &sim)).unwrap();
        sim.run(camera.stop(&mut bus, &sim)).unwrap();
        assert!(!target(&mut bus).streaming());
        assert_eq!(camera.state(), State::Stopped);
        assert_eq!(camera.detected(), None);
    }
}

#[test]
fn wrong_silicon_is_rejected_before_setup() {
    let (sim, mut bus, _) = world(Chip::Imx858);
    let mut camera = Sensor::new(ADDRESS, Chip::Imx471).unwrap();
    assert_eq!(
        sim.run(camera.start(&mut bus, &sim)),
        Err(Fault::Identity {
            expected: 0x471,
            observed: 0x858
        }
        .into())
    );
    assert_eq!(camera.state(), State::Failed);
    assert_eq!(camera.detected(), None);
    assert_eq!(
        sim.run(camera.stream_on(&mut bus, &sim)),
        Err(Invalid::State.into())
    );
    assert_eq!(target(&mut bus).registers().writes().len(), 0);
    assert!(Sensor::new(Addr::new(0), Chip::Imx471).is_err());
    let mut profile = Isocell::S5KJN5;
    profile.limits.analog_min = 0;
    assert!(Sensor::new(ADDRESS, Chip::Isocell(profile)).is_err());
}

#[test]
fn script_preflight_guards_streams_even_in_banked_or_wide_writes() {
    for chip in CHIPS {
        let (sim, mut bus, mut sensor) = world(chip);
        sim.run(sensor.start(&mut bus, &sim)).unwrap();
        let initial = target(&mut bus).registers().writes().len();
        let mut list = table(chip);
        let (page, gate) = chip.stream();
        list.extend(page);
        list.push(gate.enable);
        assert_eq!(
            sim.run(sensor.configure(&mut bus, &sim, setup(chip, &list))),
            Err(Invalid::Script(list.len() - 1).into())
        );
        if chip.address() == Width::U16 {
            let bad = [Register::new(0xff, Width::U16).set(1)];
            assert_eq!(
                sim.run(sensor.configure(&mut bus, &sim, setup(chip, &bad))),
                Err(Invalid::Script(0).into())
            );
        }
        let mut config = setup(chip, &[]);
        config.controls.exposure = 1400;
        assert_eq!(
            sim.run(sensor.configure(&mut bus, &sim, config)),
            Err(Invalid::Exposure.into())
        );
        assert_eq!(target(&mut bus).registers().writes().len(), initial);
        assert_eq!(sensor.mode(), None);
        assert_eq!(sensor.state(), State::Ready);
    }
}

#[test]
fn incorrect_dimensions_block_the_first_exposure() {
    for chip in CHIPS {
        let (sim, mut bus, mut sensor) = world(chip);
        sim.run(sensor.start(&mut bus, &sim)).unwrap();
        let list = table(chip);
        let mut config = setup(chip, &list);
        config.verify = true;
        config.mode.width = 800;
        let err = sim
            .run(sensor.configure(&mut bus, &sim, config))
            .unwrap_err();
        if chip == Chip::Ov02b10 {
            assert_eq!(err, Unsupported::Control.into());
            assert_eq!(sensor.state(), State::Ready);
        } else {
            assert_eq!(
                err,
                Fault::Geometry {
                    width: 1600,
                    height: 1200
                }
                .into()
            );
            assert_eq!(sensor.state(), State::Failed);
        }
        assert!(sensor.controls().is_none());
        assert!(!target(&mut bus).streaming());
    }
}

#[test]
fn paged_stream_off_reselects_the_stream_bank_after_a_failed_control() {
    let (sim, mut bus, mut sensor) = bring_up(Chip::Ov02b10);
    sim.run(sensor.stream_on(&mut bus, &sim)).unwrap();
    target(&mut bus).inject(SensorFault::Bus(ByteFault::RejectAfter(2)));
    assert!(
        sim.run(sensor.update(&mut bus, &sim, 7, request()))
            .is_err()
    );
    assert_eq!(target(&mut bus).page(), 1);
    assert!(target(&mut bus).streaming());
    sim.run(sensor.stop(&mut bus, &sim)).unwrap();
    let model = target(&mut bus);
    assert_eq!(model.page(), 3);
    assert!(!model.streaming());
    assert_eq!(model.registers().writes().last(), Some(&(at(3, 0xc2), 0)));
}

#[test]
fn failed_group_release_is_retried_before_stream_off() {
    let (sim, mut bus, mut sensor) = bring_up(Chip::Imx471);
    sim.run(sensor.stream_on(&mut bus, &sim)).unwrap();
    // Hold, auto-extend, global gain, FLL, exposure and both gains.
    target(&mut bus).inject(SensorFault::Bus(ByteFault::RejectAfter(11)));
    let new = Controls {
        exposure: 711,
        ..request()
    };
    assert!(sim.run(sensor.update(&mut bus, &sim, 1, new)).is_err());
    assert!(sensor.held());
    assert!(target(&mut bus).held());
    assert_eq!(target(&mut bus).frame().unwrap().coarse, 990);
    sim.run(sensor.stop(&mut bus, &sim)).unwrap();
    assert!(!target(&mut bus).held());
    assert_eq!(target(&mut bus).violation(), None);
}

#[test]
fn standby_poll_is_bounded_and_retryable() {
    let chip = Chip::Isocell(Isocell::S5KJN5);
    let (sim, mut bus, _) = world(chip);
    let mut sensor = Sensor::with_policy(
        ADDRESS,
        chip,
        Timeouts {
            standby: Bound::new(us(60), us(10)),
        },
        Retries::LINUX,
    )
    .unwrap();
    sim.run(sensor.start(&mut bus, &sim)).unwrap();
    sim.run(sensor.configure(&mut bus, &sim, setup(chip, &table(chip))))
        .unwrap();
    sim.run(sensor.stream_on(&mut bus, &sim)).unwrap();
    target(&mut bus).inject(SensorFault::HoldStandby(true));
    assert!(matches!(
        sim.run(sensor.stream_off(&mut bus, &sim)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(sensor.state(), State::Failed);
    target(&mut bus).inject(SensorFault::HoldStandby(false));
    sim.run(sensor.stop(&mut bus, &sim)).unwrap();
    assert_eq!(target(&mut bus).registers().byte(at(0x4000, 5)), 255);
}

#[test]
fn test_pattern_and_orientation_keep_crop_offsets_reversible() {
    for chip in CHIPS {
        let (sim, mut bus, mut sensor) = bring_up(chip);
        let both = Orientation {
            horizontal: true,
            vertical: true,
        };
        if matches!(chip, Chip::S5kgnk | Chip::Imx858Linear) {
            assert_eq!(
                sim.run(sensor.orient(&mut bus, &sim, both)),
                Err(Unsupported::Control.into())
            );
            assert_eq!(
                sim.run(sensor.pattern(&mut bus, &sim, 1)),
                Err(Unsupported::Control.into())
            );
            continue;
        }
        for orientation in [both, both, Orientation::default()] {
            sim.run(sensor.orient(&mut bus, &sim, orientation)).unwrap();
            let pattern = sim.run(sensor.pattern(&mut bus, &sim, 1));
            if chip == Chip::Ov02b10 {
                assert_eq!(pattern, Err(Unsupported::Control.into()));
            } else {
                pattern.unwrap();
            }
            sim.run(sensor.stream_on(&mut bus, &sim)).unwrap();
            let f = target(&mut bus).frame().unwrap();
            assert_eq!(u32::from(f.orientation), orientation.code());
            assert_eq!(f.pattern, u8::from(chip != Chip::Ov02b10));
            if chip == Chip::Ov13b10 {
                let model = target(&mut bus).registers();
                assert_eq!(
                    model.byte(0x3811),
                    if orientation.horizontal { 16 } else { 15 }
                );
                assert_eq!(
                    model.byte(0x3813),
                    if orientation.vertical { 16 } else { 17 }
                );
            }
            assert_eq!(
                sim.run(sensor.orient(&mut bus, &sim, both)),
                Err(Invalid::State.into())
            );
            sim.run(sensor.stream_off(&mut bus, &sim)).unwrap();
        }
    }
}

#[test]
fn sony_temperature_code_counter_and_packed_row() {
    let (sim, mut bus, mut sensor) = bring_up(Chip::Imx858);
    sim.run(sensor.monitor(&mut bus, &sim, true)).unwrap();
    for (raw, degrees) in [
        (0, 0),
        (96, 96),
        (97, 97),
        (127, 97),
        (128, -30),
        (226, -30),
        (227, -29),
        (255, -1),
    ] {
        target(&mut bus).load(0, 0x013a, &[raw]);
        assert_eq!(sim.run(sensor.temperature(&mut bus, &sim)), Ok(degrees));
    }
    assert_eq!(sim.run(sensor.frame_count(&mut bus, &sim)), Ok(255));
    sim.run(sensor.stream_on(&mut bus, &sim)).unwrap();
    let model = target(&mut bus);
    for _ in 0..255 {
        model.frame().unwrap();
    }
    let f = model.frame().unwrap();
    assert_eq!(f.counter, 0);
    assert_eq!(sim.run(sensor.frame_count(&mut bus, &sim)), Ok(0));
    let mut samples = [0; 1600];
    let mut out = [0; 2000];
    f.row(csi2::Raw::Bits10, 2, &mut samples, &mut out).unwrap();
    assert_eq!(&samples[..4], &[6, 7, 8, 9]);
    let mut seen = [0; 1600];
    csi2::Raw::Bits10.unpack(&out, &mut seen).unwrap();
    assert_eq!(seen, samples);
}

#[test]
fn defect_tables_clip_counts_and_preserve_every_bit_phase() {
    let (sim, mut bus, mut sensor) = world(Chip::Imx471);
    sim.run(sensor.start(&mut bus, &sim)).unwrap();
    let fd = [(8191, 4095), (4096, 2048), (3, 4), (7, 9), (31, 655)];
    let single = (0..299u32)
        .map(|i| {
            (
                ((i * 391 + 79) % 8192) as u16,
                ((i * 577 + 99) % 4096) as u16,
            )
        })
        .collect::<Vec<_>>();
    let model = target(&mut bus);
    model.defects(&fd, &single);
    model.load(0, 0x7678, &[255]);
    model.load(0, 0x767a, &[255, 255]);
    model.inject(SensorFault::Bus(ByteFault::Read(0x8b02)));
    bus.inject(AdapterFault::Fail {
        kind: ErrorKind::DataNak,
        times: 4,
    });
    let mut out = Defects::new();
    sim.run(sensor.defects(&mut bus, &sim, &mut out)).unwrap();
    assert!(out.valid());
    assert_eq!(sensor.progress().completed, 304);
    for (seen, expected) in [(out.fd(), fd.as_slice()), (out.single(), single.as_slice())] {
        assert_eq!(seen.len(), expected.len());
        for (pos, &xy) in seen.iter().zip(expected) {
            assert_eq!((pos.x, pos.y), xy);
            assert_eq!(pos.packed(), u32::from(xy.0) << 12 | u32::from(xy.1));
        }
    }
    bus.inject(AdapterFault::Fail {
        kind: ErrorKind::NoAck,
        times: 5,
    });
    assert!(sim.run(sensor.defects(&mut bus, &sim, &mut out)).is_err());
    assert!(!out.valid());
    assert_eq!(out.fd().len() + out.single().len(), 0);
}

#[test]
fn timed_control_and_frame_queue_share_the_same_register_list() {
    let chip = Chip::Imx858;
    let timing = mode(chip);
    let controls = Controls::timed(chip, timing, ms(20), ms(60), Gain::minimum(chip)).unwrap();
    assert_eq!(controls.frame, controls.exposure + 48);
    assert!(timing.duration(controls.exposure).unwrap() >= ms(60));
    let plan = controls.program(chip, timing, Some(6000)).unwrap();
    let mut queue = FrameQueue::<8>::new();
    queue.enqueue(plan.frame(3)).unwrap();
    let pending = queue.take(3).unwrap();
    assert!(pending.hold.is_some());
    assert_eq!(pending.commands.len(), 6);
    assert!(matches!(pending.commands[2],Command::Write(op) if op.reg.offset==0x0202));
}

// Regression for changing high bytes with stale low bytes. In the
// first transition 0x11de would exceed the 4513-line frame. The next
// two leave a margin of exactly 16 at both byte boundaries.
#[test]
fn split_shutter_and_period_fit_before_each_byte_is_acknowledged() {
    let (s, mut b, mut c) = bring_up(Chip::Gc02m1b);
    s.run(c.stream_on(&mut b, &s)).unwrap();
    let changes = [
        (4513, 4352),
        (1296, 1280),
        (1552, 1536),
        (1472, 4),
        (0x3fff, 0x3fef),
        (1296, 1280),
    ];
    for (i, (frame, exposure)) in changes.into_iter().enumerate() {
        let settings = Controls {
            frame,
            exposure,
            ..request()
        };
        s.run(c.update(&mut b, &s, i as u64 + 1, settings)).unwrap();
        let f = target(&mut b).frame().unwrap();
        assert_eq!((f.lines, f.coarse), (frame, exposure));
        assert_eq!(target(&mut b).violation(), None);
    }
}

#[test]
fn mode_and_packet_length_agree_on_both_physical_layers() {
    use camera_ctrl_model::sensor::TransmitError;
    use csi2::{
        PackingError, Phy,
        frame::{Error as Transport, Frame},
    };
    for chip in [Chip::Imx471, Chip::Imx858] {
        let (sim, mut bus, mut sensor) = world(chip);
        let mut mode = mode(chip);
        mode.width = 12;
        mode.height = 4;
        let table = [
            Register::new(0x034c, Width::U16).set(12),
            Register::new(0x034e, Width::U16).set(4),
        ];
        let mut init = setup(chip, &table);
        init.mode = mode;
        sim.run(sensor.start(&mut bus, &sim)).unwrap();
        sim.run(sensor.configure(&mut bus, &sim, init)).unwrap();
        sim.run(sensor.stream_on(&mut bus, &sim)).unwrap();
        let frame = target(&mut bus).frame().unwrap();
        let vc = if mode.link.lanes().phy() == Phy::Dphy {
            15
        } else {
            31
        };
        assert_eq!(mode.layout(vc + 1, false), Err(Invalid::Mode.into()));
        let mut layout = mode.layout(vc, false).unwrap();
        let mut data = vec![0; layout.encoded_bytes().unwrap()];
        let n = frame.transmit(layout, 230, &mut data).unwrap();
        assert_eq!(
            n,
            if vc == 15 {
                4 * (15 + 6) + 8
            } else {
                4 * (36 + 18) + 72
            }
        );
        let expected =
            (n as u64 * 8 * u64::from(mode.clock_hz)).div_ceil(u64::from(mode.line_clocks) * 1400);
        assert_eq!(mode.payload_rate(1400), Some(expected));
        let view = Frame::read(layout.lanes, layout.id, &data).unwrap().0;
        assert_eq!(view.report().width(), Some(12));
        assert_eq!(view.report().number, 230);
        assert_eq!(view.rows().count(), 4);
        assert_eq!(
            frame.transmit(layout, 1, &mut data[..n - 1]),
            Err(TransmitError::Packet(Transport::Length))
        );
        layout.rows = 3;
        assert_eq!(
            frame.transmit(layout, 1, &mut data),
            Err(TransmitError::Samples(PackingError::Length))
        );
    }
}
