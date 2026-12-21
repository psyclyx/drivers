//! Fixed, shifted and paired integrations over the same sensor owner.
mod common;
use camera_ctrl::{
    Chip, Error, Fault, Invalid, Register, State, Unsupported, Width,
    sensor::{Exposure, Gain, Imx858Output},
};
use camera_ctrl_model::{
    Fault as ByteFault,
    sensor::{Fault as SensorFault, Secondary},
};
use common::{bring_up, imx_setup, imx_table, mode, paired, request, target, world};
use csi2::{Link, Raw};
use hw::{
    Bound, Instant,
    time::{ms, us},
};

const CHIP: Chip = Chip::Imx858;
const MAX: u32 = 0xfffc - 48;
fn long(lines: u32) -> Exposure {
    Exposure::Long {
        lines,
        gain: Gain::minimum(CHIP),
    }
}

#[test]
fn shift_boundaries_ceiling_and_return_to_fixed_period() {
    let (s, mut b, mut sensor) = world(CHIP);
    s.run(sensor.start(&mut b, &s)).unwrap();
    let table = imx_table(false);
    let setup = imx_setup(&table, long(4));
    s.run(sensor.configure(&mut b, &s, setup)).unwrap();
    s.run(sensor.stream_on(&mut b, &s)).unwrap();
    let mut id = 0;
    for (lines, shift) in [
        (4, 0),
        (MAX, 0),
        (MAX + 1, 1),
        (2 * (MAX - 1), 1),
        (2 * MAX - 1, 2),
        (7 * MAX, 3),
        (63 * MAX, 6),
        (64 * MAX, 7),
        (128 * MAX, 7),
    ] {
        id += 1;
        s.run(sensor.update(&mut b, &s, id, long(lines))).unwrap();
        let applied = sensor.applied().unwrap();
        let coarse = lines.div_ceil(1 << shift);
        let frame = target(&mut b).frame().unwrap();
        assert_eq!(
            (frame.shift, frame.auto_extend, frame.secondary),
            (shift, shift != 0, None)
        );
        assert_eq!(u32::from(frame.coarse), coarse);
        assert_eq!(applied.long_lines(), coarse << shift);
        assert_eq!(applied.primary(), sensor.controls().unwrap());
        assert_eq!(applied.frame_lines(), frame.lines);
        assert_eq!(
            frame.lines,
            if shift == 0 {
                1280.max(frame.coarse + 48)
            } else {
                1280
            }
        );
        assert_eq!(target(&mut b).registers().byte(0x3160), 0xb0 | shift);
        s.run(sensor.verify_imx858(&mut b, &s)).unwrap();
    }
    s.run(sensor.update(&mut b, &s, id + 1, request())).unwrap();
    let frame = target(&mut b).frame().unwrap();
    assert_eq!(
        (frame.shift, frame.auto_extend, frame.coarse, frame.lines),
        (0, false, 990, 1400)
    );
    assert_eq!(target(&mut b).violation(), None);
    s.run(sensor.stop(&mut b, &s)).unwrap();
    assert_eq!(sensor.applied(), None);
}

#[test]
fn paired_banks_hold_new_integrations_and_avoid_previous_readout() {
    let (s, mut b, mut sensor) = world(CHIP);
    let table = imx_table(true);
    let setup = imx_setup(&table, paired(1601, 799));
    s.run(sensor.start(&mut b, &s)).unwrap();
    s.run(sensor.configure(&mut b, &s, setup)).unwrap();
    s.run(sensor.verify_imx858(&mut b, &s)).unwrap();
    s.run(sensor.stream_on(&mut b, &s)).unwrap();
    for (id, a, z, lines) in [
        (0, 1608, 800, 2600),
        (1, 640, 120, 3208),
        (2, 640, 120, 2560),
        (3, 5000, 1600, 6792),
    ] {
        if id > 0 {
            s.run(sensor.update(&mut b, &s, id, paired(a, z))).unwrap();
        }
        let applied = sensor.applied().unwrap();
        let f = target(&mut b).frame().unwrap();
        assert_eq!(applied.frame_lines(), lines);
        assert_eq!(applied.long_lines(), u32::from(a));
        assert_eq!(applied.short_lines(), Some(z));
        assert_eq!(
            (f.lines, f.coarse, f.shift, f.auto_extend),
            (lines / 2, a / 2, 0, true)
        );
        assert_eq!((f.analog, f.digital), (768, 512));
        assert_eq!(
            f.secondary,
            Some(Secondary {
                coarse: z / 2,
                analog: 896,
                digital: 320
            })
        );
        assert_eq!(target(&mut b).registers().byte(0x3160), 0xb0);
        s.run(sensor.verify_imx858(&mut b, &s)).unwrap();
        assert_eq!(target(&mut b).violation(), None);
    }
    let n = target(&mut b).registers().writes().len();
    for change in [long(MAX + 3), request().into()] {
        assert_eq!(
            s.run(sensor.update(&mut b, &s, 4, change)),
            Err(Invalid::Mode.into())
        );
    }
    let mut change = paired(160, 120);
    if let Exposure::Staggered { readout, .. } = &mut change {
        *readout += 8;
    }
    assert_eq!(
        s.run(sensor.update(&mut b, &s, 4, change)),
        Err(Invalid::Mode.into())
    );
    assert_eq!(target(&mut b).registers().writes().len(), n);
    assert_eq!(sensor.last_frame(), Some(3));
    s.run(sensor.stream_off(&mut b, &s)).unwrap();
    s.run(sensor.configure(&mut b, &s, imx_setup(&imx_table(false), long(MAX + 1))))
        .unwrap();
    s.run(sensor.verify_imx858(&mut b, &s)).unwrap();
    assert!(!sensor.applied().unwrap().staggered());
}

#[test]
fn mode_marker_and_unsupported_requests_fail_before_writes() {
    let (s, mut b, mut sensor) = world(CHIP);
    s.run(sensor.start(&mut b, &s)).unwrap();
    let mut table = imx_table(false);
    for e in [
        long(0),
        long(3),
        long(MAX * 128 + 1),
        long(u32::MAX),
        paired(7, 8),
        paired(8, 3),
        paired(65534, 8),
    ] {
        assert_eq!(
            s.run(sensor.configure(&mut b, &s, imx_setup(&table, e))),
            Err(Invalid::Exposure.into())
        );
    }
    let dual = paired(656, 32);
    assert_eq!(
        s.run(sensor.configure(&mut b, &s, imx_setup(&table, dual))),
        Err(Invalid::Mode.into())
    );
    table.push(Register::new(0x318f, Width::U16).set(1));
    assert_eq!(
        s.run(sensor.configure(&mut b, &s, imx_setup(&table, long(4)))),
        Err(Invalid::Mode.into())
    );
    assert_eq!(target(&mut b).registers().writes().len(), 0);
    let normal = imx_setup(&table, dual);
    for field in 0..3 {
        let mut invalid = normal;
        match field {
            0 => invalid.mode.depth = Raw::Bits12,
            1 => invalid.mode.minimum_frame = 1800,
            _ => invalid.mode.link = Link::new(invalid.mode.link.lanes(), 64_000_000).unwrap(),
        }
        if field == 2 {
            invalid.mode.validate(CHIP).unwrap();
        }
        assert_eq!(
            s.run(sensor.configure(&mut b, &s, invalid)),
            Err(Invalid::Mode.into())
        );
    }
    let mut bad = dual;
    if let Exposure::Staggered { short, .. } = &mut bad {
        short.gain = Gain::UNITY;
    }
    assert_eq!(
        s.run(sensor.configure(&mut b, &s, imx_setup(&table, bad))),
        Err(Invalid::Gain.into())
    );
    for e in [dual, long(MAX + 1)] {
        assert!(matches!(
            e.program(Chip::Imx471, mode(Chip::Imx471), None),
            Err(Error::Unsupported(Unsupported::Control))
        ));
    }
    assert_eq!(target(&mut b).registers().writes().len(), 0);
    s.run(sensor.configure(&mut b, &s, normal)).unwrap();
    s.run(sensor.stream_on(&mut b, &s)).unwrap();
    s.run(sensor.update(&mut b, &s, 1, paired(64, 8))).unwrap();
}

#[test]
fn lost_dol_enable_blocks_adoption_and_lost_gain_is_observable() {
    let (s, mut b, mut sensor) = world(CHIP);
    s.run(sensor.start(&mut b, &s)).unwrap();
    let table = imx_table(true);
    let setup = imx_setup(&table, paired(40, 16));
    target(&mut b).inject(SensorFault::Bus(ByteFault::Discard(0x3190)));
    assert_eq!(
        s.run(sensor.configure(&mut b, &s, setup)),
        Err(Fault::Readback {
            offset: 0x3190,
            expected: 1,
            observed: 0
        }
        .into())
    );
    assert_eq!(sensor.state(), State::Failed);
    assert!(sensor.applied().is_none());
    s.run(sensor.start(&mut b, &s)).unwrap();
    s.run(sensor.configure(&mut b, &s, setup)).unwrap();
    s.run(sensor.stream_on(&mut b, &s)).unwrap();
    target(&mut b).inject(SensorFault::Bus(ByteFault::Discard(0x0219)));
    let mut change = paired(1024, 128);
    if let Exposure::Staggered { short, .. } = &mut change {
        short.gain.digital = 2048;
    }
    s.run(sensor.update(&mut b, &s, 1, change)).unwrap();
    assert_eq!(
        s.run(sensor.verify_imx858(&mut b, &s)),
        Err(Fault::Readback {
            offset: 0x0218,
            expected: 512,
            observed: 576
        }
        .into())
    );
    s.run(sensor.stream_off(&mut b, &s)).unwrap();
    let adopted = imx_setup(&[], long(60));
    assert_eq!(
        s.run(sensor.configure(&mut b, &s, adopted)),
        Err(Fault::Readback {
            offset: 0x3190,
            expected: 0,
            observed: 1
        }
        .into())
    );
}

#[test]
fn reject_every_grouped_write_keeps_the_confirmed_settings_until_recovery() {
    // Hold, auto-extension, frame, shift, two shutters, four gain fields and release.
    for k in 0..18 {
        let (s, mut b, mut sensor) = world(CHIP);
        let table = imx_table(true);
        s.run(sensor.start(&mut b, &s)).unwrap();
        s.run(sensor.configure(&mut b, &s, imx_setup(&table, paired(48, 8))))
            .unwrap();
        s.run(sensor.stream_on(&mut b, &s)).unwrap();
        let old = sensor.applied();
        target(&mut b).inject(SensorFault::Bus(ByteFault::RejectAfter(k)));
        assert!(
            s.run(sensor.update(&mut b, &s, 1, paired(1440, 96)))
                .is_err(),
            "{k}"
        );
        assert_eq!(sensor.applied(), old);
        assert_eq!(sensor.state(), State::Failed);
        s.run(sensor.stop(&mut b, &s)).unwrap();
        assert!(!target(&mut b).held());
        assert!(!target(&mut b).streaming());
    }
}

#[test]
fn paced_frame_start_advancement_wrap_and_standby_recovery() {
    let (s, mut b, mut sensor) = bring_up(CHIP);
    let bound = Bound::new(ms(4), us(200));
    assert_eq!(
        s.run(sensor.wait_frame(&mut b, &s, None, bound)),
        Err(Invalid::State.into())
    );
    s.run(sensor.stream_on(&mut b, &s)).unwrap();
    assert_eq!(
        s.run(sensor.wait_frame(&mut b, &s, None, Bound::new(ms(1), us(0)))),
        Err(Invalid::Interval.into())
    );
    target(&mut b).load(0, 5, &[255]);
    target(&mut b).inject(SensorFault::Bus(ByteFault::Change {
        at: Instant::ZERO + ms(2),
        offset: 5,
        value: 254,
    }));
    assert_eq!(s.run(sensor.wait_frame(&mut b, &s, None, bound)), Ok(254));
    assert!(matches!(
        s.run(sensor.wait_frame(&mut b, &s, Some(254), bound)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(sensor.state(), State::Streaming);
    target(&mut b).frame().unwrap();
    assert_eq!(
        s.run(sensor.wait_frame(&mut b, &s, Some(254), Bound::new(ms(0), ms(0)))),
        Ok(0)
    );
    target(&mut b).inject(SensorFault::HoldStandby(true));
    assert!(matches!(
        s.run(sensor.stream_off(&mut b, &s)),
        Err(Error::Timeout { .. })
    ));
    target(&mut b).inject(SensorFault::HoldStandby(false));
    s.run(sensor.stop(&mut b, &s)).unwrap();
    assert_eq!(target(&mut b).registers().byte(5), 255);
}

#[test]
fn packet_pairs_check_mode_geometry_and_exact_budget() {
    use Imx858Output::{PhaseGrid, PhaseRows, Short};
    let mut mode = mode(CHIP);
    mode.minimum_frame = 2560;
    let vc = 25;
    let short = Short { vc: 14 };
    for (extra, width, height) in [
        (short, 1600, 1200),
        (PhaseRows, 1600, 300),
        (PhaseGrid, 800, 600),
    ] {
        let plan = mode.imx858_outputs(vc, extra, true).unwrap();
        let [primary, second] = *plan.streams();
        assert_eq!(primary, mode.layout(vc, true).unwrap());
        assert_eq!(Raw::Bits10.word_count(width), Some(second.word_count));
        assert_eq!(second.rows, height);
        assert_eq!(second.markers, extra == short);
        if extra == short {
            assert_eq!(second.id.vc(), 14);
            assert_eq!(second.id.dt(), Raw::Bits10.dt());
        } else {
            assert_eq!(second.id.vc(), vc);
            assert_eq!(second.id.dt().bits(), 0x30);
        }
        let demand = plan
            .payload_rate(
                mode.clock_hz,
                u64::from(mode.minimum_frame) * u64::from(mode.line_clocks),
            )
            .unwrap();
        let lanes = mode.link.lanes();
        let mut limited = mode;
        limited.link = lanes.required(demand).unwrap();
        assert!(limited.imx858_outputs(vc, extra, true).is_ok());
        limited.link = Link::new(lanes, limited.link.rate() - 1).unwrap();
        limited.validate(CHIP).unwrap();
        assert_eq!(
            limited.imx858_outputs(vc, extra, true),
            Err(Invalid::Mode.into())
        );
    }
    assert_eq!(
        mode.imx858_outputs(vc, Short { vc }, false),
        Err(Invalid::Mode.into())
    );
    mode.height = 1199;
    assert_eq!(
        mode.imx858_outputs(vc, PhaseRows, false),
        Err(Invalid::Mode.into())
    );
    mode.height = 1200;
    mode.width = 1596;
    assert_eq!(
        mode.imx858_outputs(vc, PhaseGrid, false),
        Err(Invalid::Mode.into())
    );
    mode.width = 1600;
    mode.depth = Raw::Bits12;
    assert_eq!(
        mode.imx858_outputs(vc, short, false),
        Err(Invalid::Mode.into())
    );
}

#[test]
fn running_owner_does_not_relabel_phase_pixels_as_a_short_exposure() {
    let (s, mut b, mut sensor) = bring_up(CHIP);
    let short = Imx858Output::Short { vc: 2 };
    let phase = Imx858Output::PhaseRows;
    assert!(sensor.imx858_outputs(1, phase, false).is_ok());
    assert_eq!(
        sensor.imx858_outputs(1, short, false),
        Err(Invalid::Mode.into())
    );
    s.run(sensor.configure(&mut b, &s, imx_setup(&imx_table(true), paired(40, 8))))
        .unwrap();
    assert!(sensor.imx858_outputs(1, short, false).is_ok());
    assert_eq!(
        sensor.imx858_outputs(1, phase, false),
        Err(Invalid::Mode.into())
    );
}
