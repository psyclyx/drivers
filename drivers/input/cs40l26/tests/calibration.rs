//! Calibration clocks, sensorless measurements and volatile trim ownership.
mod common;
use cirrus_dsp::Algorithm;
use common::{Files, config, inject, input, reg, set};
use cs40l26::{
    Calibration, Controller, Error, Fault, I2cPort, Invalid, State, Unsupported, Wait,
    calibration::{
        Compensation, INDUCTANCE, Offset, Resonance,
        load::{Profile, Status, WORDS},
    },
    wire::{CALIBRATION, Trim},
};
use cs40l26_model::{
    CLIENT, Fault as Inject, ModelConfig, STREAM, bus,
    image::{self, DVL, EP, F0, LS, ROOT, VIBE, x},
};
use hw::{
    Bound,
    time::{ms, us},
};
use proptest::prelude::*;
const BAD: Error = Error::Invalid(Invalid::Control);
const BUSY: Error = Error::Invalid(Invalid::State);
const CAL: Algorithm = Algorithm {
    id: CALIBRATION,
    version: 0x0001_0123,
    ..ROOT
};
const TRIM: Trim = Trim {
    f0: Some(151 << 14),
    redc: Some(10 << 15),
    q: Some(0x7000),
};
const SHORT: Bound = Bound::new(ms(1), us(100));

#[test]
fn signed_offset_roundtrip_and_compensation_bits() {
    assert_eq!(Offset::hz(-100).unwrap().word(), 0x00e7_0000);
    assert_eq!(Offset::hz(100).unwrap().word(), 0x0019_0000);
    assert_eq!(Offset::hz(101), None);
    assert_eq!(Offset::from_word(0x00e6_ffff), None);
    let mut f = Files::app();
    let (s, mut io, mut c) = f.run();
    let shift = Offset::q14(-22_237).unwrap();
    s.run(c.set_frequency_offset(&mut io, &s, shift)).unwrap();
    assert_eq!(reg(&s, x(VIBE, 12)), 0x0100_0000 - 22_237);
    assert_eq!(s.run(c.frequency_offset(&mut io, &s)), Ok(shift));
    let comp = Compensation {
        frequency: false,
        resistance: true,
    };
    set(&s, x(VIBE, 6), 0x4e1);
    s.run(c.set_compensation(&mut io, &s, comp)).unwrap();
    assert_eq!(reg(&s, x(VIBE, 6)), 0x4e2);
    assert_eq!(s.run(c.compensation(&mut io, &s)), Ok(comp));
    s.run(c.start_stream(&mut io, &s, STREAM, |_| {})).unwrap();
    assert_eq!(
        s.run(c.set_frequency_offset(&mut io, &s, Offset::default())),
        Err(BUSY)
    );
    s.run(c.stop_stream(&mut io, &s)).unwrap();
    s.run(c.set_frequency_offset(&mut io, &s, Offset::default()))
        .unwrap();
    assert_eq!(reg(&s, x(VIBE, 12)), 0);
    set(&s, x(VIBE, 12), 0x0080_0000);
    assert_eq!(
        s.run(c.frequency_offset(&mut io, &s)),
        Err(Error::Device(Fault::Calibration))
    );
}
#[test]
fn trim_checks_before_writes_and_quarantines_partial_updates() {
    let mut f = Files::app();
    let (s, mut io, mut c) = f.run();
    let n = s.records().len();
    for trim in [
        Trim::default(),
        Trim {
            redc: Some(0),
            ..TRIM
        },
        Trim {
            q: Some(0x0080_0000),
            ..TRIM
        },
        Trim {
            f0: Some((50 << 14) - 1),
            ..TRIM
        },
    ] {
        assert_eq!(s.run(c.set_trim(&mut io, &s, trim)), Err(BAD));
    }
    assert_eq!(s.records().len(), n);
    s.run(c.set_trim(&mut io, &s, TRIM)).unwrap();
    assert_eq!(s.run(c.stored(&mut io, &s)), Ok(TRIM));
    let patch = Trim {
        redc: Some(11 << 15),
        ..Trim::default()
    };
    s.run(c.set_trim(&mut io, &s, patch)).unwrap();
    assert_eq!(
        s.run(c.stored(&mut io, &s)),
        Ok(Trim {
            redc: patch.redc,
            ..TRIM
        })
    );
    let target = x(VIBE, 4);
    inject(&s, Inject::Drop(target));
    let trim = Trim {
        f0: Some(160 << 14),
        ..TRIM
    };
    assert_eq!(
        s.run(c.set_trim(&mut io, &s, trim)),
        Err(Error::Device(Fault::Readback(target.offset)))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(
        s.run(c.start_stream(&mut io, &s, STREAM, |_| {})),
        Err(BUSY)
    );
}
#[test]
fn b2_has_no_stored_quality_word() {
    let mut f = Files::new(Algorithm {
        version: 0x000a_0010,
        ..ROOT
    });
    let (s, mut io, mut c) = f.run_with(ModelConfig {
        device: 0x0040_a270,
        revision: 0xb2,
    });
    let n = s.records().len();
    assert_eq!(
        s.run(c.set_trim(&mut io, &s, TRIM)),
        Err(Error::Unsupported(Unsupported::Feature))
    );
    assert_eq!(s.records().len(), n);
    let trim = Trim { q: None, ..TRIM };
    s.run(c.set_trim(&mut io, &s, trim)).unwrap();
    set(&s, x(VIBE, 5), u32::MAX);
    assert_eq!(s.run(c.stored(&mut io, &s)), Ok(trim));
}
#[test]
fn test_lengths_and_equalizer() {
    let mut f = Files::new(CAL);
    let (s, mut io, mut c) = f.run();
    let chirp = s.run(c.resonance(&mut io, &s)).unwrap();
    assert_eq!(
        chirp,
        Resonance::Chirp {
            span: 40 << 14,
            center: 160 << 14
        }
    );
    assert_eq!(chirp.duration(), Some(ms(937)));
    assert_eq!(s.run(c.resistance_duration(&mut io, &s)), Ok(ms(40)));
    set(&s, x(F0, 4), 0);
    assert_eq!(
        s.run(c.resonance(&mut io, &s)),
        Err(Error::Device(Fault::Calibration))
    );
    for (raw, time) in [(1, 100), (201, 201), (5000, 1800)] {
        set(&s, x(F0, 2), raw);
        assert_eq!(
            s.run(c.resonance(&mut io, &s)).unwrap().duration(),
            Some(ms(time))
        );
    }
    let peq = [1, 2, 3, 4, 0x00ff_ffff, 6];
    assert_eq!(s.run(c.set_peq(&mut io, &s, [0x0100_0000; 6])), Err(BAD));
    s.run(c.set_peq(&mut io, &s, peq)).unwrap();
    assert_eq!(reg(&s, x(DVL, 5)), 0x00ff_ffff);
    assert_eq!(s.run(c.peq(&mut io, &s)), Ok(peq));
    assert_eq!(
        s.run(c.set_compensation(&mut io, &s, Compensation::default())),
        Err(Error::Unsupported(Unsupported::Feature))
    );
}
#[test]
fn event_and_status_inductance_paths() {
    let mut f = Files::app();
    let (s, mut io, mut c) = f.run();
    assert_eq!(s.run(c.inductance(&mut io, &s)), Ok(None));
    assert_eq!(
        s.run(c.maintenance_inductance(&mut io, &s, INDUCTANCE)),
        Err(Error::Unsupported(Unsupported::Feature))
    );
    s.run(c.calibrate(&mut io, &s, Calibration::Inductance))
        .unwrap();
    assert_eq!(s.run(c.inductance(&mut io, &s)), Err(BUSY));
    s.run(c.wait(&mut io, &s, SHORT, |_| {})).unwrap();
    assert_eq!(s.run(c.inductance(&mut io, &s)), Ok(Some(0x1430)));
    let mut f = Files::new(Algorithm {
        version: 0x0027_0216,
        ..ROOT
    });
    let (s, mut io, mut c) = f.run();
    let unpaced = Bound::new(ms(8), ms(0));
    assert_eq!(
        s.run(c.maintenance_inductance(&mut io, &s, unpaced)),
        Err(BAD)
    );
    for empty in 0..=2 {
        inject(
            &s,
            Inject::Inductance {
                empty,
                value: 0x2541,
            },
        );
        let begin = s.now();
        let result = s
            .run_within(ms(30), c.maintenance_inductance(&mut io, &s, INDUCTANCE))
            .unwrap();
        assert_eq!(s.now().since(begin), ms(if empty == 0 { 8 } else { 16 }));
        if empty == 2 {
            assert!(matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: Wait::Inductance,
                    ..
                })
            ));
            assert_eq!(c.state(), State::Failed);
        } else {
            assert_eq!(result, Ok(0x2541));
            assert_eq!(c.state(), State::Ready);
        }
    }
}

fn characterized(root: Algorithm) -> Files {
    Files {
        bytes: image::characterized(root),
        algorithms: [Algorithm::EMPTY; 16],
    }
}
#[test]
fn measured_load_to_runtime_mapping() {
    let mut f = characterized(CAL);
    let (s, mut io, mut c) = f.run();
    assert_eq!(s.run(c.load_status(&mut io, &s)), Ok(Status::Running));
    assert_eq!(
        s.run(c.load_profile(&mut io, &s)),
        Err(Error::Device(Fault::Load(1)))
    );
    s.run(c.set_load_temperature(&mut io, &s, 0x3412)).unwrap();
    assert_eq!(s.run(c.load_temperature(&mut io, &s)), Ok(0x3412));
    s.run(c.calibrate(&mut io, &s, Calibration::Load)).unwrap();
    s.run(c.wait(&mut io, &s, SHORT, |_| {})).unwrap();
    let profile = s.run(c.load_profile(&mut io, &s)).unwrap();
    assert_eq!(
        profile.words(),
        &core::array::from_fn(|n| 0x1000 + n as u32)
    );
    let fields: Vec<_> = profile.fields().collect();
    assert_eq!(fields.len(), 45);
    assert_eq!(fields[26].1, &[0x101a, 0x101b]);
    assert_eq!(fields[43].1, &[0x102c, 0x102d]);
    assert_eq!(fields[44].0.measured, b"STATE_TEMPERATURE");
    assert_eq!(
        s.run(c.apply_profile(&mut io, &s, &profile)),
        Err(Error::Unsupported(Unsupported::Feature))
    );
    s.run(c.shutdown(&mut io, &s)).unwrap();
    let mut f = characterized(ROOT);
    let (s, mut io, mut c) = f.run();
    s.run(c.apply_profile(&mut io, &s, &profile)).unwrap();
    assert_eq!(reg(&s, x(EP, 0)), 0x65);
    assert_eq!(reg(&s, x(EP, 47)), 0x1000);
    assert_eq!(reg(&s, x(EP, 46)), 0x100a);
    assert_eq!(reg(&s, x(EP, 29)), 0x101a);
    assert_eq!(reg(&s, x(EP, 30)), 0x101b);
    assert_eq!(reg(&s, x(EP, 11)), 0x102c);
    assert_eq!(reg(&s, x(EP, 12)), 0x102d);
    assert_eq!(reg(&s, x(EP, 10)), 0x102e);
    assert_eq!(reg(&s, x(EP, 9)), 0);
    s.with_device(|d, _| {
        let writes = &d.device.mem.writes;
        let cfg = writes.iter().rposition(|&(r, _)| r == x(EP, 0)).unwrap();
        assert_eq!(writes.len() - cfg, 39);
        assert_eq!(writes[cfg + 1].0, x(EP, 47));
    });
}
#[test]
fn on_bad_status_or_overlapping_fields_no_profile_is_published() {
    let mut f = characterized(CAL);
    let (s, mut io, c) = f.run();
    for (n, status) in [
        (2, Status::Determinant),
        (3, Status::Roots),
        (4, Status::Saturation),
        (5, Status::Frequency),
        (8, Status::Unknown(8)),
    ] {
        set(&s, x(LS, 0), n);
        assert_eq!(s.run(c.load_status(&mut io, &s)), Ok(status));
        assert_eq!(
            s.run(c.load_profile(&mut io, &s)),
            Err(Error::Device(Fault::Load(n)))
        );
    }
    let mut invalid = [1; WORDS];
    invalid[16] = 0x0100_0000;
    assert_eq!(Profile::new(invalid), Err(BAD));
    let profile = Profile::new([1; WORDS]).unwrap();
    let mut f = characterized(ROOT);
    // Move the open-loop gain one word into the complex pole pair.
    let symbol = b"FF_SVC_OL_K";
    let pos = f
        .bytes
        .windows(symbol.len())
        .position(|w| w == symbol)
        .unwrap()
        - 9;
    assert_eq!(f.bytes[pos], 29);
    f.bytes[pos] = 30;
    let (s, mut io, mut c) = f.run();
    let n = s.records().len();
    assert_eq!(s.run(c.apply_profile(&mut io, &s, &profile)), Err(BAD));
    assert_eq!(s.records().len(), n);
    assert_eq!(c.state(), State::Ready);
}
#[test]
fn load_commit_failure_stops_playback() {
    let mut f = characterized(ROOT);
    let (s, mut io, mut c) = f.run();
    let profile = Profile::new([0x1011; WORDS]).unwrap();
    inject(&s, Inject::Drop(x(EP, 12)));
    assert_eq!(
        s.run(c.apply_profile(&mut io, &s, &profile)),
        Err(Error::Device(Fault::Readback(x(EP, 12).offset)))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(
        s.run(c.start_stream(&mut io, &s, STREAM, |_| {})),
        Err(BUSY)
    );
}
#[test]
fn cancelled_profile_requires_reset_after_reinitialization() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut adapter = bus();
    let mut c = Controller::new(config()).unwrap();
    let mut frame = [0; 68];
    let mut f = characterized(ROOT);
    {
        let mut io = I2cPort::new(&mut adapter, CLIENT, &mut frame).unwrap();
        s.run(c.start(&mut io, &s)).unwrap();
        s.run(c.boot(
            &mut io,
            &s,
            input(&f.bytes),
            &mut f.algorithms,
            &mut [0; 512],
        ))
        .unwrap();
    }
    let profile = Profile::new([1; WORDS]).unwrap();
    for transfer in [1, 3] {
        let mut fault = i2c_model::PauseAfter::new(adapter, transfer);
        let mut io = I2cPort::new(&mut fault, CLIENT, &mut frame).unwrap();
        assert!(
            hw::exec::step(core::pin::pin!(c.apply_profile(&mut io, &s, &profile))).is_pending()
        );
        if transfer == 1 {
            assert_eq!(c.state(), State::Ready);
        } else {
            assert_eq!(c.state(), State::Starting);
            assert_eq!(
                s.run(c.start_stream(&mut io, &s, STREAM, |_| {})),
                Err(BUSY)
            );
        }
        adapter = fault.into_inner();
    }
}

proptest! {
    #[test]
    fn signed_firmware_encoding(value in -3_000_000i32..3_000_000){
        if let Some(shift)=Offset::q14(value){
            prop_assert_eq!(shift.word(),value.rem_euclid(1<<24).cast_unsigned());
            prop_assert_eq!(Offset::from_word(shift.word()),Some(shift));
        }else{prop_assert!(value.unsigned_abs()>100<<14);}
    }
    #[test]
    fn chirp_duration_is_whole_hz(span in (20u32<<14)..=(120u32<<14),center in (50u32<<14)..=(511u32<<14)){
        let chirp=Resonance::Chirp{span,center};
        prop_assert_eq!(chirp.duration(),Some(ms((3750*u64::from(span/16_384))/u64::from(center/16_384))));
    }
}
