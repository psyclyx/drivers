//! Dynamic boost tuning and checked open-waveform capacity.
mod common;
use cirrus_dsp::Algorithm;
use common::{Files, inject, reg, set};
use cs40l26::{Error, Fault, Invalid, State, Wave, dbc::Tuning, effects::OpenSpace};
use cs40l26_model::{
    Fault as Inject, ModelConfig,
    image::{EXT, ROOT, VIBE, x},
};

const CONTROLS: Tuning = Tuning {
    release: Some(8_384_414),
    rise: Some(1_432_204),
    fall: Some(750_193),
    threshold: Some(839),
    holdoff_ms: Some(10),
};
const BAD: Error = Error::Invalid(Invalid::Control);
const WAVE: [u8; 16] = [0, 0, 0, 12, 0, 0, 0, 3, 0, 0, 0, 1, 0, 0, 1, 0];

#[test]
fn both_extension_layouts_preserve_svc_and_loop() {
    for (ext, revision, device, version) in [
        (EXT, 0xb0, 0x0040_a260, ROOT.version),
        (ROOT, 0xb2, 0x0040_a270, 0x000a_0010),
    ] {
        let mut f = Files::new(Algorithm { version, ..ROOT });
        let (s, mut io, mut c) = f.run_with(ModelConfig { revision, device });
        set(&s, x(ext, 2), 0x25);
        assert!(!s.run(c.dbc_enabled(&mut io, &s)).unwrap());
        s.run(c.set_dbc(&mut io, &s, CONTROLS, true)).unwrap();
        assert_eq!(reg(&s, x(ext, 2)), 0x27);
        assert!(s.run(c.dbc_enabled(&mut io, &s)).unwrap());
        for (offset, expected) in [8_384_414, 1_432_204, 750_193, 839, 10]
            .into_iter()
            .enumerate()
        {
            assert_eq!(reg(&s, x(ext, 8 + offset)), expected);
        }
        let tuning = Tuning {
            holdoff_ms: Some(1000),
            ..Tuning::default()
        };
        s.run(c.set_dbc(&mut io, &s, tuning, false)).unwrap();
        assert_eq!(reg(&s, x(ext, 2)), 0x25);
        assert_eq!(reg(&s, x(ext, 8)), 8_384_414);
        assert_eq!(reg(&s, x(ext, 12)), 1000);
    }
}
#[test]
fn bounds_and_partial_update() {
    let mut f = Files::app();
    let (s, mut io, mut c) = f.run();
    let before = s.records().len();
    for bad in [
        Tuning {
            release: Some(8_384_413),
            ..CONTROLS
        },
        Tuning {
            rise: Some(1_432_203),
            ..CONTROLS
        },
        Tuning {
            fall: Some(750_192),
            ..CONTROLS
        },
        Tuning {
            threshold: Some(838),
            ..CONTROLS
        },
        Tuning {
            rise: Some(0x0080_0000),
            ..CONTROLS
        },
        Tuning {
            holdoff_ms: Some(9),
            ..CONTROLS
        },
        Tuning {
            holdoff_ms: Some(1001),
            ..CONTROLS
        },
    ] {
        assert_eq!(s.run(c.set_dbc(&mut io, &s, bad, true)), Err(BAD));
    }
    assert_eq!(before, s.records().len());
    inject(&s, Inject::Drop(x(EXT, 11)));
    assert_eq!(
        s.run(c.set_dbc(&mut io, &s, CONTROLS, true)),
        Err(Error::Device(Fault::Readback(x(EXT, 11).offset)))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(reg(&s, x(EXT, 2)) & 2, 0);
}
#[test]
fn open_capacity_accounts_for_headers_and_trigger_slots() {
    let mut f = Files::app();
    let (s, mut io, mut c) = f.run();
    let empty = s.run(c.open_space(&mut io, &s)).unwrap();
    assert_eq!(
        empty,
        OpenSpace {
            entries: 0,
            used_bytes: 0,
            free_bytes: 800
        }
    );
    assert!(empty.fits(800));
    assert!(!empty.fits(804));
    assert!(!empty.fits(15));
    for index in 0..17 {
        assert_eq!(s.run(c.upload(&mut io, &s, &WAVE)), Ok(Wave::Open(index)));
    }
    let full = s.run(c.open_space(&mut io, &s)).unwrap();
    assert_eq!(
        full,
        OpenSpace {
            entries: 17,
            used_bytes: 272,
            free_bytes: 528
        }
    );
    assert!(!full.fits(16));
    assert_eq!(
        s.run(c.upload(&mut io, &s, &WAVE)),
        Err(Error::Invalid(Invalid::Space))
    );
    s.run(c.erase(&mut io, &s, 3)).unwrap();
    assert!(s.run(c.open_space(&mut io, &s)).unwrap().fits(16));
}
#[test]
fn open_writes_stay_above_the_table_base_and_within_x_ram() {
    let mut f = Files::app();
    let (s, mut io, mut c) = f.run();
    for (cursor, remaining) in [
        (0, 4),
        (47, 20),
        (48, 433),
        (48, u32::MAX - 1),
        (u32::MAX - 1, 4),
    ] {
        set(&s, x(VIBE, 9), cursor);
        set(&s, x(VIBE, 10), remaining);
        let initial = s.with_device(|d, _| d.device.mem.writes.len());
        assert_eq!(s.run(c.open_space(&mut io, &s)), Err(BAD));
        assert_eq!(s.run(c.upload(&mut io, &s, &WAVE)), Err(BAD));
        assert_eq!(s.with_device(|d, _| d.device.mem.writes.len()), initial);
    }
}
