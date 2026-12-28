//! The calibration memory and the DSP messages.
mod common;
use common::{Rig, device};
use tfa98xx::{
    Calibration, Error, Fault, Invalid, Unsupported, Wait,
    calibration::{resistance_message, resonance_message},
};
use tfa98xx_model::{ModelConfig, builder};

const SPEAKER: Calibration = Calibration {
    resistance: 6123,
    resonance: Some(850),
};
fn store(r: &mut Rig, v: Calibration) -> tfa98xx::Result<()> {
    r.s.run(r.c.store(&mut r.bus, &r.s, v))
}
fn load(r: &mut Rig) -> tfa98xx::Result<Option<Calibration>> {
    r.s.run(r.c.calibration(&mut r.bus, &r.s))
}
#[test]
fn stores_once() {
    let file = builder::example();
    let d = device(&file);
    for cfg in [ModelConfig::TFA9873, ModelConfig::TFA9874] {
        let mut r = Rig::ready(cfg);
        assert_eq!(load(&mut r), Ok(None));
        assert_eq!(store(&mut r, SPEAKER), Err(Error::Invalid(Invalid::State)));
        r.start(&d, 0).unwrap();
        store(&mut r, SPEAKER).unwrap();
        assert_eq!(r.amp().rows, [0, 2, 0]);
        assert_eq!(r.amp().denied, []);
        assert_eq!(load(&mut r), Ok(Some(SPEAKER)));
        // Protected again, and the same values cost no wear.
        let m = r.c.detected().unwrap().variant.map();
        assert_eq!(r.amp().field(m.open_memory.unwrap()), 0);
        assert_eq!(r.amp().regs[0xa1], 0);
        store(&mut r, SPEAKER).unwrap();
        assert_eq!(r.amp().rows.len(), 3);
        // Replace it.
        let other = Calibration {
            resistance: 5900,
            resonance: None,
        };
        store(&mut r, other).unwrap();
        assert_eq!(load(&mut r), Ok(Some(other)));
    }
}
#[test]
fn a_failure_leaves_no_calibration() {
    let file = builder::example();
    let d = device(&file);
    let mut r = Rig::ready(ModelConfig::TFA9874);
    r.start(&d, 0).unwrap();
    r.amp().ignore = Some(0xf5);
    assert_eq!(
        store(&mut r, SPEAKER),
        Err(Error::Device(Fault::Readback(0xf5)))
    );
    r.amp().ignore = None;
    r.amp().regs[0xf0] = 0;
    r.amp().busy = u32::MAX;
    assert!(matches!(
        store(&mut r, SPEAKER),
        Err(Error::Timeout {
            waiting_for: Wait::Memory,
            ..
        })
    ));
    assert_eq!(load(&mut r), Ok(None));
    r.amp().bit_clock = false;
    assert_eq!(store(&mut r, SPEAKER), Err(Error::Invalid(Invalid::State)));
    for bad in [
        Calibration {
            resistance: 0,
            ..SPEAKER
        },
        Calibration {
            resonance: Some(1323),
            ..SPEAKER
        },
    ] {
        assert_eq!(
            store(&mut r, bad),
            Err(Error::Invalid(Invalid::Calibration))
        );
    }
}
#[test]
fn factory_trimmed_part_has_no_memory() {
    let mut r = Rig::ready(ModelConfig::TFA9865);
    let e = Error::Unsupported(Unsupported::CalibrationMemory);
    assert_eq!(load(&mut r), Err(e));
}
#[test]
fn messages() {
    // 6.0 and 6.5 ohms in 16.16, 850 Hz in units of 1/2048.
    assert_eq!(
        resistance_message([6000, 6500]),
        [0, 0x81, 5, 6, 0, 0, 6, 0x80, 0]
    );
    assert_eq!(resonance_message(850), [0, 0x81, 0x1c, 0x1a, 0x90, 0]);
    assert_eq!(resistance_message([u16::MAX; 2])[3], 0x41);
}
