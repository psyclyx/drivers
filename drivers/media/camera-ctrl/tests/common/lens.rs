//! Synthetic optics on a single camera-control adapter.
#![allow(dead_code, reason = "test binaries use different controllers")]
use camera_ctrl::{Actuator, Config, Width, actuator::Travel, lc898128::Controller};
use camera_ctrl_model::lens::{Chip, LensModel, ModelConfig};
use hw::{Bound, time::ms};
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};

pub(crate) const AF: Addr = Addr::new(0x30);
pub(crate) const DSP: Addr = Addr::new(0x32);
pub(crate) const MOTION: Travel = Travel {
    minimum: 100,
    maximum: 920,
    park: 250,
    step: 80,
    settle: ms(2),
};
pub(crate) const fn fast() -> Bound {
    Bound::new(ms(3), ms(1))
}
pub(crate) const SEM: Config<Addr> = Config::new(AF, Width::U16, Width::U8);
pub(crate) const AK: Config<Addr> = Config::new(AF, Width::U8, Width::U8);
pub(crate) const OIS: Config<Addr> = Config::new(DSP, Width::U16, Width::U32);
pub(crate) fn drive() -> Actuator<Addr> {
    Actuator::sem1215s(SEM, MOTION, fast()).unwrap()
}
pub(crate) fn stabilizer() -> Controller {
    Controller::new(OIS, fast()).unwrap()
}

pub(crate) fn model(chip: Chip) -> LensModel {
    let mut lens = LensModel::new(ModelConfig::new(chip));
    match chip {
        Chip::Ak737x => {
            lens.load(0x4a, &[0x13]);
            lens.load(0x84, &[0xab, 0xcd]);
            lens.load(0x8e, &[0x12, 0x98, 0x56]);
        }
        Chip::Sem1215s | Chip::Sem1217s => lens.load(0x1008, &0x0123_4567_u32.to_le_bytes()),
        Chip::Lc898128 => {
            lens.load(0x8000, &[11, 12, 13, 14, 21, 22, 23, 24]);
            lens.load(0x8064, &[0xff, 0xff, 0xff, 0x80, 0, 0, 1, 2]);
        }
    }
    lens
}
pub(crate) fn world(af: Chip) -> (Sim<FlatRegs>, SimI2c) {
    let bus = TargetBus::new()
        .with(AF, model(af))
        .with(DSP, model(Chip::Lc898128));
    (Sim::new(FlatRegs::new(0), DMA_BASE), SimI2c::new(bus))
}
pub(crate) fn lens(b: &mut SimI2c) -> &mut LensModel {
    b.bus.target_mut(AF).unwrap()
}
pub(crate) fn dsp(b: &mut SimI2c) -> &mut LensModel {
    b.bus.target_mut(DSP).unwrap()
}
