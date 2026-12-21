//! Synthetic sensor timing shared across serial controllers.
#![allow(
    dead_code,
    reason = "test binaries exercise different parts of the fixture"
)]
use camera_ctrl::{
    Chip, Register, Sensor, Width, Write,
    sensor::{Controls, Gain, Isocell, Mode, Setup},
};
use camera_ctrl_model::sensor::{ModelConfig, SensorModel};
use csi2::{Lanes, Link, Phy, Raw};
use hw::time::us;
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};

pub(crate) fn cci_config() -> qcom_cci::Config {
    use qcom_cci::{Config, Speed, Timing};
    let hz = 37_500_000;
    let mut config = Config::new(hz, [Timing::linux(hz, Speed::Fast), None]);
    config.timeouts.transfer = hw::Bound::new(hw::time::ms(2), us(10));
    config
}
pub(crate) type World = Sim<FlatRegs>;
pub(crate) const ADDRESS: Addr = Addr::new(0x28);
pub(crate) const CHIPS: [Chip; 8] = [
    Chip::Imx471,
    Chip::Imx858,
    Chip::Ov13b10,
    Chip::Ov02b10,
    Chip::Gc02m1b,
    Chip::Isocell(Isocell::S5KJN5),
    Chip::S5kgnk,
    Chip::Imx858Linear,
];
pub(crate) fn mode(chip: Chip) -> Mode {
    let lanes = match chip {
        Chip::Gc02m1b | Chip::Ov02b10 => Lanes::new(Phy::Dphy, &[0]),
        Chip::Imx858 | Chip::Imx858Linear | Chip::S5kgnk => Lanes::new(Phy::Cphy, &[1, 2, 0]),
        _ => Lanes::new(Phy::Dphy, &[0, 1, 2, 3]),
    }
    .unwrap();
    Mode {
        width: 1600,
        height: 1200,
        minimum_frame: 1280,
        depth: Raw::Bits10,
        link: Link::new(lanes, 800_000_000).unwrap(),
        line_clocks: 2200,
        clock_hz: 84_000_000,
    }
}
pub(crate) fn table(chip: Chip) -> Vec<Write> {
    let word = |addr| Register::new(addr, Width::U16);
    let byte = |addr| Register::new(addr, Width::U8);
    match chip {
        Chip::Ov02b10 => vec![byte(0xfd).set(1), byte(0x12).set(0)],
        Chip::Gc02m1b => vec![
            byte(0xfe).set(1),
            byte(0x95).set(4),
            byte(0x96).set(0xb0),
            byte(0x97).set(6),
            byte(0x98).set(0x40),
        ],
        Chip::Ov13b10 => vec![word(0x3808).set(1600), word(0x380a).set(1200)],
        _ => vec![word(0x034c).set(1600), word(0x034e).set(1200)],
    }
}
pub(crate) fn request() -> Controls {
    Controls {
        frame: 1400,
        exposure: 990,
        gain: Gain {
            analog: 2048,
            digital: 1024,
        },
    }
}
pub(crate) fn setup(chip: Chip, table: &[Write]) -> Setup<'_> {
    Setup {
        mode: mode(chip),
        table,
        settle: us(15),
        verify: chip != Chip::Ov02b10,
        controls: request(),
    }
}
pub(crate) fn world(chip: Chip) -> (World, SimI2c, Sensor) {
    let device = SensorModel::new(ModelConfig::new(chip));
    let bus = SimI2c::new(TargetBus::new().with(ADDRESS, device));
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        bus,
        Sensor::new(ADDRESS, chip).unwrap(),
    )
}
pub(crate) fn bring_up(chip: Chip) -> (World, SimI2c, Sensor) {
    let (sim, mut bus, mut sensor) = world(chip);
    sim.run(sensor.start(&mut bus, &sim)).unwrap();
    sim.run(sensor.configure(&mut bus, &sim, setup(chip, &table(chip))))
        .unwrap();
    (sim, bus, sensor)
}
pub(crate) fn target(bus: &mut SimI2c) -> &mut SensorModel {
    bus.bus.target_mut(ADDRESS).unwrap()
}

pub(crate) fn paired(long: u16, short: u16) -> camera_ctrl::sensor::Exposure {
    use camera_ctrl::sensor::{Exposure, Integration};
    Exposure::Staggered {
        readout: 2480,
        long: Integration {
            lines: long,
            gain: Gain {
                analog: 4096,
                digital: 2048,
            },
        },
        short: Integration {
            lines: short,
            gain: Gain {
                analog: 8192,
                digital: 1280,
            },
        },
    }
}
pub(crate) fn imx_table(staggered: bool) -> Vec<Write> {
    let mut list = table(Chip::Imx858);
    list.extend([
        Register::new(0x0112, Width::U16).set(0x0a0a),
        Register::new(0x0342, Width::U16).set(2200),
        Register::new(0x3190, Width::U8).set(u32::from(staggered)),
        Register::new(0x3160, Width::U8).set(0xb7),
    ]);
    list
}
pub(crate) fn imx_setup(
    table: &[Write],
    controls: camera_ctrl::sensor::Exposure,
) -> Setup<'_, camera_ctrl::sensor::Exposure> {
    let mut mode = mode(Chip::Imx858);
    if matches!(controls, camera_ctrl::sensor::Exposure::Staggered { .. }) {
        mode.minimum_frame = 2560;
    }
    Setup {
        mode,
        table,
        controls,
        verify: true,
        settle: us(10),
    }
}

pub(crate) fn delta(staggered: bool) -> [Write; 3] {
    [
        Register::new(0x0342, Width::U16).set(if staggered { 1600 } else { 2200 }),
        Register::new(0x0340, Width::U16).set(1280),
        Register::new(0x3190, Width::U8).set(u32::from(staggered)),
    ]
}
pub(crate) fn switch(
    delta: &[Write],
    staggered: bool,
) -> camera_ctrl::sensor::seamless::Request<'_> {
    use camera_ctrl::sensor::seamless::{Request, Role};
    let mut mode = mode(Chip::Imx858);
    let exposure = if staggered {
        mode.minimum_frame = 2560;
        mode.line_clocks = 1600;
        paired(384, 80)
    } else {
        request().into()
    };
    Request {
        mode,
        delta,
        exposure,
        extra: us(2000),
        role: Role::Independent,
    }
}
