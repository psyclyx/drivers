//! Bind a sensor, load synthetic geometry, read its defect table and
//! change exposure at a frame boundary under WASI.
use camera_ctrl::{
    Chip, Register, Sensor, Width,
    sensor::{
        Controls, Defects, Exposure, Gain, Integration, Mode, Setup,
        seamless::{Request, Role},
    },
};
use camera_ctrl_model::sensor::{ModelConfig, SensorModel};
use csi2::{Lanes, Link, PacketId, Phy, Raw, frame::Layout};
use hw::time::ms;
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};

fn main() {
    let addr = Addr::new(0x36);
    let chip = Chip::Imx471;
    let mut target = SensorModel::new(ModelConfig::new(chip));
    target.defects(&[(14, 27)], &[(21, 98), (725, 2)]);
    let mut b = SimI2c::new(TargetBus::new().with(addr, target));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut sensor = Sensor::new(addr, chip).unwrap();
    let id = s.run(sensor.start(&mut b, &s)).unwrap();
    let mut defects = Defects::new();
    s.run(sensor.defects(&mut b, &s, &mut defects)).unwrap();
    let mode = Mode {
        width: 1920,
        height: 1080,
        minimum_frame: 1125,
        clock_hz: 74_250_000,
        line_clocks: 2200,
        link: Link::new(Lanes::new(Phy::Dphy, &[0, 1]).unwrap(), 800_000_000).unwrap(),
        depth: Raw::Bits10,
    };
    let table = [
        Register::new(0x034c, Width::U16).set(mode.width.into()),
        Register::new(0x034e, Width::U16).set(mode.height.into()),
    ];
    let setup = Setup {
        mode,
        table: &table,
        settle: ms(1),
        verify: true,
        controls: Controls::timed(chip, mode, ms(34), ms(10), Gain::UNITY).unwrap(),
    };
    s.run(sensor.configure(&mut b, &s, setup)).unwrap();
    s.run(sensor.stream_on(&mut b, &s)).unwrap();
    let next = Controls::timed(chip, mode, ms(34), ms(16), Gain::UNITY).unwrap();
    s.run(sensor.update(&mut b, &s, 1, next)).unwrap();
    let frame = b
        .bus
        .target_mut::<SensorModel>(addr)
        .unwrap()
        .frame()
        .unwrap();
    let mut raw = [0; 2400];
    frame.row(mode.depth, 1, &mut [0; 1920], &mut raw).unwrap();
    assert_eq!(frame.coarse, next.exposure);
    assert_eq!(mode.word_count(), Some(raw.len() as u16));
    s.run(sensor.stop(&mut b, &s)).unwrap();
    println!(
        "ID {id:04X}, {} defects, {}x{}, {} lines integration, {} B per line",
        defects.fd().len() + defects.single().len(),
        frame.width,
        frame.height,
        frame.coarse,
        raw.len()
    );

    let chip = Chip::S5kgnk;
    let target = SensorModel::new(ModelConfig::new(chip));
    let mut b = SimI2c::new(TargetBus::new().with(addr, target));
    let mut sensor = Sensor::new(addr, chip).unwrap();
    let binned = Mode {
        link: Link::new(Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap(), 700_000_000).unwrap(),
        ..mode
    };
    let primary = binned
        .delivered(0, binned.width + 8, binned.height + 8, false)
        .unwrap();
    let auxiliary = Layout {
        rows: primary.rows / 4,
        id: PacketId::new(1, binned.depth.dt()).unwrap(),
        ..primary
    };
    let group = binned.outputs(chip, [primary, auxiliary]).unwrap();
    let id = s.run(sensor.start(&mut b, &s)).unwrap();
    s.run(sensor.configure(
        &mut b,
        &s,
        Setup {
            mode: binned,
            ..setup
        },
    ))
    .unwrap();
    s.run(sensor.stream_on(&mut b, &s)).unwrap();
    let gain = Gain {
        analog: 3072,
        digital: 1024,
    };
    let update = Controls::timed(chip, binned, ms(20), ms(12), gain).unwrap();
    s.run(sensor.update(&mut b, &s, 1, update)).unwrap();
    let frame = b
        .bus
        .target_mut::<SensorModel>(addr)
        .unwrap()
        .frame()
        .unwrap();
    assert_eq!(
        (frame.lines, frame.coarse, frame.analog),
        (update.frame, update.exposure, 96)
    );
    s.run(sensor.stop(&mut b, &s)).unwrap();
    println!(
        "ID {id:04X}, {} lines, analogue code {}, {} B including sideband",
        frame.lines,
        frame.analog,
        group.encoded_bytes()
    );

    let chip = Chip::Imx858;
    let target = SensorModel::new(ModelConfig::new(chip));
    let mut b = SimI2c::new(TargetBus::new().with(addr, target));
    let mut sensor = Sensor::new(addr, chip).unwrap();
    let lines = mode.lines32(ms(2500)).unwrap();
    let word = |a| Register::new(a, Width::U16);
    let table = [
        table[0],
        table[1],
        word(0x0112).set(0x0a0a),
        word(0x0342).set(mode.line_clocks),
    ];
    let setup = Setup {
        mode,
        table: &table,
        settle: ms(1),
        verify: true,
        controls: Exposure::Long {
            lines,
            gain: Gain::minimum(chip),
        },
    };
    s.run(sensor.start(&mut b, &s)).unwrap();
    s.run(sensor.configure(&mut b, &s, setup)).unwrap();
    s.run(sensor.stream_on(&mut b, &s)).unwrap();
    let f = b
        .bus
        .target_mut::<SensorModel>(addr)
        .unwrap()
        .frame()
        .unwrap();
    let applied = sensor.applied().unwrap();
    assert_eq!(u32::from(f.coarse) << f.shift, applied.long_lines());
    assert!(f.auto_extend && applied.long_lines() >= lines);
    println!(
        "Long exposure {} lines, coarse {} shift {}",
        applied.long_lines(),
        f.coarse,
        f.shift
    );
    let gain = Gain::minimum(chip);
    let normal = Controls {
        frame: mode.minimum_frame,
        exposure: 256,
        gain,
    };
    s.run(sensor.update(&mut b, &s, 1, normal)).unwrap();
    let delta = [
        word(0x0342).set(2000),
        word(0x0340).set(1152),
        Register::new(0x3190, Width::U8).set(1),
    ];
    let mut change = sensor
        .seamless(Request {
            mode: Mode {
                line_clocks: 2000,
                minimum_frame: 2304,
                ..mode
            },
            delta: &delta,
            extra: ms(2),
            role: Role::Independent,
            exposure: Exposure::Staggered {
                readout: 2210,
                long: Integration { lines: 600, gain },
                short: Integration { lines: 80, gain },
            },
        })
        .unwrap();
    s.run(change.extend(&mut b, &s, 2)).unwrap();
    b.bus
        .target_mut::<SensorModel>(addr)
        .unwrap()
        .frame()
        .unwrap();
    s.run(change.switch(&mut b, &s, 3)).unwrap();
    let pair = b
        .bus
        .target_mut::<SensorModel>(addr)
        .unwrap()
        .frame()
        .unwrap();
    s.run(change.complete(&mut b, &s, 4)).unwrap();
    println!(
        "Switched to {} and {} lines without stream-off",
        2 * pair.coarse,
        2 * pair.secondary.unwrap().coarse
    );
    s.run(sensor.stop(&mut b, &s)).unwrap();
}
