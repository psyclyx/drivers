//! LWIS framing under one chip-select assertion.
use camera_ctrl::{
    Addressing, Buffers, Command, Config, Controller, Error, Fault, Invalid, Unsupported, Width,
};
use camera_ctrl_model::{CameraModel, ModelConfig};
use sim::{DMA_BASE, FlatRegs, Sim};
use spi::{Client, Mode};
use spi_model::{SimSpi, TargetBus};
const CS: Client = Client {
    cs: 4,
    max_hz: 12_000_000,
    mode: Mode::Mode3,
};

#[test]
fn sixteen_bit_spi_write_marker_and_zero_fill_reads() {
    let model = CameraModel::new(ModelConfig::default());
    let mut bus = SimSpi::new(TargetBus::default().with(CS.cs, model));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let cfg = Config::new(CS, Width::U16, Width::U32);
    let mut c = Controller::new(cfg).unwrap();
    s.run(c.start(&mut bus, &s)).unwrap();
    let reg = cfg.reg(0x7248);
    s.run(c.write(&mut bus, &s, reg.set(0x0102_fffe))).unwrap();
    assert_eq!(s.run(c.read(&mut bus, &s, reg)), Ok(0x0102_fffe));
    assert_eq!(
        s.run(c.read(&mut bus, &s, cfg.reg(0x8040))),
        Err(Invalid::Offset(0x8040).into())
    );
    assert_eq!(
        bus.bus.messages,
        [
            (4, vec![0xf2, 0x48, 1, 2, 0xff, 0xfe]),
            (4, vec![0x72, 0x48, 0, 0, 0, 0])
        ]
    );
    assert_eq!(bus.bus.active(), None);
    assert!(matches!(
        Controller::new(Config::new(CS, Width::U24, Width::U8)),
        Err(Error::Unsupported(Unsupported::SpiWidth))
    ));
}

#[test]
fn eight_bit_spi_batch_and_adapter_error_recovery() {
    let model = CameraModel::new(ModelConfig {
        offset: Width::U8,
        ..ModelConfig::default()
    });
    let mut bus = SimSpi::new(TargetBus::default().with(CS.cs, model));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut cfg = Config::new(CS, Width::U8, Width::U8);
    cfg.write_limit = 2;
    let mut c = Controller::new(cfg).unwrap();
    let list = [Command::WriteBatch {
        offset: 0x10,
        bytes: &[1, 2, 3],
        addressing: Addressing::Linear,
    }];
    s.run(c.start(&mut bus, &s)).unwrap();
    s.run(c.execute(
        &mut bus,
        &s,
        &list,
        Buffers {
            output: &mut [],
            scratch: &mut [0; 3],
        },
    ))
    .unwrap();
    assert_eq!(
        bus.bus.messages,
        [(4, vec![0x90, 1, 2]), (4, vec![0x92, 3])]
    );
    bus.inject(spi_model::Fault::FailAfter(1));
    assert_eq!(
        s.run(c.read(&mut bus, &s, cfg.reg(0x10))),
        Err(Fault::Spi(hw::error::Kind::Device).into())
    );
    assert_eq!(bus.bus.active(), None);
    s.run(c.start(&mut bus, &s)).unwrap();
    assert_eq!(s.run(c.read(&mut bus, &s, cfg.reg(0x12))), Ok(3));
    bus.vanish();
    assert_eq!(
        s.run(c.write(&mut bus, &s, cfg.reg(0).set(1))),
        Err(Error::Gone)
    );
}
