//! Simulated group hold, per-frame controls and readback.
use camera_ctrl::{Buffers, Command, Config, Controller, Frame, Gate, Register, Width};
use camera_ctrl_model::{CameraModel, ModelConfig};
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};
fn gate(reg: Register) -> Gate {
    Gate {
        enable: reg.set(1),
        release: reg.set(0),
    }
}
fn main() {
    let a = Addr::new(0x32);
    let cfg = Config::new(a, Width::U16, Width::U8);
    let mut c = Controller::new(cfg).unwrap();
    let target = CameraModel::new(ModelConfig::default());
    let mut bus = SimI2c::new(TargetBus::new().with(a, target));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    s.run(async {
        c.start(&mut bus, &s).await.unwrap();
        c.stream_on(&mut bus, &s, gate(cfg.reg(0x10)))
            .await
            .unwrap();
        let exposure = Register::new(0x80, Width::U16);
        let frame = Frame {
            id: 10,
            hold: Some(gate(cfg.reg(0x20))),
            commands: &[Command::Write(exposure.set(2000))],
        };
        c.apply_frame(&mut bus, &s, frame, Buffers::empty())
            .await
            .unwrap();
        assert_eq!(c.read(&mut bus, &s, exposure).await.unwrap(), 2000);
        c.stop(&mut bus, &s).await.unwrap();
    });
    println!("camera-ctrl simulated exposure update and stream release");
}
