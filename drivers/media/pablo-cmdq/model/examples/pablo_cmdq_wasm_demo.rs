//! Program a two-frame register image through the common C-loader.
use hw::Reg;
use pablo_cmdq::{Config, Controller, Frame, Masks, Timeouts, Write, regs};
use pablo_cmdq_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};
fn main() {
    let hw = ModelConfig::default();
    let s = Sim::new(Model::new(hw), DMA_BASE);
    let cfg = Config {
        version: hw.version,
        enabled: Masks {
            pipeline: 0x3fff_ffff,
            auxiliary: 1,
            command: 255,
        },
        fatal: Masks {
            pipeline: regs::ERRORS,
            auxiliary: 1,
            command: 0xfd,
        },
        groups: regs::ALL_GROUPS,
        max_frames: 2,
        addressing: Some(hw.addressing),
        loader_gate: None,
        vertical_blank: true,
        auto_clock: false,
        timeouts: Timeouts::LINUX,
    };
    let buf = s.alloc(320, 64);
    s.with_device(|m, _| m.map_loader(&buf));
    let mut owner = Controller::with_loader(s.mmio(), buf, hw.register_base, cfg).unwrap();
    s.run(owner.start(&s)).unwrap();
    let program = [
        Write::One(Reg::new(0x2300), 98),
        Write::Consecutive(Reg::new(0x2400), &[1; 32]),
    ];
    let burst = Frame {
        count: 2,
        ..Frame::single(75)
    };
    owner.submit(&s, burst, &program[..]).unwrap();
    let done = s.run(owner.wait(&s)).unwrap();
    let writes = s.with_device(|m, _| m.engine().writes.len());
    assert_eq!(writes, 66);
    println!(
        "Pablo frame {} ran {} indices and {writes} IP writes",
        done.frame.id, done.frame.count
    );
    s.run(owner.stop(&s)).unwrap();
}
