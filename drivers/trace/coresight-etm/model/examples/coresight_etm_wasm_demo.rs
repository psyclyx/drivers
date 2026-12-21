//! Exercise an ETE start/stop pair and resume the view after power loss.
use arm_sysreg_model::Port;
use coresight_etm::{Config, Controller, Filter, Match, Point, Scope, System};
use coresight_etm_model::{CPU, Fault, Instruction, Level, Model, ModelConfig};
use sim::{DMA_BASE, Sim};
fn main() {
    let h = Sim::new(Model::new(ModelConfig::ete()), DMA_BASE);
    let cpu = Port(hw::Window::new(h.mmio(), CPU));
    let cfg = Config {
        filter: Filter::Points {
            points: &[
                Point {
                    address: 0x1000,
                    stop: false,
                    context: Match::Any,
                },
                Point {
                    address: 0x8000,
                    stop: true,
                    context: Match::Any,
                },
            ],
            started: false,
        },
        ..Config::new(None, Scope::User)
    };
    let mut c = Controller::new(System::new(cpu), cfg);
    let emits = |pc| {
        h.with_device(|m, _| {
            m.step(Instruction {
                pc,
                level: Level::User,
                context: 0,
                vmid: 0,
            })
            .is_some()
        })
    };
    h.run(c.start(&h)).unwrap();
    assert!(!emits(0x800));
    assert!(emits(0x1000));
    h.run(c.suspend(&h)).unwrap();
    h.with_device(|m, _| m.inject(Fault::Reset));
    h.run(c.resume(&h)).unwrap();
    assert!(emits(0x2000));
    assert!(!emits(0x8000));
    h.run(c.stop(&h)).unwrap();
    println!("ETE start/stop state restored across CPU suspend");
}
