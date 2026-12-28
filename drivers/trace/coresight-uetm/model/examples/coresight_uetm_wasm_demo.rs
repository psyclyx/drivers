//! Find, load and run the monitor of one core.
use coresight::TraceId;
use coresight_uetm::{Controller, Place, Program, State, find};
use coresight_uetm_model::{Model, Scmi};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut fw = Scmi::canoe();
    let place = Place::Core {
        cluster: 1,
        core: 0,
    };
    let unit = s.run(find(&mut fw, place)).unwrap();
    let mut c = Controller::new(s.mmio(), 4096, unit).unwrap();
    let id = TraceId::new(0x21).unwrap();
    c.load(&s, id, &Program::default()).unwrap();
    s.run(c.start(&s, &mut fw)).unwrap();
    assert_eq!(fw.running, [unit.index]);
    s.run(c.stop(&s, &mut fw)).unwrap();
    assert_eq!(c.state(), State::Idle);
    println!("Monitor {} traced core 0 of cluster 1", unit.index);
}
