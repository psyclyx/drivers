//! Session, memory and lifecycle invariants.
use crate::{Config, Controller, Model, Session, Stream};
use q6::{Id, memory::Region};
#[kani::proof]
fn block_is_inside_its_allocation() {
    let region = Region {
        address: kani::any(),
        bytes: kani::any(),
    };
    let offset: u32 = kani::any();
    let len: u32 = kani::any();
    if let Some(data) = region.subrange(offset, len) {
        assert_ne!(len, 0);
        assert!(region.contains(data));
        assert_eq!(data.address, region.address + u64::from(offset));
        assert_eq!(data.bytes, len);
        assert!(offset + len <= region.bytes);
    }
}
#[kani::proof]
#[kani::unwind(10)]
fn model_belongs_to_an_open_stage() {
    let mut scratch = [0; 28];
    let mut c = Controller::control_only(Config::LINUX, &mut scratch).unwrap();
    let s = Session::new(1).unwrap();
    let stages: u8 = kani::any();
    kani::assume(stages <= 2);
    let legacy: bool = kani::any();
    *c.stream_mut(s) = Stream {
        stages,
        legacy,
        ..Stream::CLOSED
    };
    let stage: u8 = kani::any();
    let graph = Model::Graph {
        stage,
        register: Id::new(1, 2),
        deregister: Id::new(1, 3),
        id: kani::any(),
    };
    assert_eq!(c.can_add(s, graph).is_ok(), stage < stages && !legacy);
    assert_eq!(c.can_add(s, Model::Wakeup).is_ok(), legacy && stages > 0);
}
#[kani::proof]
fn parameter_layout_and_instance_negotiation() {
    let instances: bool = kani::any();
    let legacy: bool = kani::any();
    let config = Config {
        layout: if instances {
            q6::Layout::Instances
        } else {
            q6::Layout::Legacy
        },
        ..Config::LINUX
    };
    let wire = config.parameters(legacy);
    assert_eq!(wire.bytes() == 16, instances);
    assert_eq!(wire == q6::lsm::Layout::V1, !instances && legacy);
    assert_eq!(wire == q6::lsm::Layout::V2, !instances && !legacy);
}
