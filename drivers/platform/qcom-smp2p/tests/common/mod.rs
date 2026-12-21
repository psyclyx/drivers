//! Local state/control pair for protocol tests.
use qcom_smp2p::{Edges, Entry, Name};
use qcom_smp2p_model::{ModelConfig, fixture::World};

pub(crate) fn world() -> World {
    world_with(ModelConfig::default())
}

pub(crate) fn world_with(cfg: ModelConfig) -> World {
    World::new(
        cfg,
        Name::new(b"state").unwrap(),
        Edges::both(0x0f),
        &[Entry::new(b"control", 0x10).unwrap()],
    )
}
