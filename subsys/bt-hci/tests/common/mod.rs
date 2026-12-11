//! Shared scaffolding: a simulated controller behind the direct model
//! transport (wrapped in the model crate's `Harness`), the shortened
//! bounds the fault tests use, and bring-up.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use bt_hci::{Config, Timeouts};
use bt_hci_model::{BtHciModel, Harness, ModelConfig, ModelTransport};
use hw::Bound;
pub use hw::time::{ms, us};
use sim::Sim;

pub type BSim = Sim<BtHciModel>;
pub type Hci = Harness<ModelTransport>;

/// Linux's bounds with the long ones shortened (virtual time anyway; this
/// keeps fault tests to few iterations).
pub fn fast() -> Timeouts {
    let b = |limit: Duration| Bound::new(limit, us(200));
    Timeouts {
        cmd: b(ms(50)),
        ncmd: b(ms(80)),
        acl_conn: b(ms(500)),
        le_conn: b(ms(500)),
        disconn: b(ms(50)),
        ..Timeouts::LINUX
    }
}

/// A controller built from `model` with Linux's configuration.
pub fn world(model: ModelConfig) -> (BSim, Hci) {
    world_with(model, Config::LINUX)
}

/// A controller built from `model` with `cfg`.
#[allow(clippy::large_types_passed_by_value)] // the shared `world_with(ModelConfig, Config)` shape
pub fn world_with(model: ModelConfig, cfg: Config) -> (BSim, Hci) {
    let (sim, x) = ModelTransport::world(model);
    (sim, Harness::new(x, cfg))
}

/// `world_with` and bring-up.
#[allow(clippy::large_types_passed_by_value)]
pub fn bring_up(model: ModelConfig, cfg: Config) -> (BSim, Hci) {
    let (sim, mut hci) = world_with(model, cfg);
    sim.run(hci.up(&sim)).expect("bring-up");
    (sim, hci)
}

/// The opcodes the controller saw, as raw values.
pub fn opcodes(hci: &Hci) -> Vec<u16> {
    hci.transport()
        .with(|c| c.commands.iter().map(|o| o.0).collect())
}
