//! Shared scaffolding: a simulated controller behind the direct model
//! transport, the shortened bounds the fault tests use, and bring-up.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use pure_bt_hci::{Config, Controller, Timeouts};
use pure_bt_hci_model::{BtHciModel, ModelConfig, ModelTransport};
use pure_sim::Sim;

pub type BSim = Sim<BtHciModel>;
pub type Hci = Controller<ModelTransport>;

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// Linux's bounds with the long ones shortened (virtual time anyway; this
/// keeps fault tests to few iterations).
pub fn fast() -> Timeouts {
    Timeouts {
        cmd: ms(50),
        ncmd: ms(80),
        acl_conn: ms(500),
        le_conn: ms(500),
        disconn: ms(50),
        event_poll: Duration::from_micros(200),
        ..Timeouts::LINUX
    }
}

/// A controller built from `model` with Linux's configuration.
pub fn world(model: ModelConfig) -> (BSim, Hci) {
    world_with(model, Config::LINUX)
}

/// A controller built from `model` with `cfg`.
pub fn world_with(model: ModelConfig, cfg: Config) -> (BSim, Hci) {
    let (sim, x) = ModelTransport::world(model);
    (sim, Controller::new(x, cfg))
}

/// `world_with` and bring-up.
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
