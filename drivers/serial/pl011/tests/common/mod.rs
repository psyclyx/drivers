//! Shared scaffolding: a simulated PL011 and a driver attached to it.
#![allow(dead_code, unreachable_pub)]

use hw::Bound;
use pl011::{Config, LineControl, Port, Timeouts};
use pl011_model::{ModelConfig, Pl011Model, Variant};
use sim::{DMA_BASE, Sim, SimMmio};

#[allow(unused_imports)]
pub use hw::time::{ms, us};

pub type S = Sim<Pl011Model>;
pub type P = Port<SimMmio<Pl011Model>>;

/// QEMU `virt`: 24 MHz reference clock.
pub const UARTCLK: u32 = 24_000_000;

/// The PeriphID path a probe without a firmware-supplied id takes: the id
/// read from the page, then the `pl011_ids[]` row.
pub fn probe_config(regs: &impl hw::Mmio, uartclk: u32) -> pl011::Result<Config> {
    Config::for_amba_checked(hw::AmbaId::identify(regs)?, uartclk)
}

/// Linux's bounds shortened so fault tests run fast in virtual time.
pub fn fast() -> Timeouts {
    Timeouts {
        tx_drain: Bound::new(ms(20), us(10)),
    }
}

/// A simulation around a model of `variant`, with the driver attached
/// through [`probe_config`] (the PeriphID path).
pub fn world(variant: Variant) -> (S, P) {
    let model = ModelConfig {
        variant,
        ..ModelConfig::default()
    };
    world_with(model, config_for(model))
}

/// The driver's configuration for `model`, read from its `PeriphID`
/// registers ([`probe_config`]), with [`fast`] bounds.
pub fn config_for(model: ModelConfig) -> Config {
    let sim = Sim::new(Pl011Model::new(model), DMA_BASE);
    Config {
        timeouts: fast(),
        ..probe_config(&sim.mmio(), model.uartclk).expect("a PL011 PeriphID")
    }
}

/// A simulation around a model built from `model`, with the driver
/// attached under `config`.
pub fn world_with(model: ModelConfig, config: Config) -> (S, P) {
    let sim = Sim::new(Pl011Model::new(model), DMA_BASE);
    let port = Port::new(sim.mmio(), config).expect("port attaches");
    (sim, port)
}

/// `pl011_startup` + `pl011_set_termios(115200 8N1)`.
pub fn bring_up(port: &mut P) -> u32 {
    port.startup();
    port.set_line(115_200, LineControl::N8_1, false)
        .expect("115200")
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
