//! Shared scaffolding: a simulated PL011 and a driver attached to it.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use pure_pl011::{Config, LineControl, Port, Timeouts};
use pure_pl011_model::{ModelConfig, Pl011Model, Variant};
use pure_sim::{BusAddr, Sim, SimMmio};

pub type S = Sim<Pl011Model>;
pub type P = Port<SimMmio<Pl011Model>>;

/// QEMU `virt`: 24 MHz reference clock.
pub const UARTCLK: u32 = 24_000_000;

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}
pub fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}

/// Linux's bounds shortened so fault tests run fast in virtual time.
pub fn fast() -> Timeouts {
    Timeouts {
        tx_drain: ms(20),
        tx_drain_poll: us(10),
    }
}

/// A simulation around a model of `variant`, with the driver attached
/// through `Config::for_regs` (the PeriphID path).
pub fn world(variant: Variant) -> (S, P) {
    world_with(ModelConfig {
        variant,
        ..ModelConfig::default()
    })
}

pub fn world_with(cfg: ModelConfig) -> (S, P) {
    let sim = Sim::new(Pl011Model::new(cfg), BusAddr(0x1000_0000));
    let mut config = Config::for_regs(&sim.mmio(), cfg.uartclk).expect("a PL011 PeriphID");
    config.timeouts = fast();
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
pub use pure_sim::trace::{count_writes, find_write, writes};
