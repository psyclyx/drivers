//! Shared scaffolding for the scenario tests: a simulated PCH SPI
//! controller with a 16 MiB flash behind it, attached with Linux's
//! configuration for an Alder Lake-P PCH (writes enabled), and the
//! bring-up every test starts from.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use hw::{Bound, PciId, PciKey};
use intel_spi::{Config, Controller, Partition, Timeouts};
use intel_spi_model::{IntelSpiModel, ModelConfig, SpiConfig};
use sim::{DMA_BASE, Sim, SimMmio};

pub type S = Sim<IntelSpiModel>;
pub type Spi = Controller<SimMmio<IntelSpiModel>>;

/// Alder Lake-P's SPI flash function (`cnl_info`).
pub const ADL_SPI: PciId = PciId::new(0x8086, 0x51a4);
/// Where the BIOS region starts in the default model.
pub const BIOS: u64 = 0x10_0000;

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}
pub fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}

/// Linux's bounds shortened so a stuck cycle times out in few polls.
pub fn fast() -> Timeouts {
    Timeouts {
        cycle: Bound::new(ms(5), us(10)),
        ready: Bound::new(ms(500), us(100)),
    }
}

/// Linux's row for [`ADL_SPI`], writes enabled.
pub fn cfg() -> Config {
    Config::for_pci(PciKey::new(ADL_SPI))
        .expect("cnl row")
        .writeable()
}

/// A model built from `mcfg`, attached with `config`.
pub fn world_with(mcfg: ModelConfig, config: Config) -> (S, Spi, SpiConfig) {
    let model = IntelSpiModel::new(mcfg);
    let pci = model.pci_config();
    let sim = Sim::new(model, DMA_BASE);
    let spi = Controller::new(sim.mmio(), config).expect("attach");
    (sim, spi, pci)
}

/// The default model with Linux's configuration.
pub fn world(mcfg: ModelConfig) -> (S, Spi, SpiConfig) {
    let kind = mcfg.kind;
    world_with(mcfg, Config { kind, ..cfg() })
}

/// `init_pci`, `init`, the descriptor and the flash.
pub fn bring_up(sim: &S, spi: &mut Spi, pci: &SpiConfig) -> Partition {
    spi.init_pci(sim, pci);
    spi.init(sim).expect("init");
    let part = sim.run(spi.probe_layout(sim)).expect("descriptor");
    sim.run(spi.probe_flash(sim)).expect("flash");
    part
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
