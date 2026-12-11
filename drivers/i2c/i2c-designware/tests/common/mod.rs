//! Shared scaffolding for the scenario tests: a simulated DesignWare
//! controller with an EEPROM behind it, the Linux configuration of an
//! Intel LPSS (Broxton-class) function, and shortened bounds for the
//! fault tests.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use hw::{Bound, PciId, PciKey};
use i2c::Addr;
use i2c_designware::{Config, Controller, Timeouts};
use i2c_designware_model::{DesignWareModel, ModelConfig};
use i2c_model::Eeprom;
use sim::{DMA_BASE, Sim, SimMmio};

pub type DwSim = Sim<DesignWareModel>;
pub type Dw = Controller<SimMmio<DesignWareModel>>;

/// Where the EEPROM sits.
pub const EEPROM: Addr = Addr::new(0x50);

/// An Alder Lake-P LPSS I2C function (`bxt_i2c_info`: 133 MHz).
pub const ADL_I2C: PciId = PciId::new(0x8086, 0x51e8);

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}
pub fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}

/// Linux's bounds with the adapter timeout shortened so fault tests run
/// in few iterations of virtual time.
pub fn fast() -> Timeouts {
    Timeouts {
        transfer: Bound::new(ms(20), us(10)),
        ..Timeouts::LINUX
    }
}

/// `Config::for_pci(ADL_I2C)`: Linux's row.
pub fn cfg() -> Config {
    Config::for_pci(PciKey::new(ADL_I2C)).expect("LPSS row")
}

/// The same with the fast bounds.
pub fn fast_cfg() -> Config {
    Config {
        timeouts: fast(),
        ..cfg()
    }
}

/// The EEPROM the tests start from: byte `i` holds `i ^ 0x5a`.
pub fn eeprom() -> Eeprom {
    Eeprom::from_fn(|i| i ^ 0x5a)
}

/// A model built from `mcfg` with the EEPROM at [`EEPROM`], attached with
/// Linux's configuration.
pub fn world(mcfg: ModelConfig) -> (DwSim, Dw) {
    world_with(DesignWareModel::new(mcfg).with(EEPROM, eeprom()), cfg())
}

#[allow(clippy::large_types_passed_by_value)] // D7.6: `world_with` takes the configuration by value
pub fn world_with(model: DesignWareModel, config: Config) -> (DwSim, Dw) {
    let sim = Sim::new(model, DMA_BASE);
    let dw = Controller::new(sim.mmio(), config).expect("designware attaches");
    (sim, dw)
}

/// `i2c_dw_probe`'s tail: `i2c_dw_init`.
pub fn bring_up(sim: &DwSim, dw: &mut Dw) {
    sim.run(dw.init(sim)).expect("init");
}

/// A model with small FIFOs (transfers longer than the FIFO).
pub fn small_fifo() -> ModelConfig {
    ModelConfig {
        tx_fifo_depth: 8,
        rx_fifo_depth: 8,
        ..ModelConfig::default()
    }
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
