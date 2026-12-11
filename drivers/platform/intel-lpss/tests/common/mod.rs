//! Shared scaffolding: an LPSS function model (plain registers behind
//! the block unless a test composes a real host controller model), the
//! private block window, Linux's rows.
#![allow(dead_code, unreachable_pub)]

use hw::{PciId, PciKey, Window};
use intel_lpss::{Config, Controller, LPSS_PRIV_OFFSET};
use intel_lpss_model::{LpssModel, ModelConfig};
use sim::{DMA_BASE, Sim, SimMmio};

pub type S = Sim<LpssModel>;
pub type Lpss = Controller<Window<SimMmio<LpssModel>>>;

/// Alder Lake-P I2C0 (`bxt_i2c_info`).
pub const ADL_I2C: PciId = PciId::new(0x8086, 0x51e8);
/// Alder Lake-P UART0 (`bxt_uart_info`).
pub const ADL_UART: PciId = PciId::new(0x8086, 0x51a8);
/// Alder Lake-P SPI1 (`tgl_spi_info`).
pub const ADL_SPI: PciId = PciId::new(0x8086, 0x51aa);
/// The BAR's bus address the tests program.
pub const BAR: u64 = 0x1_fe03_0000;

/// There is nothing to wait for: the one `fast()` every crate keeps is
/// the empty set of bounds.
pub fn fast() {}

/// Linux's row for `id` at [`BAR`].
pub fn cfg(id: PciId) -> Config {
    Config::for_pci(PciKey::new(id), BAR).expect("an LPSS row")
}

/// A model from `mcfg`, attached with `config`.
pub fn world_with(mcfg: ModelConfig, config: Config) -> (S, Lpss) {
    let sim = Sim::new(LpssModel::plain(mcfg), DMA_BASE);
    let lpss = Controller::new(Window::new(sim.mmio(), LPSS_PRIV_OFFSET), config).expect("caps");
    (sim, lpss)
}

/// The model for `mcfg`'s function with the matching ADL-P row.
pub fn world(mcfg: ModelConfig) -> (S, Lpss) {
    let id = match mcfg.function {
        intel_lpss::Function::I2c => ADL_I2C,
        intel_lpss::Function::Uart => ADL_UART,
        intel_lpss::Function::Spi => ADL_SPI,
    };
    world_with(mcfg, cfg(id))
}

/// `init`: out of reset and remapped.
pub fn bring_up(sim: &S, lpss: &mut Lpss) {
    lpss.init(sim).expect("init");
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
