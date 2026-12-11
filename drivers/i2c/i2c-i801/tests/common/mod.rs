//! Shared scaffolding for the scenario tests: an ICH9 SMBus model with
//! q35's SPD EEPROMs, the driver attached through `SimPci`, and helpers.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use hw::PciKey;
use i2c::{Addr, Client};
use i2c_i801::{Config, Controller, Features, SmbusBar, Timeouts};
use i2c_i801_model::{I801Model, ICH9_SMBUS, ModelConfig, SimPci};
use i2c_model::{CrcEcho, Eeprom};
use sim::{DMA_BASE, Sim, SimMmio};

pub type ISim = Sim<I801Model>;
pub type Smbus = Controller<SimMmio<I801Model>, SimPci>;

/// The first SPD EEPROM on q35.
pub const SPD0: Addr = Addr::new(0x50);
/// Where the tests put a PEC-capable target.
pub const ECHO: Addr = Addr::new(0x2c);

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

pub fn spd0() -> Client {
    Client::new(SPD0)
}

/// Linux's bounds (they are short already; the virtual clock makes them free).
pub fn fast() -> Timeouts {
    Timeouts::LINUX
}

/// q35's controller: eight EEPROMs (the first filled with its offsets)
/// and a PEC echo target at `ECHO`.
pub fn q35_model() -> I801Model {
    let mut m = I801Model::q35();
    m.bus_mut().attach(SPD0, Eeprom::from_fn(|i| i));
    m.bus_mut().attach(ECHO, CrcEcho::new(ECHO.raw() as u8));
    m
}

/// A simulation around `model`, the driver attached with Linux's defaults
/// for its id (`Config::for_pci(PciKey::read_from(..))`) unless `cfg`
/// says otherwise, not yet initialised.
pub fn world_with(model: I801Model, cfg: Config) -> (ISim, Smbus) {
    let sim = Sim::new(model, DMA_BASE);
    let pci = SimPci(sim.clone());
    assert_eq!(Config::for_pci(PciKey::read_from(&pci)), Some(config()));
    assert_eq!(SmbusBar::read_from(&pci), Ok(SmbusBar::Io(0xb100)));
    let ctrl = Controller::new(sim.mmio(), pci, cfg).expect("attach");
    (sim, ctrl)
}

/// q35, Linux's defaults.
pub fn world() -> (ISim, Smbus) {
    world_with(q35_model(), config())
}

/// Without the block buffer (`disable_features=0x2`): blocks go byte by byte.
pub fn world_no_buffer() -> (ISim, Smbus) {
    world_with(q35_model(), config().with_disabled(Features::BLOCK_BUFFER))
}

/// A model with SPD write disable set by firmware.
pub fn spd_wd_model() -> I801Model {
    let mut m = I801Model::new(ModelConfig {
        hstcfg: 0x11,
        ..ModelConfig::q35()
    });
    m.bus_mut().attach(SPD0, Eeprom::from_fn(|i| i));
    m
}

/// `i801_probe`'s hardware part.
pub fn bring_up(sim: &ISim, smbus: &mut Smbus) {
    smbus.init_pci(sim).expect("init_pci");
}

/// The first EEPROM's contents.
pub fn spd0_data(sim: &ISim) -> [u8; 256] {
    sim.with_device(|d, _| d.bus().target::<Eeprom>(SPD0).unwrap().data)
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};

/// Linux's configuration for the model's id.
pub fn config() -> Config {
    Config::for_pci(PciKey::new(ICH9_SMBUS)).expect("i801 binds the model's id")
}
