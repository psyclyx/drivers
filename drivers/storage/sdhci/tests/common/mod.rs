//! Shared scaffolding for the scenario tests: a simulated world with the
//! SDHCI model, Linux's bounds scaled down, bring-up helpers and payload
//! helpers.
#![allow(
    dead_code,
    unreachable_pub,
    clippy::missing_panics_doc,
    clippy::large_types_passed_by_value
)]

use core::time::Duration;

use hw::Bound;
use hw::time::us;
use sdhci::card::{self, Card};
use sdhci::quirks::sdhci_key;
use sdhci::{Config, Controller, HostCaps, PciId, Timeouts};
use sdhci_model::{CardConfig, ModelConfig, SdhciModel};
use sim::{DMA_BASE, DmaBuffer, Sim, SimDma, SimMmio};

pub type S = Sim<SdhciModel>;
pub type Dma = SimDma<SdhciModel>;
pub type Ctrl = Controller<SimMmio<SdhciModel>, Dma>;

/// QEMU's `sdhci-pci` identity (Red Hat 1b36:0007, class 08 05 01).
pub const QEMU_SDHCI: PciId = PciId::new(0x1b36, 0x0007);

/// Linux's bounds scaled down so failures take milliseconds of virtual time.
pub fn fast() -> Timeouts {
    Timeouts {
        reset: Bound::new(ms(5), us(10)),
        clock_stable: Bound::new(ms(5), us(10)),
        inhibit: Bound::new(ms(2), ms(1)),
        request: Bound::new(ms(50), us(10)),
        app_op_cond: Bound::new(ms(100), ms(10)),
        op_cond: Bound::new(ms(100), ms(4)),
        erase: ms(200),
        blk_busy: ms(100),
        ..Timeouts::LINUX
    }
}

/// Linux's configuration for a class-matched controller, fast bounds.
pub fn config() -> Config {
    Config {
        timeouts: fast(),
        ..Config::for_pci(sdhci_key(QEMU_SDHCI)).expect("class row binds")
    }
}

/// A simulation around a model built from `cfg` and a controller attached
/// with [`config`] and an ADMA table.
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, config())
}

/// [`world`] with an explicit configuration.
pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ctrl) {
    attach(cfg, config, true)
}

/// [`world_with`] without an ADMA table: the controller uses SDMA.
pub fn world_sdma(cfg: ModelConfig, config: Config) -> (S, Ctrl) {
    attach(cfg, config, false)
}

fn attach(cfg: ModelConfig, config: Config, adma: bool) -> (S, Ctrl) {
    let sim = Sim::new(SdhciModel::new(cfg), DMA_BASE);
    let table = adma.then(|| sim.alloc(4096, 4096));
    let ctrl = Controller::new(sim.mmio(), table, config).expect("controller attaches");
    (sim, ctrl)
}

/// `add_host`: reset, interrupts, card detection.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) {
    sim.run(ctrl.add_host(sim)).expect("add_host");
}

/// A 512-byte scratch buffer for register reads.
pub fn scratch(sim: &S) -> SimDma<SdhciModel> {
    sim.alloc(512, 512)
}

/// World + host + SD attach.
pub fn sd_ready(cfg: ModelConfig) -> (S, Ctrl, Card) {
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl);
    let mut s = scratch(&sim);
    let c = sim
        .run(card::sd::attach(&mut ctrl, &sim, &mut s))
        .expect("SD attach");
    (sim, ctrl, c)
}

/// World + host + eMMC attach.
pub fn mmc_ready(cfg: ModelConfig) -> (S, Ctrl, Card) {
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl);
    let mut s = scratch(&sim);
    let c = sim
        .run(card::mmc::attach(&mut ctrl, &sim, &mut s))
        .expect("MMC attach");
    (sim, ctrl, c)
}

/// The default model with this card.
pub fn with_card(card: CardConfig) -> ModelConfig {
    ModelConfig::default().with_card(card)
}

pub fn alloc(sim: &S, len: usize) -> SimDma<SdhciModel> {
    sim.alloc(len, 4096)
}

/// Fill `buf` with a pattern derived from `seed`.
pub fn fill(buf: &mut SimDma<SdhciModel>, seed: u32) -> Vec<u8> {
    let n = buf.len();
    let bytes: Vec<u8> = (0..n)
        .map(|i| ((i as u32).wrapping_mul(2_654_435_761).wrapping_add(seed) >> 24) as u8)
        .collect();
    buf.write_bytes(0, &bytes);
    bytes
}

pub fn read_all(buf: &SimDma<SdhciModel>) -> Vec<u8> {
    let mut v = vec![0u8; buf.len()];
    buf.read_bytes(0, &mut v);
    v
}

/// The card's bytes for sectors `lba..lba + n`.
pub fn card_bytes(sim: &S, lba: u64, n: usize) -> Vec<u8> {
    sim.with_device(|d, _| {
        let s = d.card().expect("card").storage();
        let o = usize::try_from(lba).unwrap() * 512;
        s[o..o + n * 512].to_vec()
    })
}

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};

/// An eMMC slot's configuration: the class row plus what Linux's eMMC
/// rows add (`MMC_CAP_8_BIT_DATA | MMC_CAP_NONREMOVABLE`).
pub fn emmc_config() -> Config {
    let mut c = config();
    c.board.caps |= HostCaps::BIT_DATA_8 | HostCaps::NONREMOVABLE;
    c
}

/// World (eMMC slot) + host + eMMC attach.
pub fn emmc_ready(cfg: ModelConfig) -> (S, Ctrl, Card) {
    let (sim, mut ctrl) = world_with(cfg, emmc_config());
    bring_up(&sim, &mut ctrl);
    let mut s = scratch(&sim);
    let c = sim
        .run(card::mmc::attach(&mut ctrl, &sim, &mut s))
        .expect("MMC attach");
    (sim, ctrl, c)
}
