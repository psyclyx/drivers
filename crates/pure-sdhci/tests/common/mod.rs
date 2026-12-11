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

use pure_sdhci::card::{self, Card};
use pure_sdhci::quirks::PciIdentity;
use pure_sdhci::{Config, Controller, HostCaps, PciId, Timeouts};
use pure_sdhci_model::{CardConfig, ModelConfig, SdhciModel};
use pure_sim::{BusAddr, DmaBuffer, Sim, SimDma};

pub type S = Sim<SdhciModel>;
pub type Ctrl = Controller<S>;

/// QEMU's `sdhci-pci` identity (Red Hat 1b36:0007, class 08 05 01).
pub const QEMU_SDHCI: PciId = PciId::new(0x1b36, 0x0007);

/// Linux's bounds scaled down so failures take milliseconds of virtual time.
pub fn fast_timeouts() -> Timeouts {
    let ms = Duration::from_millis;
    Timeouts {
        reset: ms(5),
        clock_stable: ms(5),
        inhibit: ms(2),
        request: ms(50),
        app_op_cond: ms(100),
        op_cond: ms(100),
        erase: ms(200),
        blk_busy: ms(100),
        ..Timeouts::LINUX
    }
}

/// Linux's configuration for a class-matched controller, fast bounds.
pub fn config() -> Config {
    let id = PciIdentity::from_id(QEMU_SDHCI);
    Config {
        timeouts: fast_timeouts(),
        ..Config::for_identity(&id)
            .expect("class row binds")
            .expect("standard interface")
    }
}

/// A simulation around a model built from `cfg` and a controller attached
/// with [`config`] and an ADMA table.
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, config(), true)
}

/// [`world`] with an explicit configuration; `adma` hands the controller a
/// descriptor table (without one it uses SDMA).
pub fn world_with(cfg: ModelConfig, config: Config, adma: bool) -> (S, Ctrl) {
    let sim = Sim::new(SdhciModel::new(cfg), BusAddr(0x1000_0000));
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
pub use pure_sim::trace::{count_writes, find_write, writes};

/// An eMMC slot's configuration: the class row plus what Linux's eMMC
/// rows add (`MMC_CAP_8_BIT_DATA | MMC_CAP_NONREMOVABLE`).
pub fn emmc_config() -> Config {
    let mut c = config();
    c.board.caps |= HostCaps::BIT_DATA_8 | HostCaps::NONREMOVABLE;
    c
}

/// World (eMMC slot) + host + eMMC attach.
pub fn emmc_ready(cfg: ModelConfig) -> (S, Ctrl, Card) {
    let (sim, mut ctrl) = world_with(cfg, emmc_config(), true);
    bring_up(&sim, &mut ctrl);
    let mut s = scratch(&sim);
    let c = sim
        .run(card::mmc::attach(&mut ctrl, &sim, &mut s))
        .expect("MMC attach");
    (sim, ctrl, c)
}
