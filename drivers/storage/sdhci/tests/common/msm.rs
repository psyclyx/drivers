//! Helpers for integrated SDCC simulations.
#![allow(dead_code, clippy::large_types_passed_by_value)]

use sdhci::msm::{Config, Msm, Pads, Resources};
use sdhci::{Controller, HostCaps};
use sdhci_model::CardConfig;
use sdhci_model::msm::{ModelConfig, MsmModel};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub(crate) type S = Sim<MsmModel>;
pub(crate) type D = SimDma<MsmModel>;
pub(crate) type Ctrl<R> = Controller<SimMmio<MsmModel>, D, Msm<R>>;

pub(crate) fn emmc() -> Config {
    let caps = HostCaps::BIT_DATA_8
        | HostCaps::NONREMOVABLE
        | HostCaps::HW_RESET
        | HostCaps::DDR_1_8V
        | HostCaps::HS200_1_8V_SDR
        | HostCaps::HS400_1_8V
        | HostCaps::HS400_ES
        | HostCaps::CQE;
    Config::v5(200_000_000, Pads::Fixed180, caps)
}

pub(crate) fn socket() -> Config {
    Config::v5(
        208_000_000,
        Pads::Switchable,
        HostCaps::BIT_DATA_4 | HostCaps::UHS,
    )
}

pub(crate) fn card_model(card: CardConfig) -> ModelConfig {
    let mut model = ModelConfig::default();
    model.host.card = Some(card);
    model
}

pub(crate) fn world(model: ModelConfig, config: Config) -> (S, Ctrl<impl Resources>) {
    let sim = S::new(MsmModel::new(model), DMA_BASE);
    let mut c = Controller::new_msm(
        sim.mmio(),
        Some(sim.alloc(4096, 4096)),
        MsmModel::provider(&sim),
        config,
    )
    .unwrap();
    c.set_card_status(true, false);
    sim.run(c.add_host(&sim)).unwrap();
    (sim, c)
}

pub(crate) fn round_trip<R: Resources>(sim: &S, c: &mut Ctrl<R>, card: &sdhci::card::Card) {
    use hw::DmaBuffer;
    use sdhci::{Segment, card::io};
    let mut w = sim.alloc(1536, 512);
    let r = sim.alloc(1536, 512);
    let data: Vec<u8> = (0..1536u32)
        .map(|i| ((i * 11) ^ i.rotate_left(2)) as u8)
        .collect();
    w.write_bytes(0, &data);
    w.sync_for_device(0, w.len());
    let seg = [Segment::new(w.bus_addr(), 1536)];
    sim.run(io::write(c, sim, card, 7, 3, &seg)).unwrap();
    let seg = [Segment::new(r.bus_addr(), 1536)];
    sim.run(io::read(c, sim, card, 7, 3, &seg)).unwrap();
    r.sync_for_cpu(0, r.len());
    let mut got = vec![0; 1536];
    r.read_bytes(0, &mut got);
    assert_eq!(got, data);
    sim.with_device(|m, _| assert!(m.commands().iter().all(|cmd| cmd.valid)));
}
