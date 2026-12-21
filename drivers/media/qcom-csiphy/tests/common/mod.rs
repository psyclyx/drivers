//! Shared links and three independently tuned source slots.
use csi2::{Lanes, Link, Phy};
use qcom_csiphy::{Config, Input};
use qcom_csiphy_model::{ModelConfig, PhyModel};
use sim::{DMA_BASE, Sim};
pub(crate) fn link(phy: Phy, order: &[u8], rate: u64) -> Link {
    Link::new(Lanes::new(phy, order).unwrap(), rate).unwrap()
}
pub(crate) fn source(phy: Phy, order: &[u8], rate: u64, count: u16) -> Input {
    Input::from_link(link(phy, order, rate), count).unwrap()
}
pub(crate) fn cfg() -> Config {
    let mut cfg = Config::new(source(Phy::Cphy, &[2], 2_500_000_000, 0x137));
    cfg.additional = [
        Some(source(Phy::Cphy, &[0], 3_500_000_000, 0x1234)),
        Some(source(Phy::Cphy, &[1], 4_500_000_000, 0xabcd)),
    ];
    cfg
}
pub(crate) fn world() -> Sim<PhyModel> {
    Sim::new(PhyModel::new(ModelConfig::default()), DMA_BASE)
}
