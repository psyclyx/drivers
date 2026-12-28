//! Vote two storage clock rates and inspect the parent PLL.
use qcom_cc::meter::{Config as Timing, Meter, Source, Windows};
use qcom_cc::{
    Block, Config, Controller, Inputs,
    gcc::{GCC_UFS_PHY_AXI_CLK, GCC_UFS_PHY_ICE_CORE_CLK},
};
use qcom_cc_model::{Model, Supplies};
use sim::{DMA_BASE, Sim};
/// The same storage clock on the second chip, whose PLLs answer to votes.
fn canoe() {
    use qcom_cc::canoe::gcc::{GCC_GPLL4, GCC_UFS_PHY_AXI_CLK as AXI};
    let block = Block::CanoeGcc;
    let s = Sim::new(Model::new(block), DMA_BASE);
    let mut rails = Supplies::default();
    let mut cc = Controller::new(s.mmio(), Config::new(block, Inputs::default()));
    s.run(cc.start(&mut rails, &s)).unwrap();
    s.run(cc.sync(&mut rails, &s)).unwrap();
    s.run(cc.set(&mut rails, &s, AXI, clock::Demand::Rate(403_000_000)))
        .unwrap();
    assert_eq!(cc.enabled(GCC_GPLL4), Ok(true));
    println!("canoe UFS AXI {} Hz", cc.rate(AXI).unwrap());
    s.run(cc.stop(&mut rails, &s)).unwrap();
}
fn main() {
    canoe();
    let s = Sim::new(Model::new(Block::Gcc), DMA_BASE);
    let mut rails = Supplies::default();
    let mut cc = Controller::new(s.mmio(), Config::new(Block::Gcc, Inputs::default()));
    s.run(cc.start(&mut rails, &s)).unwrap();
    for id in [GCC_UFS_PHY_AXI_CLK, GCC_UFS_PHY_ICE_CORE_CLK] {
        s.run(cc.set(&mut rails, &s, id, clock::Demand::Rate(100_000_000)))
            .unwrap();
        println!(
            "{} {} Hz",
            Block::Gcc.clock(id).unwrap().name,
            cc.rate(id).unwrap()
        );
    }
    let actual = cc.rate(GCC_UFS_PHY_AXI_CLK).unwrap();
    s.with_device(|m, _| m.counter.signal_hz = actual.into());
    let mut meter = Meter::new(
        Windows {
            gcc: s.mmio(),
            display: None,
            cpu: None,
            memory: None,
        },
        Timing::LINUX,
    )
    .unwrap();
    let measured = s
        .run(meter.measure(&s, Source::Gcc(GCC_UFS_PHY_AXI_CLK)))
        .unwrap();
    assert!(measured.abs_diff(u64::from(actual)) < 10_000);
    println!("measured UFS AXI {measured} Hz");
    s.run(cc.sync(&mut rails, &s)).unwrap();
    s.run(cc.stop(&mut rails, &s)).unwrap();
}
