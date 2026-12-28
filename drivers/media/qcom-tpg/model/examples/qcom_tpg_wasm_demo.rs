//! Generate packed RAW12 from a programmed TPG.
use csi2::{Lanes, Phy, Raw};
use hw::Window;
use qcom_tpg::{Config, Controller, Pattern, Slot};
use qcom_tpg_model::{ModelConfig, TOP_BASE, TpgModel};
use sim::{DMA_BASE, Sim};
/// Two staggered exposures from the 1.0.4 generator.
fn staggered() {
    use qcom_tpg::v14::{Channel, Config, Controller, Interleave};
    let slot = Slot {
        width: 4096,
        height: 3072,
        raw: Raw::Bits10,
        pattern: Pattern::Bars,
    };
    let lanes = Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap();
    let mut cfg = Config::new(lanes, Channel::new(0, slot));
    cfg.channels[1] = Some(Channel::new(1, slot));
    cfg.interleave = Interleave::Shdr;
    let model = qcom_tpg_model::v14::V14Model::new(0x1000_0004, hw::time::ms(33));
    let s = Sim::new(model, DMA_BASE);
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    c.start(&s).unwrap();
    c.update(cfg).unwrap();
    s.run(c.wait_update(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.streams().len()), 2);
    c.stop(&s).unwrap();
    println!("qcom-tpg 1.0.4 updated two exposures");
}

fn main() {
    staggered();
    let s = Sim::new(TpgModel::new(ModelConfig::default()), DMA_BASE);
    let slot = Slot {
        width: 8,
        height: 1,
        raw: Raw::Bits12,
        pattern: Pattern::Incrementing,
    };
    let cfg = Config::new(0, Lanes::new(Phy::Dphy, &[0, 1]).unwrap(), 0, slot);
    let mut c = Controller::new(s.mmio(), Window::new(s.mmio(), TOP_BASE), cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    let source = s.with_device(|m, _| m.source(0, 0)).unwrap();
    let mut bytes = [0; 12];
    assert!(source.generate(&mut bytes));
    let mut pixels = [0; 8];
    Raw::Bits12.unpack(&bytes, &mut pixels).unwrap();
    assert_eq!(pixels, [0, 1, 2, 3, 4, 5, 6, 7]);
    s.run(c.stop(&s)).unwrap();
    println!("qcom-tpg emitted RAW12 {pixels:?}");
}
