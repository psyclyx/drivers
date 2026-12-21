//! Two camera links on separate D-PHY clock lanes.
use csi2::{Lanes, Link, Phy};
use qcom_csiphy::{Config, Controller, Input, secure::Protected};
use qcom_csiphy_model::{ModelConfig, PhyModel, secure::Monitor};
use scm_model::endpoint::Endpoint;
use sim::{DMA_BASE, Sim};
fn main() {
    let a = Link::new(Lanes::new(Phy::Dphy, &[0, 1]).unwrap(), 1_200_000_000).unwrap();
    let b = Link::new(Lanes::new(Phy::Dphy, &[2]).unwrap(), 800_000_000).unwrap();
    let mut cfg = Config::new(Input::from_link(a, 17).unwrap());
    cfg.additional[0] = Some(Input::from_link(b, 19).unwrap());
    let s = Sim::new(PhyModel::new(ModelConfig::default()), DMA_BASE);
    let mut phy = Controller::new(s.mmio(), cfg).unwrap();
    s.run(phy.start(&s)).unwrap();
    s.with_device(|m, _| assert!(m.accepts(a, 17) && m.accepts(b, 19)));
    s.run(phy.set_active(&s, 2)).unwrap();
    s.with_device(|m, _| assert!(!m.accepts(a, 17) && m.accepts(b, 19)));
    s.run(phy.stop(&s)).unwrap();
    let mut secure = Endpoint::<_, Monitor>::new(&s).with_mode(scm::Mode::Standard);
    let mut owner = Protected::new(phy.into_inner(), cfg, 1, 2).unwrap();
    s.run(owner.activate(&s, &mut secure, 3)).unwrap();
    assert_eq!(secure.firmware.held(), 0x2000);
    s.run(owner.activate(&s, &mut secure, 1)).unwrap();
    assert_eq!(secure.firmware.held(), 0);
    s.run(owner.stop(&s, &mut secure)).unwrap();
    assert!(owner.into_inner().is_ok());
    println!("qcom-csiphy independent split receivers and secure lane release confirmed");
}
