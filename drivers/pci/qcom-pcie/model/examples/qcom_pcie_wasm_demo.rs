//! Bring a synthetic radio up, sleep through the state manager, stop.
use hw::{PciId, time::ms};
use pci::{ConfigSpace, wire::pcie::PortType};
use pci_model::Spec;
use qcom_pcie::{Bus, Config, Controller, LinkState, PhySequence, Sequencer};
use qcom_pcie_model::{ModelConfig, PortModel, resources, windows};
use sim::{DMA_BASE, Sim};

fn main() {
    let mut model = PortModel::new(ModelConfig::default());
    let id = PciId::new(0x17cb, 0x1112);
    model.attach(
        Spec::endpoint(id, 0x02_8000)
            .pcie(PortType::Endpoint, 0, 0x0046_ec23, None)
            .l1ss(0x28_0a1f),
    );
    let s = Sim::new(model, DMA_BASE);
    let phy = PhySequence::new(&[0x1440, 3, 0, 0x1400, 0, 0, 0x1444, 3, 0]).unwrap();
    let manager = Sequencer::new(&[0x1000], &[4], 0x1000, 0x1090).unwrap();
    let config = Config {
        last: 3,
        ..Config::sm8850(phy, manager)
    };
    let mut host = Controller::new(windows(s.mmio()), config).unwrap();
    let mut op = resources(&s);
    let limit = ms(500);
    s.run_within(limit, host.start(&s, &mut op))
        .unwrap()
        .unwrap();
    let link = host.status().unwrap();
    let states = host.set_link_power(LinkState(u8::MAX)).unwrap();
    {
        let bus = host.bus().unwrap();
        let first = Bus::<hw::Window<sim::SimMmio<PortModel>>>::ENDPOINT;
        assert_eq!(PciId::read_from(&bus.function(first)), id);
    }
    s.run_within(limit, host.hand_over(&s, &mut op, true))
        .unwrap()
        .unwrap();
    s.run_within(limit, host.take_back(&s, &mut op))
        .unwrap()
        .unwrap();
    println!("PCIe {} x{}, {states:?}", link.speed.unwrap(), link.width);
    s.run_within(limit, host.stop(&s, &mut op))
        .unwrap()
        .unwrap();
    s.with_device(|m, _| assert!(m.idle() && m.violations().is_empty()));
}
