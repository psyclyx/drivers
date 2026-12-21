//! A role swap followed by retained suspend and a power-event wake.
use dwc3_msm::{
    Config, Controller, Link, Orientation, Revision, Role, Route, Session, Suspend, Wake,
};
use dwc3_msm_model::{ModelConfig, MsmModel, resources};
use sim::{DMA_BASE, Sim};

fn main() {
    let s = Sim::new(MsmModel::new(ModelConfig::default()), DMA_BASE);
    let mut op = resources(&s);
    let mut c = Controller::new(s.mmio(), Config::new(Revision::Usb31));
    let cable = Session {
        role: Role::Device,
        route: Route::Usb3(Orientation::Normal),
    };
    s.run(c.start(&s, &mut op, cable)).unwrap();
    c.connected().unwrap();
    s.run(c.switch(
        &s,
        &mut op,
        Some(Session {
            role: Role::Host,
            ..cable
        }),
    ))
    .unwrap();
    let sleep = Suspend {
        link: Link::Super,
        usb2: Wake::Phy,
        usb3: Wake::Power,
    };
    s.run(c.suspend(&s, &mut op, sleep)).unwrap();
    s.with_device(|m, _| m.event(0x1008, false));
    assert!(s.irq_asserted());
    let wake = s.run(c.resume(&s, &mut op)).unwrap();
    s.run(c.stop(&s, &mut op)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.held(), []);
        assert!(m.violations().is_empty(), "{:?}", m.violations());
        println!(
            "Peripheral to host, {wake:?}, {} provider changes",
            m.requests().len()
        );
    });
}
