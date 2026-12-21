//! A live firmware route reserves QUSB2 across adoption and release.
mod common;
use common::{clean, protected, start};
use qcom_eud::{Route, State};
use qcom_eud_model::{Fault, Monitor, clock};
use qusb2::{Config, Controller, Error, Inputs, Role, Unsupported};
use qusb2_model::{ModelConfig, Qusb2Model, resources};
use sim::{DMA_BASE, Sim};

#[test]
fn firmware_rails_then_normal_utmi() {
    let (s, mut listener) = protected();
    let p = Sim::new(Qusb2Model::new(ModelConfig::default()), DMA_BASE);
    let mut phy = Controller::new(p.mmio(), Config::new(&[])).unwrap();
    let mut set = resources(&p);
    start(&s, &mut listener);
    p.run(phy.keep_eud(&p, &mut set)).unwrap();
    let reserved = |r| Inputs {
        eud_enabled: r != Some(Route::Usb),
        ..Inputs::default()
    };
    s.with_device(|m, _| m.inject(Fault::Retain));
    assert!(s.run(listener.release(&s, &mut Monitor(&s))).is_err());
    assert_eq!(listener.state(), State::Releasing);
    assert_eq!(
        p.run(phy.start(&p, &mut set, Role::Device, reserved(listener.route()))),
        Err(Error::Unsupported(Unsupported::Debugger))
    );
    assert_eq!(phy.state(), qusb2::State::Debugger);
    s.with_device(|m, _| m.inject(Fault::None));
    s.run(listener.release(&s, &mut Monitor(&s))).unwrap();
    p.run(phy.start(&p, &mut set, Role::Device, reserved(listener.route())))
        .unwrap();
    assert!(phy.ready().unwrap());
    p.run(phy.stop(&p, &mut set)).unwrap();
    s.run(listener.stop(&s, &mut clock(&s))).unwrap();
    p.with_device(|m, _| {
        assert_eq!(m.votes(), []);
        assert_eq!(m.violations(), 0);
    });
    clean(&s);
}
