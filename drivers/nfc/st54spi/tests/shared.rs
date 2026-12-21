//! Shared reset and power ownership.
use core::pin::pin;
use hw::exec::step;
use nfc::{
    Domains,
    Endpoint::{Controller as Nfcc, Element},
    Package,
};
use sim::{DMA_BASE, FlatRegs, Sim};
use st54spi::{Config, Controller, Invalid, Power, Signal, State};
use st54spi_model::{CLIENT, Control};
#[test]
fn controller_retains_shared_supply() {
    let mut package = Package::new(Domains::Shared);
    package.claim(Nfcc).unwrap();
    package.claim(Element).unwrap();
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut pins = Control::default();
    let mut ctrl = Controller::new(Config::new(CLIENT, Power::St54Jse)).unwrap();
    let mut port = ctrl.shared(&mut package);
    assert_eq!(
        h.run(port.start(&mut pins, &h)),
        Err(Invalid::Package(nfc::Error::Busy).into())
    );
    assert_eq!(ctrl.state(), State::New);
    package.release(Nfcc).unwrap();
    h.run(ctrl.shared(&mut package).start(&mut pins, &h))
        .unwrap();
    assert!(ctrl.level(&pins, Signal::Reset).unwrap());
    package.claim(Nfcc).unwrap();
    assert!(ctrl.shared(&mut package).stop(&mut pins, &h).unwrap());
    assert!(pins.reset);
    package.route(true).unwrap();
    assert!(ctrl.shared(&mut package).handoff(&h).is_err());
    package.route(false).unwrap();
    package.claim(Element).unwrap();
    ctrl.shared(&mut package).handoff(&h).unwrap();
    package.release(Nfcc).unwrap();
    assert!(!ctrl.shared(&mut package).stop(&mut pins, &h).unwrap());
    assert!(!pins.reset);
}
#[test]
fn interrupted_pulse_retains_claim() {
    let mut package = Package::new(Domains::Separate);
    package.claim(Nfcc).unwrap();
    package.claim(Element).unwrap();
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut pins = Control::default();
    let mut ctrl = Controller::new(Config::new(CLIENT, Power::St54LEnable)).unwrap();
    {
        let mut port = ctrl.shared(&mut package);
        let mut f = pin!(port.start(&mut pins, &h));
        assert!(step(f.as_mut()).is_pending());
    }
    assert_eq!(package.resetting(), Some(Element));
    assert!(package.reset(Nfcc).is_err());
    let mut port = ctrl.shared(&mut package);
    assert!(port.access().is_err());
    assert!(port.stop(&mut pins, &h).is_err());
    h.run(port.recover(&mut pins, &h)).unwrap();
    assert_eq!(port.access().unwrap().state(), State::Ready);
    assert!(port.stop(&mut pins, &h).unwrap());
    package.route(true).unwrap();
}
