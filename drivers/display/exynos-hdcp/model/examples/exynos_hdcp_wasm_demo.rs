//! Synthetic receiver authentication followed by revocation.
use dp_aux_model::{Model as Aux, ModelConfig};
use exynos_hdcp::{Action, Config, Controller, Scratch};
use exynos_hdcp_model::{Model, Sink};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut bus = Aux::new(Sink::modern(Some(4)), ModelConfig::default());
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(Model::default(), &mut scratch, Config::LINUX).unwrap();
    s.run(c.connect(&s)).unwrap();
    let session = s.run(c.authenticate(&s, &mut bus, true)).unwrap().unwrap();
    assert_eq!(session.topology.unwrap().count(), 4);
    bus.receiver.status = Some(8);
    assert!(matches!(
        s.run(c.check(&s, &mut bus)),
        Ok(Action::Revoked { .. })
    ));
    assert_eq!(c.session(), None);
    s.run(c.disconnect(&s)).unwrap();
    let peer = c.into_port();
    assert_eq!(peer.encryption(), None);
    assert_eq!(peer.violations, 0);
    println!(
        "{} service packets, {} virtual AUX commands",
        peer.calls.len(),
        bus.events.len()
    );
}
