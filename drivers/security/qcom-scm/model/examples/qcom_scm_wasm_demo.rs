//! Firmware negotiation, a busy retry and an interrupted query.
use qcom_scm::{Config, Controller, wire::EXT_BYTES};
use qcom_scm_model::{Conduit, Injection, Model};
use scm::service::Pas;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(
        Conduit::new(&s, s.mmio()),
        s.alloc(EXT_BYTES, 64),
        Config::probe(1),
    );
    c.start(&s).unwrap();
    s.with_device(|d, _| {
        d.inject(Injection::Busy);
        d.inject(Injection::Interrupt(45));
    });
    let reply = s.run(c.call(&s, &Pas(3).supported())).unwrap();
    println!(
        "{:?} PAS supported {}, elapsed {} ns",
        c.width(),
        reply.0[0],
        s.now().as_nanos()
    );
    c.stop(&s).unwrap();
}
