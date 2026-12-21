//! Multi-command DPCD transfer and ambiguous completion.
use dp_aux::Window;
use dp_aux_model::{Fault, Model};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut bus = Model::default();
    let w = Window::linear(0x500);
    let bytes = [0x9a; 37];
    s.run(w.write(&mut bus, &s, &bytes)).unwrap();
    let mut out = [0; 37];
    s.run(w.read(&mut bus, &s, &mut out)).unwrap();
    assert_eq!(out, bytes);
    bus.inject(Fault::After(1, hw::Kind::Timeout));
    let error = s.run(w.write(&mut bus, &s, &[1; 37])).unwrap_err();
    assert_eq!(error.confirmed(), 16);
    assert_eq!(bus.receiver.get(0x51f), 1);
    println!(
        "{} AUX commands. Failed write confirmed {} bytes.",
        bus.events.len(),
        error.confirmed()
    );
}
