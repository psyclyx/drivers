//! Capture two channels, then apply the high-load floor.
use gs_ppc::{Config, Controller, Governor, Limits, Policy};
use gs_ppc_model::{Model, STRIDE};
use hw::{Mmio, time::ms};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::<2>::default(), DMA_BASE);
    let m = s.mmio();
    let mut c = Controller::new(
        [m.window(0), m.window(STRIDE)],
        Config {
            groups: [1, 1],
            continuous: false,
        },
    );
    c.start(&s).unwrap();
    let mut g = Governor::<2>::new(Policy::LINUX, s.now()).unwrap();
    s.advance(ms(25));
    s.with_device(|m, cx| m.traffic(cx, 1, 0, 3000));
    let decision = g
        .update(&c.sample(&s).unwrap(), 500_000, Limits::OPEN)
        .unwrap();
    assert_eq!(decision.load, 120);
    assert_eq!(decision.request.memory, 1_000_000);
    c.stop(&s).unwrap();
    println!(
        "PPC group {} at {} per mille, MIF {} kHz",
        decision.group, decision.load, decision.request.memory
    );
}
