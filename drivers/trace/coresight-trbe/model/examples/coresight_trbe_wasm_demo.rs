//! Capture a full window and collect a second partial interval.
use arm_sysreg_model::Port;
use coresight_trbe::{Controller, Irq, Page, Window};
use coresight_trbe_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let va = 0xffff_8000_0100_0000;
    let b = s.alloc(8192, 4096);
    s.with_device(|m, _| m.map(va, &b));
    let mut c = Controller::new(Port(s.mmio()), b, va, Page::K4);
    c.start(&s, Window::whole(4096)).unwrap();
    assert_eq!(s.with_device(|m, cx| m.emit(cx, &[9; 4096])), 4096);
    let Irq::Full(cap) = c.on_irq(&s).unwrap() else {
        panic!()
    };
    c.rearm(
        &s,
        Window {
            offset: 4096,
            bytes: 4096,
        },
    )
    .unwrap();
    s.with_device(|m, cx| m.emit(cx, &[0x68; 64]));
    let tail = c.freeze(&s).unwrap();
    let mut out = [0; 64];
    assert_eq!(c.read(0, &mut out).unwrap(), 64);
    assert_eq!(out, [0x68; 64]);
    c.stop(&s).unwrap();
    println!("TRBE captured {} bytes then {} more", cap.bytes, tail.bytes);
}
