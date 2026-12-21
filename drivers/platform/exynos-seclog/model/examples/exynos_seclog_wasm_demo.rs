//! Register a simulated producer and consume one record.
use exynos_seclog::{
    Config, Controller,
    wire::{BYTES, LIMIT},
};
use exynos_seclog_model::{Conduit, Model};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.alloc(BYTES, 4096), Config { hwirq: 64 })
        .map_err(|e| e.0)
        .unwrap();
    c.register(&s, &mut Conduit::new(&s, s.mmio())).unwrap();
    s.with_device(|d, cx| assert!(d.append(cx, 1, 7, 88, b"ready")));
    assert_eq!(c.on_irq(&s).unwrap(), 2);
    let mut out = [0; LIMIT];
    let e = c.pop(&s, 1, &mut out).unwrap().unwrap();
    assert_eq!(&out[..e.len], b"ready");
    println!(
        "CPU 1 at {}.{:06} read {} bytes",
        e.seconds, e.micros, e.len
    );
    s.with_device(|d, _| d.reset());
    c.after_reset(&s);
    assert!(c.into_buffer().is_ok());
}
