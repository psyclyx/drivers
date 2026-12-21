//! Suspend intervals across counter wrap.
use gs_boot_metrics::{Config, Controller, Interval};
use gs_boot_metrics_model::{BYTES, Model};
use sim::{DMA_BASE, Sim};
fn main() {
    let mut m = Model::default();
    assert!(m.publish(&[0x8a7f_ffff, 0x8c00_0000, 0x8e00_0004]));
    let sim = Sim::new(m, DMA_BASE);
    let c = Controller::new(
        sim.mmio(),
        Config {
            offset: 0,
            bytes: BYTES,
        },
    )
    .unwrap();
    let s = c.snapshot().unwrap();
    let suspend = s.suspend(Interval::Counter);
    assert_eq!(suspend.psci, Some(8));
    assert_eq!(suspend.sleep, Some(32));
    assert_eq!(suspend.total, Some(40));
    assert_eq!(s.suspend(Interval::Linux).total, Some(33));
    println!("{suspend:?}");
}
