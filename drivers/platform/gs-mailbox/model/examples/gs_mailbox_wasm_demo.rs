//! Doorbell echo.
use gs_mailbox::{Config, Mailbox};
use gs_mailbox_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::new(Config::AOC), DMA_BASE);
    let mut port = Mailbox::new(s.mmio(), Config::AOC).unwrap();
    s.with_device(|m, _| m.echo = true);
    assert!(port.post(&s, 1, &[17, 42]).unwrap());
    let e = port.take(&s, 1).unwrap().unwrap();
    assert_eq!(&e.data()[..2], &[17, 42]);
    println!("gs-mailbox {:?} echo", e.pending);
}
