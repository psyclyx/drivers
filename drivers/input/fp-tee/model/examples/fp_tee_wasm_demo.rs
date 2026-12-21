//! Power, service one sensor IRQ, release all votes.
use fp_tee::{Chip, Controller};
use fp_tee_model::Model;
use hw::time::ms;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut dev = Model::default();
    let mut c = Controller::new(Model::config(Chip::Goodix)).unwrap();
    s.run_within(ms(100), async {
        c.start(&mut dev.power(), &s).await.unwrap();
        dev.pins.irq = true;
        assert!(c.sample(&dev.pins).unwrap());
        println!(
            "{:?}, wake until {:?}",
            c.interrupt(s.now()).unwrap(),
            c.wake().deadline(s.now()).unwrap()
        );
        c.shutdown(&mut dev.power(), &s).await.unwrap();
    })
    .unwrap();
    assert_eq!(dev.regulator[0].level, 0);
}
