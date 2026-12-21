//! Consume scripted, delayed test words from the restricted FIFO.
use hw::{Instant, time::us};
use qcom_rng::{Config, Controller};
use qcom_rng_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let mut model = Model::default();
    assert!(model.supply(Instant::ZERO + us(18), &[0x0403_0201, 0x0807_0605]));
    let s = Sim::new(model, DMA_BASE);
    let mut c = Controller::new(s.mmio(), Config::HOLI);
    c.start(&s).unwrap();
    let mut out = [0; 7];
    s.run(c.fill(&s, &mut out)).unwrap();
    assert_eq!(out, [1, 2, 3, 4, 5, 6, 7]);
    assert_eq!(s.with_device(|d, _| d.forbidden), 0);
    println!(
        "Received {} scripted bytes after {} ns",
        out.len(),
        s.now().as_nanos()
    );
    c.stop(&s).unwrap();
}
