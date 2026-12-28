//! The clock of a cluster over two intervals.
use hw::time::ms;
use qcom_gclk::Counter;
use qcom_gclk_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::new(3_628_800), DMA_BASE);
    let c = Counter::new(s.mmio());
    let mut last = c.sample(&s).unwrap();
    for khz in [787_200, 0] {
        s.advance(ms(4));
        let now = c.sample(&s).unwrap();
        println!("{:?} kHz", now.khz_since(&last));
        last = now;
        s.with_device(|m, cx| m.clock(cx.now(), khz));
    }
}
