//! One high-bandwidth sample.
use hw::{Mmio, time::ms};
use qcom_bwmon::Controller;
use qcom_bwmon_model::{CONFIG, LOCAL, Model, ZONES};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = s.mmio();
    let mut c = Controller::new(m.window(LOCAL), m.window(0), CONFIG);
    c.start(&s, ZONES).unwrap();
    s.with_device(|d, _| d.traffic(0, 5_242_880));
    s.advance(ms(4));
    let irq = c.irq_handle().take_irq().unwrap().unwrap();
    let v = c.on_irq(&s, irq).unwrap();
    println!("zone {}, {} bytes/s", v.zone, v.peak_bytes_per_second);
    c.stop(&s).unwrap();
}
