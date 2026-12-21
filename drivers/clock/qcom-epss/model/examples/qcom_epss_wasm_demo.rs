//! Request a CPU rate, then simulate hardware throttling and recovery.
use qcom_epss::{Config, Controller, Limit};
use qcom_epss_model::{INPUTS, Injection, Model};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Config::holi(INPUTS, 6));
    c.start(&s).unwrap();
    let p = c.set(900_000_000, false).unwrap();
    s.with_device(|d, cx| d.inject(cx, Injection::Limit(Some(32))));
    let limit = c.on_irq(c.irq_handle().take_irq().unwrap()).unwrap();
    println!("{} Hz, {} uV, {limit:?}", p.hz, p.uv);
    s.advance(Limit::POLL);
    s.with_device(|d, cx| d.inject(cx, Injection::Limit(None)));
    assert_eq!(c.poll_limit(), Ok(Limit::Restored));
    println!("{} cycles", c.cycles(0).unwrap());
    c.stop(&s).unwrap();
}
