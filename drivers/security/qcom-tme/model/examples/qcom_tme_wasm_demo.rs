//! Open the channel, exchange one message and close it.
use hw::BusAddr;
use qcom_ipcc::{Config, Controller as Ipcc};
use qcom_tme::{Controller, Timeouts};
use qcom_tme_model::{LEN, Model, ROUTE};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let memory = s.alloc(LEN, 4096);
    s.with_device(|d, cx| d.boot(cx.bus(), BusAddr(DMA_BASE.0)));
    let mut ipcc = Ipcc::new(s.mmio(), Config::MPROC).unwrap();
    ipcc.start(&s).unwrap();
    let bell = ipcc.doorbell(ROUTE).unwrap();
    let mut c = Controller::new(bell, memory, Timeouts::LINUX).unwrap();
    s.run(c.start(&s)).unwrap();
    let mut reply = [0; 16];
    let n = s.run(c.request(&s, b"ping", &mut reply)).unwrap();
    assert_eq!(&reply[..n], b"ping");
    s.run(c.stop(&s)).unwrap();
    println!("Exchanged {n} bytes in {} ns", s.now().as_nanos());
}
