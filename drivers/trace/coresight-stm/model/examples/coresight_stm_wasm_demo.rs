//! One record with an odd payload length.
use coresight::TraceId;
use coresight_stm::{Config, Controller, Packet, Port};
use coresight_stm_model::{Model, STIMULUS};
use hw::Window;
use sim::{DMA_BASE, Sim, Width};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let cfg = Config::new(TraceId::new(5).unwrap(), 32);
    let mut c = Controller::new(s.mmio(), Window::new(s.mmio(), STIMULUS), cfg).unwrap();
    c.start(&s).unwrap();
    c.basic(Port::new(2), b"startup").unwrap();
    s.with_device(|m, _| {
        assert_eq!(
            m.trace.iter().map(|w| w.width).collect::<Vec<_>>(),
            [Width::W32, Width::W16, Width::W8, Width::W8]
        );
        assert_eq!(m.trace[3].packet, Packet::Flag { timestamped: false });
    });
    s.run(c.stop(&s)).unwrap();
    println!("STM delivered a seven-byte record and one end flag");
}
