//! Open the aggregating NoC for two sources, flush and close it.
use coresight::TraceId;
use coresight_trace_noc::{Controller, Layout, Packets, State, Variant};
use coresight_trace_noc_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::new(Layout::V2), DMA_BASE);
    let packets = Packets::new(Layout::V2, TraceId::new(0x45).unwrap());
    let inputs = 1 << 8 | 1 << 13;
    let mut c = Controller::new(s.mmio(), 0x4200, Variant::Aggregator(packets), inputs).unwrap();
    c.identify(None).unwrap();
    c.acquire(&s, 8).unwrap();
    c.acquire(&s, 13).unwrap();
    c.flush().unwrap();
    s.with_device(|m, _| m.finish_flush());
    assert!(c.flushed().unwrap());
    c.release(&s, 8).unwrap();
    assert_eq!(c.state(), State::Open);
    c.release(&s, 13).unwrap();
    assert!(!s.with_device(|m, _| m.passes()));
    println!("Trace NoC opened for two sources and closed");
}
