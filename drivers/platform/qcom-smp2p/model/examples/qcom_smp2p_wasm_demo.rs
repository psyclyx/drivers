//! Negotiate a v1 edge and take a rising bit.
use qcom_ipcc::{Config as Protocol, Controller as Ipcc, Route};
use qcom_smem::{Config as MemoryConfig, Controller as Smem, Target};
use qcom_smp2p::{Config, Controller, Edges, Entry, Name};
use qcom_smp2p_model::{Model, Peer, firmware};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut memory = Smem::new(s.mmio(), s.alloc(16384, 4096), MemoryConfig::APPS).unwrap();
    s.with_bus(|b| firmware::partitioned(b.region_mut(DMA_BASE), &[2], 512));
    s.run(memory.start(&s)).unwrap();
    let mut ipcc = Ipcc::new(s.mmio(), Protocol::MPROC).unwrap();
    ipcc.start(&s).unwrap();
    let mut c = Controller::new(
        ipcc.doorbell(Route::new(3, 2)).unwrap(),
        Config::new(0, 2, 40, 41),
    )
    .unwrap();
    c.watch(Name::new(b"state").unwrap(), Edges::both(1))
        .unwrap();
    s.run(c.start(&s, &mut memory, &[Entry::new(b"request", 0).unwrap()]))
        .unwrap();
    let item = s
        .run(memory.ensure(&s, Target::Remote(2), 40, 340))
        .unwrap();
    let mut peer = Peer::new(item, 2, 0);
    peer.set("state", 1);
    s.with_bus(|b| peer.publish(b));
    s.run(c.connect(&s, &mut memory)).unwrap();
    assert_eq!(c.take(0).unwrap().unwrap().pins, 1);
    c.stop(&s, memory.memory().unwrap()).unwrap();
    ipcc.stop(&s).unwrap();
    println!("SMP2P negotiation and edge delivery passed");
}
