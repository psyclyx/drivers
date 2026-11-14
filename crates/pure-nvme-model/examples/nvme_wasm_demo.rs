//! The whole stack with no operating system underneath: `pure-nvme` driving
//! the controller model through `pure-sim`, built for `wasm32-wasip1` and
//! run under wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p pure-nvme-model --example nvme_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/nvme_wasm_demo.wasm

use pure_nvme::ctrl::{Config, Controller};
use pure_nvme::io::IoQueuePair;
use pure_nvme::prp::{PageSize, build_contiguous_prps};
use pure_nvme::quirks::PciId;
use pure_nvme::wire::nvm::{self, ReadWrite};
use pure_nvme_model::{ModelConfig, NvmeModel};
use pure_sim::{BusAddr, DmaBuffer, Sim};

fn main() {
    let sim = Sim::new(NvmeModel::new(ModelConfig::default()), BusAddr(0x1000_0000));
    sim.set_tracing(false);
    let config = Config::for_pci(PciId::new(0x1b36, 0x0010));
    let asq = sim.alloc(32 * 64, 4096);
    let acq = sim.alloc(32 * 16, 4096);
    let mut ctrl = Controller::new(sim.mmio(), asq, acq, config).expect("attach");

    sim.run(ctrl.enable(&sim)).expect("enable");
    println!(
        "controller enabled after {:?} virtual",
        sim.now().since(pure_sim::Instant::ZERO)
    );

    let mut idbuf = sim.alloc(4096, 4096);
    let id = sim
        .run(ctrl.identify_controller(&sim, &mut idbuf))
        .expect("identify");
    println!(
        "identify: vid={:#06x} mn={:?} fr={:?} nn={} sgls={:#x}",
        id.vid,
        String::from_utf8_lossy(pure_nvme::wire::bytes::trim_ascii(&id.mn)),
        String::from_utf8_lossy(pure_nvme::wire::bytes::trim_ascii(&id.fr)),
        id.nn,
        id.sgls
    );
    let ns = sim
        .run(ctrl.identify_namespace(&sim, 1, &mut idbuf))
        .expect("identify ns");
    println!(
        "namespace 1: {} blocks of {} bytes",
        ns.nsze,
        ns.block_size().unwrap()
    );

    let pairs = sim
        .run(ctrl.set_io_queue_count(&sim, 2))
        .expect("queue count");
    sim.run(ctrl.configure_async_events(&sim)).expect("aen");
    println!("granted {pairs} I/O queue pairs");

    let geo = ctrl.geometry();
    let sq = sim.alloc(geo.sq_bytes(), 4096);
    let cq = sim.alloc(geo.cq_bytes(), 4096);
    let mut pair = IoQueuePair::new(1, sq, cq, ctrl.mmio_handle(), &geo).expect("pair");
    sim.run(ctrl.create_io_queue_pair(&sim, &mut pair, Some(1)))
        .expect("create pair");
    println!("queue pair 1 live, depth {}", pair.depth());

    let bs = ns.block_size().unwrap() as usize;
    let len = 3 * 4096 + bs; // more than two pages: needs a PRP list
    let mut data = sim.alloc(len, 4096);
    let mut list = sim.alloc(4096, 4096);
    let payload: Vec<u8> = (0..len).map(|i| (i % 251) as u8).collect();
    data.write_bytes(0, &payload);
    let prps = build_contiguous_prps(PageSize::SHIFT_4K, data.bus_addr(), len, Some(&mut list))
        .expect("prps");
    let nlb = (len / bs) as u32;

    let write = prps
        .apply(ReadWrite::new(1, 16, nlb).write().unwrap())
        .with_cid(1);
    pair.submit(&sim, &write).expect("submit");
    sim.tick();
    for c in pair.completions(&sim) {
        println!("write cid={} status={:?}", c.cid, c.status);
    }

    data.write_bytes(0, &vec![0u8; len]);
    let read = prps
        .apply(ReadWrite::new(1, 16, nlb).read().unwrap())
        .with_cid(2);
    pair.submit(&sim, &read).expect("submit");
    sim.tick();
    for c in pair.completions(&sim) {
        println!("read  cid={} status={:?}", c.cid, c.status);
    }
    let mut back = vec![0u8; len];
    data.read_bytes(0, &mut back);
    println!("read back matches: {}", back == payload);

    pair.submit(&sim, &nvm::flush(1).with_cid(3))
        .expect("submit");
    sim.tick();
    for c in pair.completions(&sim) {
        println!("flush cid={} status={:?}", c.cid, c.status);
    }

    sim.run(ctrl.delete_io_queue_pair(&sim, &mut pair))
        .expect("delete pair");
    sim.run(ctrl.shutdown(&sim)).expect("shutdown");
    println!(
        "shutdown complete, state {:?}, {:?} virtual elapsed",
        ctrl.state(),
        sim.now().since(pure_sim::Instant::ZERO)
    );
    assert!(back == payload);
}
