//! The whole NVMe/TCP stack with no operating system and no network
//! underneath: `halos-nvme-tcp` talking to the target model over in-memory
//! streams through `halos-sim`, built for `wasm32-wasip1` and run under
//! wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p halos-nvme-tcp-model --example nvme_tcp_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/nvme_tcp_wasm_demo.wasm

use nvme_spec::fabrics::Nqn;
use nvme_spec::nvm::ReadWrite;
use nvme_tcp::queue::{Data, Payload, Queue};
use nvme_tcp::wire::Digests;
use nvme_tcp::{Config, Controller};
use nvme_tcp_model::{ModelConfig, Target};
use sim::{DMA_BASE, Sim};

/// One write buffer and one read buffer, by command id.
struct Buffers {
    write: (u16, Vec<u8>),
    read: (u16, Vec<u8>),
}

impl Payload for Buffers {
    fn source(&mut self, cid: u16, offset: u32) -> &[u8] {
        if cid == self.write.0 {
            &self.write.1[offset as usize..]
        } else {
            &[]
        }
    }
    fn sink(&mut self, cid: u16, offset: u32) -> &mut [u8] {
        if cid == self.read.0 {
            &mut self.read.1[offset as usize..]
        } else {
            &mut []
        }
    }
}

#[allow(clippy::many_single_char_names)]
fn main() {
    let m = ModelConfig::default();
    let host = Nqn::new(b"nqn.2014-08.org.nvmexpress:uuid:wasm-demo").unwrap();
    let subsys = Nqn::new(m.subnqn.as_bytes()).unwrap();
    let cfg = Config {
        digests: Digests::BOTH,
        ..Config::linux(host, subsys, [7; 16])
    };
    let sim = Sim::new(Target::new(m), DMA_BASE);
    let mut ctrl: Controller<_, 32> = Controller::new(Target::connect(&sim), cfg);

    sim.run(ctrl.connect(&sim)).expect("connect");
    sim.run(ctrl.enable(&sim)).expect("enable");
    let mut idbuf = vec![0u8; 4096];
    let id = sim
        .run(ctrl.identify_controller(&sim, &mut idbuf))
        .expect("identify");
    println!(
        "controller {} live after {:?} virtual: mn={:?} ioccsz={} maxcmd={}",
        ctrl.cntlid(),
        sim.now().since(sim::Instant::ZERO),
        String::from_utf8_lossy(nvme_spec::identify::trim_ascii(&id.mn)),
        id.ioccsz,
        id.maxcmd
    );
    let n = sim.run(ctrl.set_io_queue_count(&sim, 1)).expect("queues");
    let mut q: Queue<_, 16> = Queue::new(Target::connect(&sim), ctrl.io_queue_params(1).unwrap());
    sim.run(ctrl.connect_io_queue(&sim, &mut q))
        .expect("connect I/O queue");
    println!("{n} I/O queue(s), MAXH2CDATA {}", q.maxh2cdata());

    let data: Vec<u8> = (0..32 * 1024u32).map(|i| (i * 7) as u8).collect();
    let w = q
        .submit(
            ReadWrite::new(1, 0, 64).write().unwrap(),
            Data::ToController(data.len() as u32),
        )
        .unwrap();
    let mut bufs = Buffers {
        write: (w, data.clone()),
        read: (u16::MAX, vec![0; data.len()]),
    };
    // Commands in flight together are unordered: the read goes out once
    // the write has completed.
    let mut done = 0;
    while done < 2 {
        if done == 1 && bufs.read.0 == u16::MAX {
            bufs.read.0 = q
                .submit(
                    ReadWrite::new(1, 0, 64).read().unwrap(),
                    Data::FromController(data.len() as u32),
                )
                .unwrap();
        }
        match q.poll(&mut bufs).expect("I/O") {
            Some(c) => {
                println!("command {:#06x} completed: {}", c.cid, c.status);
                done += 1;
            }
            None => sim.advance(core::time::Duration::from_micros(10)),
        }
    }
    assert!(bufs.read.1 == data, "read back what was written");
    let (r2ts, h2c, c2h) = sim.with_device(|t, _| (t.r2ts(), t.h2c_pdus(), t.c2h_pdus()));
    println!(
        "32 KiB written ({r2ts} R2T, {h2c} H2CData) and read back ({c2h} C2HData) with digests"
    );
    sim.run(ctrl.shutdown(&sim)).expect("shutdown");
    println!(
        "shut down at {:?} virtual",
        sim.now().since(sim::Instant::ZERO)
    );
}
