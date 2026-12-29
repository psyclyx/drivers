//! The whole stack with no operating system underneath: `halos-mei`
//! bringing up the ME model in `halos-sim`, asking the fixed-address MKHI
//! client for the firmware version (what Linux's `mei_fwver()` does) and
//! echoing a fragmented message, built for `wasm32-wasip1` and run under
//! wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p halos-mei-model --example mei_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/mei_wasm_demo.wasm

use hw::PciKey;
use mei::ctrl::{Config, Controller};
use mei::{Inbound, Uuid};
use mei_model::{ECHO_UUID, MeiModel, ModelConfig, pci_config};
use sim::{DMA_BASE, Instant, Sim};

fn main() {
    let cfg = ModelConfig::default();
    let pci = pci_config(&cfg);
    let config = Config::for_pci(PciKey::read_from(&pci)).expect("an ME id");
    println!("board {} ({:?})", config.board.name, config.board.caps);
    let sim = Sim::new(MeiModel::new(cfg), DMA_BASE);
    let mut ctrl: Controller<_, 16> = Controller::new(sim.mmio(), config);
    ctrl.init_pci(&pci);
    let version = sim.run(ctrl.start(&sim)).expect("mei start");
    println!(
        "HBM {version}, features {:?}, host buffer {} slots, fw status {}",
        ctrl.features(),
        ctrl.detected().hbuf_depth,
        ctrl.detected().fw_status
    );
    for c in ctrl.clients().iter() {
        println!(
            "  client {:2} {} mtu {} fixed {} conns {}",
            c.addr,
            c.props.uuid,
            c.props.max_msg_length,
            c.props.fixed_address,
            c.props.max_connections
        );
    }
    let mut ignore = |_: Inbound<'_>| {};

    // MKHI GEN_GET_FW_VERSION through the fixed-address client.
    let mut mkhi = ctrl.open(&Uuid::MKHIF_FIX).expect("MKHI client");
    sim.run(ctrl.connect(&sim, &mut mkhi, &mut ignore))
        .expect("connect");
    sim.run(ctrl.send(&sim, &mut mkhi, &[0xff, 0x02, 0, 0], &mut ignore))
        .expect("send");
    let mut buf = [0u8; 64];
    let n = sim
        .run(ctrl.recv(&sim, &mut mkhi, &mut buf, &mut ignore))
        .expect("recv");
    let b = &buf[4..n];
    println!(
        "MKHI firmware version {}.{}.{}.{}",
        b[2],
        u16::from_le_bytes([b[0], b[1]]),
        u16::from_le_bytes([b[6], b[7]]),
        u16::from_le_bytes([b[4], b[5]])
    );
    ctrl.close(mkhi);

    // A message longer than the host buffer, echoed.
    let mut echo = ctrl.open(&ECHO_UUID).expect("echo client");
    sim.run(ctrl.connect(&sim, &mut echo, &mut ignore))
        .expect("connect");
    let msg: Vec<u8> = (0..1200u32).map(|i| i as u8).collect();
    sim.run(ctrl.send(&sim, &mut echo, &msg, &mut ignore))
        .expect("send");
    let mut back = vec![0u8; 2048];
    let n = sim
        .run(ctrl.recv(&sim, &mut echo, &mut back, &mut ignore))
        .expect("recv");
    println!(
        "echo: {} bytes out, {} back, equal: {}",
        msg.len(),
        n,
        back[..n] == msg[..]
    );
    sim.run(ctrl.disconnect(&sim, &mut echo, &mut ignore))
        .expect("disconnect");
    println!(
        "done after {:?} virtual, {} register accesses",
        sim.now().since(Instant::ZERO),
        sim.trace().len()
    );
}
