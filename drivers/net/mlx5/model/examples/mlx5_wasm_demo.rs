//! The whole driver with no operating system underneath: `halos-mlx5`'s
//! controller, command queue, firmware pages, event queues and one
//! Ethernet queue pair driving the ConnectX model's firmware through
//! `halos-sim`, built for `wasm32-wasip1` and run under wasmtime (or
//! natively). Bring-up, a page request served while a command waits, a
//! frame out and back in over loopback, a health syndrome and Linux's
//! recovery, then teardown with every firmware page returned.
//!
//!     cargo build -p halos-mlx5-model --example mlx5_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/mlx5_wasm_demo.wasm

use hw::{DmaBuffer, PciId, PciKey, Segment};
use mlx5::cmdq::{MIN_BLOCKS_PER_SLOT, mailbox_bytes};
use mlx5::ctrl::{Config, Controller};
use mlx5::eq::Eq;
use mlx5::health::Escalation;
use mlx5::regs::health_synd;
use mlx5::rx::RxQueue;
use mlx5::steering::TtcDests;
use mlx5::tx::{TxDone, TxFlags, TxQueue};
use mlx5::wire::Event;
use mlx5::wire::ifc::opcode;
use mlx5_model::{Fault, Mlx5Model, ModelConfig, RegionPool};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

type S = Sim<Mlx5Model>;
type M = SimMmio<Mlx5Model>;
type D = SimDma<Mlx5Model>;
type Ctrl = Controller<M, D, RegionPool>;

const LOG_Q: u8 = 5;

fn bring_up(sim: &S, ctrl: &mut Ctrl) {
    sim.run(ctrl.enable(sim)).expect("enable");
    sim.run(ctrl.open(sim)).expect("open");
    let d = ctrl.detected();
    println!(
        "firmware {}.{}.{}, ISSI {}, command queue 2^{} x {} bytes, {} boot + {} init pages",
        d.fw.major,
        d.fw.minor,
        d.fw.subminor,
        d.issi,
        d.log_cmdq_size,
        1 << d.log_cmdq_stride,
        d.boot_pages,
        d.init_pages
    );
    sim.run(ctrl.alloc_uar(sim)).expect("uar");
    // After a recovery the controller still holds the (reset) async EQ.
    let eq = ctrl.take_async_eq().unwrap_or_else(|| {
        Eq::new(sim.alloc(Eq::<M, D>::bytes(6), 4096), ctrl.mmio_handle(), 6).unwrap()
    });
    ctrl.attach_async_eq(eq);
    sim.run(ctrl.start_async_events(sim, 0))
        .expect("async events");
}

fn main() {
    let sim = Sim::new(
        Mlx5Model::new(ModelConfig {
            loopback: true,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let cfg = Config::for_pci(PciKey::new(PciId::new(hw::pci::vendor::MELLANOX, 0x101d))).unwrap();
    println!("probe: {} ({:?})", cfg.board.name, cfg.quirks);
    let pool_mem = sim.alloc(256 * 4096, 4096);
    let mut ctrl: Ctrl = Controller::new(
        sim.mmio(),
        sim.alloc(4096, 4096),
        sim.alloc(mailbox_bytes(MIN_BLOCKS_PER_SLOT), 1024),
        RegionPool::new(pool_mem.bus_addr(), 256),
        cfg,
    )
    .expect("attach");
    bring_up(&sim, &mut ctrl);
    let mut health = ctrl.health_monitor();

    // A completion EQ, the shared objects, a queue pair and a TIR; the
    // firmware wants 16 more pages before it creates the PD.
    sim.with_device(|m, _| {
        m.inject(Fault::CmdNeedsPages {
            opcode: opcode::ALLOC_PD,
            pages: 16,
        });
    });
    let mut eq = Eq::new(sim.alloc(Eq::<M, D>::bytes(6), 4096), ctrl.mmio_handle(), 6).unwrap();
    let eqn = sim.run(ctrl.create_eq(&sim, &mut eq, 1)).expect("comp eq");
    let res = sim.run(ctrl.create_eth_resources(&sim)).expect("resources");
    println!(
        "page request served while ALLOC_PD waited: the firmware holds {} pages",
        ctrl.pages_given()
    );
    let mut tx = TxQueue::new(
        sim.alloc(TxQueue::<M, D>::sq_bytes(LOG_Q), 4096),
        sim.alloc(TxQueue::<M, D>::cq_bytes(LOG_Q), 4096),
        ctrl.mmio_handle(),
        LOG_Q,
    )
    .unwrap();
    let mut rx = RxQueue::new(
        sim.alloc(RxQueue::<M, D>::rq_bytes(LOG_Q), 4096),
        sim.alloc(RxQueue::<M, D>::cq_bytes(LOG_Q), 4096),
        ctrl.mmio_handle(),
        LOG_Q,
    )
    .unwrap();
    sim.run(ctrl.create_tx_queue(&sim, &mut tx, &res, eqn))
        .expect("sq");
    sim.run(ctrl.create_rx_queue(&sim, &mut rx, &res, eqn))
        .expect("rq");
    let tir = sim.run(ctrl.create_tir(&sim, &rx, &res)).expect("tir");
    let vport = sim.run(ctrl.query_nic_vport(&sim)).expect("vport");
    // receive steering: without a root flow table the device delivers nothing
    let steer = sim
        .run(ctrl.create_rx_steering(&sim, vport.mac, &TtcDests::direct(tir)))
        .expect("steering");
    let mtu = sim.run(ctrl.start_port(&sim, 1500)).expect("port");
    println!(
        "queues: SQ {:#x}, RQ {:#x}, TIR {tir:#x} on EQ {eqn}; MAC {}, MTU {mtu}; L2 table {:#x} (root) -> classifier {:#x}",
        tx.sqn().unwrap(),
        rx.rqn().unwrap(),
        vport.mac,
        steer.l2.id,
        steer.ttc.id,
    );

    let rx_buf = sim.alloc(2048, 64);
    rx.post(Segment::new(rx_buf.bus_addr(), 2048)).unwrap();
    rx.ring(&sim);
    // to our own address, so the L2 table accepts it on the way back in
    let frame: Vec<u8> = vport.mac.0.iter().copied().chain(6..96u8).collect();
    let mut tx_buf = sim.alloc(frame.len(), 64);
    tx_buf.write_bytes(0, &frame);
    tx_buf.sync_for_device(0, frame.len());
    tx.transmit(
        &sim,
        &[Segment::new(tx_buf.bus_addr(), 96)],
        TxFlags { csum: true },
    )
    .unwrap();
    sim.tick();
    eq.drain(&sim, |e| {
        if let Event::Completion { cqn } = e {
            println!("completion event on CQ {cqn:#x}");
        }
    });
    if let Some(Ok(TxDone::Sent { counter })) = tx.reap(&sim) {
        println!("sent WQE {counter}");
    }
    let r = rx.receive(&sim).unwrap().unwrap();
    rx_buf.sync_for_cpu(0, r.len as usize);
    let mut got = vec![0u8; r.len as usize];
    rx_buf.read_bytes(0, &mut got);
    println!(
        "received {} bytes into slot {} (checksums ok: {}), intact: {}",
        r.len,
        r.slot,
        r.csum_ok,
        got == frame
    );

    // The firmware reports a fatal error and asks for a reset.
    sim.with_device(|m, _| {
        m.inject(Fault::Health {
            synd: health_synd::FW_INTERNAL_ERR,
            rfr: true,
        });
    });
    if let Escalation::Recover { sensor } = health.poll(ctrl.mmio(), sim.now()).escalation {
        println!("health: {sensor:?}; recovering");
        sim.run(ctrl.recover(&sim, sensor)).expect("recover");
        for (lvl, line) in sim.logs().iter().rev().take(2).rev() {
            println!("  [{lvl:?}] {line}");
        }
        tx.reset();
        rx.reset();
        eq.reset();
        bring_up(&sim, &mut ctrl);
        println!(
            "recovered: {:?}, {} pages",
            ctrl.state(),
            ctrl.pages_given()
        );
    }
    sim.run(ctrl.teardown(&sim)).expect("teardown");
    println!(
        "teardown: {:?}, pages lent {}, firmware holds {}",
        ctrl.state(),
        ctrl.pool().lent(),
        sim.with_device(|m, _| m.pages_held())
    );
}
