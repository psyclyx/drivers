//! The whole driver with no operating system underneath: `halos-bnxt`'s
//! controller, HWRM channel, notification queue and one queue pair
//! driving the NetXtreme model's firmware through `halos-sim`, built for
//! `wasm32-wasip1` and run under wasmtime (or natively). Bring-up of a
//! BCM57508 (P5), frames out and back over loopback with notifications
//! routed by handle, a jumbo frame through the aggregation ring, a
//! stopped heartbeat and Linux's recovery with the host reset, then
//! teardown.
//!
//!     cargo build -p halos-bnxt-model --example bnxt_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/bnxt_wasm_demo.wasm

use bnxt::ctrl::{Config, Controller, Resources, RingCfg, Vnic};
use bnxt::health::Escalation;
use bnxt::hwrm::DMA_BYTES;
use bnxt::quirks::BROADCOM;
use bnxt::wire::cmd::rx_mask;
use bnxt::wire::cmpl::AsyncCmpl;
use bnxt::wire::event::id;
use bnxt::{Notice, Nq, Reaction, RxQueue, TxFlags, TxQueue};
use bnxt_model::{BAR1, BnxtModel, Fault, ModelConfig};
use hw::time::s;
use hw::{DmaBuffer, PciId, PciKey, Segment, Window};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

type S = Sim<BnxtModel>;
type M = SimMmio<BnxtModel>;
type B1 = Window<SimMmio<BnxtModel>>;
type D = SimDma<BnxtModel>;
type Ctrl = Controller<M, D>;

const LOG: u8 = 6;
const BUF: usize = 2048;
const AGG: usize = 4096;
const TX: u64 = 0x0100_0000;
const RX: u64 = 0;

struct Pair {
    ev: Nq<B1, D>,
    nq: Nq<B1, D>,
    tx: TxQueue<B1, D>,
    rx: RxQueue<B1, D>,
    bufs: Vec<D>,
    aggs: Vec<D>,
    vnic: Vnic,
}

fn bar1(sim: &S) -> B1 {
    Window::new(sim.mmio(), BAR1)
}

fn fill(p: &mut Pair) {
    while p.rx.missing() > 0 {
        let b = &p.bufs[usize::from(p.rx.next_slot())];
        p.rx.post(Segment::new(b.bus_addr(), BUF as u32)).unwrap();
    }
    while p.rx.agg_missing() > 0 {
        let b = &p.aggs[usize::from(p.rx.next_agg_slot().unwrap())];
        p.rx.post_agg(Segment::new(b.bus_addr(), AGG as u32))
            .unwrap();
    }
}

fn open(sim: &S, ctrl: &mut Ctrl) -> Pair {
    sim.run(ctrl.enable(sim)).expect("enable");
    let d = ctrl.detected();
    println!(
        "firmware {}.{}.{}.{}, HWRM {}.{}.{}, chip {:#06x} ({:?}), MAC {:02x?}",
        d.ver.fw.0,
        d.ver.fw.1,
        d.ver.fw.2,
        d.ver.fw.3,
        d.ver.intf.0,
        d.ver.intf.1,
        d.ver.intf.2,
        d.ver.chip_num,
        d.generation,
        d.caps.mac
    );
    if let Some(p) = d.backing_store {
        println!(
            "backing store: {} context pages, CFG enables {:#x}",
            p.pages, p.enables
        );
    }
    sim.run(ctrl.reserve(
        sim,
        Resources {
            tx: 1,
            rx: 2,
            cp: 2,
            nq: 2,
            stat: 1,
            vnic: 1,
            rss_ctx: 1,
            grp: 0,
        },
    ))
    .unwrap();
    let mut ev = Nq::new(sim.alloc(Nq::<B1, D>::bytes(6), 4096), bar1(sim), 6).unwrap();
    sim.run(ctrl.alloc_nq(sim, &mut ev, 0)).unwrap();
    sim.run(ctrl.set_async_event_ring(sim, &ev)).unwrap();
    let mut nq = Nq::new(sim.alloc(Nq::<B1, D>::bytes(8), 4096), bar1(sim), 8).unwrap();
    let nqid = sim.run(ctrl.alloc_nq(sim, &mut nq, 1)).unwrap();
    let stats = sim.alloc(512, 64);
    let stat = sim
        .run(ctrl.alloc_stat_ctx(sim, stats.bus_addr(), 512))
        .unwrap();
    let rc = |logical_id, handle| RingCfg {
        logical_id,
        agg_logical_id: 3,
        nq: Some(nqid),
        handle,
        stat_ctx: stat,
    };
    let mut tx = TxQueue::new(
        sim.alloc(TxQueue::<B1, D>::ring_bytes(LOG), 4096),
        sim.alloc(TxQueue::<B1, D>::cq_bytes(LOG), 4096),
        bar1(sim),
        LOG,
        LOG,
    )
    .unwrap();
    sim.run(ctrl.alloc_tx(sim, &mut tx, rc(1, TX))).unwrap();
    let rx = RxQueue::new(
        sim.alloc(RxQueue::<B1, D>::ring_bytes(LOG), 4096),
        sim.alloc(RxQueue::<B1, D>::cq_bytes(LOG + 2), 4096),
        bar1(sim),
        LOG,
        LOG + 2,
        BUF as u16,
    )
    .unwrap()
    .with_agg(
        sim.alloc(RxQueue::<B1, D>::ring_bytes(LOG), 4096),
        LOG,
        AGG as u16,
    )
    .unwrap();
    let mut p = Pair {
        ev,
        nq,
        tx,
        rx,
        bufs: (0..1 << LOG).map(|_| sim.alloc(BUF, 64)).collect(),
        aggs: (0..1 << LOG).map(|_| sim.alloc(AGG, 64)).collect(),
        vnic: Vnic { id: 0 },
    };
    fill(&mut p);
    sim.run(ctrl.alloc_rx(sim, &mut p.rx, rc(2, RX))).unwrap();
    p.vnic = sim.run(ctrl.alloc_vnic(sim, &p.rx)).unwrap();
    let mac = ctrl.detected().mac();
    sim.run(ctrl.add_l2_filter(sim, p.vnic, mac)).unwrap();
    sim.run(ctrl.set_rx_mask(sim, p.vnic, rx_mask::BCAST))
        .unwrap();
    p.tx.rearm(sim);
    p.rx.rearm(sim);
    p.nq.arm(sim);
    p.ev.arm(sim);
    let l = sim.run(ctrl.update_link(sim)).unwrap();
    println!(
        "link {}, {} Mb/s; state {:?}",
        if l.is_up() { "up" } else { "down" },
        l.speed_mbps,
        ctrl.state()
    );
    p
}

#[allow(clippy::many_single_char_names)]
fn service(sim: &S, p: &mut Pair) -> Vec<Vec<u8>> {
    let mut got = Vec::new();
    while let Some(n) = p.nq.poll(sim) {
        match n {
            Notice::Cq { handle: TX, toggle } => {
                p.tx.note_toggle(toggle);
                while let Some(d) = p.tx.reap(sim) {
                    let d = d.unwrap();
                    println!("  sent: {} BDs released, head {}", d.freed, d.head);
                }
                p.tx.rearm(sim);
            }
            Notice::Cq { handle: RX, toggle } => {
                p.rx.note_toggle(toggle);
                while let Some(r) = p.rx.receive(sim) {
                    let r = r.unwrap();
                    let b = &p.bufs[usize::from(r.slot)];
                    b.sync_for_cpu(0, usize::from(r.len));
                    let mut f = vec![0u8; usize::from(r.len)];
                    b.read_bytes(0, &mut f);
                    while let Some(a) = p.rx.take_agg(sim) {
                        let a = a.unwrap();
                        let b = &p.aggs[usize::from(a.slot)];
                        b.sync_for_cpu(0, usize::from(a.len));
                        let mut x = vec![0u8; usize::from(a.len)];
                        b.read_bytes(0, &mut x);
                        f.extend(x);
                    }
                    println!(
                        "  received {} bytes in slot {} (+{} aggregation buffers)",
                        f.len(),
                        r.slot,
                        r.agg_bufs
                    );
                    got.push(f);
                }
                fill(p);
                p.rx.ring(sim);
                p.rx.rearm(sim);
            }
            other => println!("  {other:?}"),
        }
    }
    p.nq.arm(sim);
    got
}

fn main() {
    let sim = Sim::new(
        BnxtModel::new(ModelConfig {
            loopback: true,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let cfg = Config::for_pci(PciKey::new(PciId::new(BROADCOM, 0x1750))).unwrap();
    println!("{}", cfg.board.name);
    let mut ctrl = Controller::new(sim.mmio(), sim.alloc(DMA_BYTES, 4096), cfg).unwrap();
    // Thor keeps its contexts in host memory: 64 pages is plenty here.
    ctrl.set_context_memory(sim.alloc(64 * 4096, 4096)).unwrap();
    let mut p = open(&sim, &mut ctrl);
    let mac = ctrl.detected().mac().octets();

    for (i, len) in [64usize, 1514, 9000].into_iter().enumerate() {
        let mut f: Vec<u8> = (0..len).map(|k| (k as u8) ^ (i as u8)).collect();
        f[..6].copy_from_slice(&mac);
        let mut b = sim.alloc(len, 64);
        b.write_bytes(0, &f);
        b.sync_for_device(0, len);
        // Jumbo frames go out as two buffers with a checksum request.
        let segs: Vec<Segment> = if len > 4096 {
            vec![
                Segment::new(b.bus_addr(), 4000),
                Segment::new(b.bus_addr_at(4000), (len - 4000) as u32),
            ]
        } else {
            vec![Segment::new(b.bus_addr(), len as u32)]
        };
        let flags = TxFlags {
            l4_csum: len > 4096,
            ..TxFlags::default()
        };
        let h = p.tx.transmit(&sim, &segs, flags).unwrap();
        println!("transmit {len} bytes: slot {}, {} BDs", h.slot, h.bds);
        sim.tick();
        let got = service(&sim, &mut p);
        assert_eq!(got, [f], "loopback mangled the frame");
    }

    // The firmware arms the watchdog, then its heartbeat stops.
    let mut health = ctrl.health_monitor().expect("error recovery");
    sim.with_device(|m, cx| {
        m.send_event(
            cx,
            AsyncCmpl {
                event_id: id::ERROR_RECOVERY,
                data1: 3,
                data2: 0,
                timestamp_lo: 0,
                timestamp_hi: 0,
            },
        )
    });
    let mut primary = false;
    while let Some(Notice::Event(e)) = p.ev.poll(&sim) {
        if let Reaction::Watchdog {
            enabled: true,
            primary: pr,
        } = ctrl.on_event(e)
        {
            primary = pr;
            println!("watchdog armed, status {:x?}", health.arm(ctrl.mmio(), pr));
        }
    }
    sim.with_device(|m, _| m.inject(Fault::HeartbeatStop));
    let esc = loop {
        sim.advance(s(1));
        let poll = health.poll(ctrl.mmio(), sim.now());
        if poll.escalation != Escalation::None {
            break poll.escalation;
        }
    };
    println!("health: {esc:?}");
    let Escalation::Recover {
        min_wait, max_wait, ..
    } = esc
    else {
        panic!("{esc:?}")
    };
    drop(p);
    sim.run(ctrl.recover(&sim, primary, min_wait, max_wait))
        .expect("recover");
    println!(
        "recovered after {} chip reset(s); state {:?}",
        sim.with_device(|m, _| m.reset_count()),
        ctrl.state()
    );
    let mut p = open(&sim, &mut ctrl);
    let mut f = vec![0x5a; 128];
    f[..6].copy_from_slice(&mac);
    let mut b = sim.alloc(128, 64);
    b.write_bytes(0, &f);
    b.sync_for_device(0, 128);
    p.tx.transmit(&sim, &[Segment::new(b.bus_addr(), 128)], TxFlags::default())
        .unwrap();
    sim.tick();
    assert_eq!(service(&sim, &mut p), [f]);

    // Teardown in Linux's order.
    sim.run(ctrl.free_vnic(&sim, p.vnic)).unwrap();
    sim.run(ctrl.free_rx(&sim, &mut p.rx)).unwrap();
    sim.run(ctrl.free_tx(&sim, &mut p.tx)).unwrap();
    sim.run(ctrl.free_nq(&sim, &mut p.nq)).unwrap();
    sim.run(ctrl.free_nq(&sim, &mut p.ev)).unwrap();
    sim.run(ctrl.close(&sim)).unwrap();
    println!(
        "closed: state {:?}, {} rings left on the device, {} malformed doorbells",
        ctrl.state(),
        sim.with_device(|m, _| m.rings()),
        sim.with_device(|m, _| m.db_errors())
    );
}
