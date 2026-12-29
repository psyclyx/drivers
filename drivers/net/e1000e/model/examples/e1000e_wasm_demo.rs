//! The whole stack with no operating system underneath: `halos-e1000e`
//! driving the 82574L model through `halos-sim`, built for `wasm32-wasip1`
//! and run under wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p halos-e1000e-model --example e1000e_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/e1000e_wasm_demo.wasm

use core::time::Duration;

use e1000e::ctrl::{Config, Controller, LinkEvent, RxMode};
use e1000e::rx::{Rx, RxQueue};
use e1000e::tx::{Offload, Segment, TxFlags, TxQueue};
use e1000e::{Error, PciId};
use e1000e_model::{E1000eModel, Fault, ModelConfig};
use sim::{DmaBuffer, Instant, Sim};

const RING: u32 = 64;
const BUF: usize = 2048;

fn mac_str(m: &[u8]) -> String {
    m.iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(":")
}

fn main() {
    let sim = Sim::new(E1000eModel::new(ModelConfig::default()), sim::DMA_BASE);
    sim.set_tracing(false);
    let config = Config::for_pci(PciId::new(0x8086, 0x10d3).into()).expect("82574L");
    println!(
        "config: {:?} {:?} mtu {} rx {:?} itr {} int {:?}",
        config.board.mac,
        config.pci_id,
        config.mtu,
        config.rx_format,
        config.itr_setting,
        config.int_mode
    );
    let mut ctrl = Controller::new(sim.mmio(), None, config).expect("attach");

    sim.run(ctrl.reset(&sim)).expect("reset");
    println!(
        "reset done after {:?} virtual: PHY {:?} id {:#010x}, NVM {:?} {} words, quirks {:?}",
        sim.now().since(Instant::ZERO),
        ctrl.phy().kind,
        ctrl.phy().id,
        ctrl.nvm().kind,
        ctrl.nvm().word_size,
        ctrl.quirks()
    );
    sim.run(ctrl.validate_nvm_checksum(&sim))
        .expect("nvm checksum");
    let mac = sim.run(ctrl.read_mac_addr(&sim)).expect("mac");
    println!("nvm checksum valid; MAC {}", mac_str(&mac));

    let bytes = Controller::<sim::SimMmio<E1000eModel>>::ring_bytes(RING);
    let mut tx =
        TxQueue::new(sim.alloc(bytes, 4096), ctrl.mmio_handle(), 0, RING).expect("tx ring");
    let mut rx = RxQueue::new(
        sim.alloc(bytes, 4096),
        ctrl.mmio_handle(),
        0,
        RING,
        ctrl.rx_options(),
    )
    .expect("rx ring");
    sim.run(ctrl.configure(&sim, &mut tx, &mut rx, RxMode::default()))
        .expect("configure");
    let bufs: Vec<_> = (0..RING as usize - 1).map(|_| sim.alloc(BUF, 64)).collect();
    let posted = rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    rx.ring_doorbell(&sim).expect("rdt");
    ctrl.up(&sim);
    println!(
        "rings configured: {RING} descriptors each, {posted} rx buffers posted, state {:?}",
        ctrl.state()
    );

    let mut up = None;
    for _ in 0..100 {
        match sim.run(ctrl.watchdog(&sim, sim.now())).expect("watchdog").0 {
            LinkEvent::Up { speed, duplex } => {
                up = Some((speed, duplex));
                break;
            }
            _ => sim.advance(Duration::from_millis(50)),
        }
    }
    let (speed, duplex) = up.expect("link");
    println!(
        "link up: {} Mbps {duplex:?} duplex, flow control {:?}, after {:?} virtual",
        speed.mbps(),
        ctrl.mac().fc.current_mode,
        sim.now().since(Instant::ZERO)
    );

    // Transmit an ARP request with a checksum-offload context for show.
    let mut frame = vec![0u8; 60];
    frame[..6].copy_from_slice(&[0xff; 6]);
    frame[6..12].copy_from_slice(&mac);
    frame[12..14].copy_from_slice(&0x0806u16.to_be_bytes());
    let mut fbuf = sim.alloc(frame.len(), 64);
    fbuf.write_bytes(0, &frame);
    let h = tx
        .transmit(
            &sim,
            core::iter::once(Segment::new(fbuf.bus_addr(), 60)),
            TxFlags::default(),
        )
        .expect("transmit");
    let sent = sim
        .with_device(|m, _| m.take_transmitted())
        .expect("on the wire");
    let st = tx.reclaim(&sim, &h).expect("DD");
    println!(
        "tx: {} bytes in {} descriptor(s), status {st:?}, {} bytes on the wire",
        frame.len(),
        h.count,
        sent.len()
    );
    let tso = TxFlags {
        offload: Offload::Checksum {
            start: 34,
            offset: 16,
            tcp: true,
        },
        ..TxFlags::default()
    };
    let h = tx
        .transmit(
            &sim,
            core::iter::once(Segment::new(fbuf.bus_addr(), 60)),
            tso,
        )
        .expect("transmit");
    println!(
        "tx with checksum offload: {} descriptors (context + data), reclaimed {}",
        h.count,
        tx.reclaim(&sim, &h).is_some()
    );

    // Receive a frame from the wire.
    let mut reply = vec![0u8; 300];
    reply[..6].copy_from_slice(&mac);
    reply[6..12].copy_from_slice(&[0x52, 0x55, 0x0a, 0x00, 0x02, 0x02]);
    reply[12..14].copy_from_slice(&0x0800u16.to_be_bytes());
    for (i, b) in reply[14..].iter_mut().enumerate() {
        *b = i as u8;
    }
    assert!(sim.with_device(|m, bus| m.inject_frame(bus, &reply)));
    sim.tick();
    match rx.receive(&sim) {
        Some(Rx::Frame(f)) => {
            let mut got = vec![0u8; usize::from(f.len)];
            bufs[f.slot.0 as usize].read_bytes(0, &mut got);
            println!(
                "rx: {} bytes in slot {}, checksum {:?}, matches: {}",
                f.len,
                f.slot.0,
                f.checksum,
                got == reply
            );
            rx.post(bufs[f.slot.0 as usize].bus_addr());
            rx.ring_doorbell(&sim).expect("rdt");
        }
        other => panic!("unexpected {other:?}"),
    }
    let irq = ctrl.irq_handle().take_irq();
    ctrl.on_irq(&irq);
    let ev = irq.events;
    println!("icr: tx {} rx {} link {}", ev.tx, ev.rx, ev.link_change);

    // A fault: the PHY stops answering; the driver reports it in Linux's time.
    sim.with_device(|m, _| m.inject(Fault::MdicNeverReady));
    let t0 = sim.now();
    let r = sim.run(ctrl.read_phy(&sim, 1));
    println!(
        "phy read with MDIC stuck: {} after {:?}",
        r.err().map_or("ok".into(), |e: Error| e.to_string()),
        sim.now().since(t0)
    );

    sim.run(ctrl.down(&sim));
    println!(
        "down: state {:?}, {:?} virtual elapsed",
        ctrl.state(),
        sim.now().since(Instant::ZERO)
    );
}
