//! The whole stack with no operating system underneath: `halos-r8169`
//! driving the RTL8168h model through `halos-sim`, built for `wasm32-wasip1`
//! and run under wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p halos-r8169-model --example r8169_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/r8169_wasm_demo.wasm

use hw::PciId;
use hw::pci::PCI_CAP_ID_EXP;
use hw::pci::PciKey;
use r8169::ctrl::{Config, Controller, LinkEvent};
use r8169::rx::RxQueue;
use r8169::tx::{Segment, TxQueue};
use r8169::wire::{RxVerdict, TxOpts};
use r8169_model::{Chip, Fault, ModelConfig, R8169Model};
use sim::pci::ConfigBytes;
use sim::{DmaBuffer, Instant, Sim};

const RING: u32 = 64;

fn mac_str(m: &[u8]) -> String {
    m.iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(":")
}

fn main() {
    for chip in [
        Chip::Rtl8168h,
        Chip::Rtl8125b,
        Chip::Rtl8169sc,
        Chip::Rtl8127a,
    ] {
        run(chip);
    }
}

fn run(chip: Chip) {
    let sim = Sim::new(
        R8169Model::new(ModelConfig {
            chip,
            ..ModelConfig::default()
        }),
        sim::DMA_BASE,
    );
    sim.set_tracing(false);
    let mut pci = ConfigBytes::new().with_id(PciId::new(0x10ec, chip.device_id()));
    pci.add_capability(PCI_CAP_ID_EXP, 0x3c, &[0x02, 0x00]);
    let config = Config::for_pci(PciKey::read_from(&pci)).expect("in rtl8169_pci_tbl");
    let mut ctrl = Controller::new(sim.mmio(), config).expect("attach");
    println!(
        "{:?}: {} ({}), XID {:x}",
        chip,
        ctrl.chip_info().name,
        ctrl.mac_version().linux_name(),
        ctrl.xid().0
    );

    sim.run(ctrl.reset(&sim)).expect("reset");
    let mac = sim
        .run(ctrl.read_mac_addr(&sim))
        .expect("mac")
        .expect("valid");
    sim.run(ctrl.set_mac_addr(&sim, mac)).expect("rar");
    println!(
        "  reset after {:?} virtual; MAC {}",
        sim.now().since(Instant::ZERO),
        mac_str(&mac)
    );

    let bytes = Controller::<sim::SimMmio<R8169Model>>::ring_bytes(RING);
    let mut tx = TxQueue::new(sim.alloc(bytes, 256), ctrl.mmio_handle(), RING, ctrl.chip())
        .expect("tx ring");
    let rx_bytes = Controller::<sim::SimMmio<R8169Model>>::rx_ring_bytes(RING);
    let mut rx = RxQueue::new(sim.alloc(rx_bytes, 256), RING, ctrl.rx_options()).expect("rx ring");
    let bufs: Vec<_> = (0..RING).map(|_| sim.alloc(16 << 10, 64)).collect();
    rx.fill(&sim, bufs.iter().map(DmaBuffer::bus_addr));
    sim.run(ctrl.up(&sim, &pci, None, &mut tx, core::slice::from_mut(&mut rx)))
        .expect("up");

    let mut link = LinkEvent::NoChange;
    for _ in 0..100 {
        sim.tick();
        link = sim.run(ctrl.check_link(&sim)).expect("link");
        if link != LinkEvent::NoChange {
            break;
        }
        sim.advance(core::time::Duration::from_millis(50));
    }
    println!(
        "  up; link {link:?} at {:?}",
        sim.now().since(Instant::ZERO)
    );

    // Transmit a frame and reclaim it.
    let mut f = vec![0xffu8; 6];
    f.extend_from_slice(&mac);
    f.extend_from_slice(&[0x88, 0xb5]);
    f.extend_from_slice(&[0x5a; 100]);
    let mut buf = sim.alloc(f.len(), 64);
    buf.write_bytes(0, &f);
    let h = tx
        .transmit(
            &sim,
            core::iter::once(Segment::new(buf.bus_addr(), f.len() as u32)),
            TxOpts::default(),
        )
        .expect("transmit");
    let sent = sim
        .with_device(|m, _| m.take_transmitted())
        .expect("on the wire");
    println!(
        "  sent {} bytes; reclaimed {}",
        sent.bytes.len(),
        tx.reclaim(&sim, &h)
    );

    // Receive one, and one with a CRC error.
    let mut back = mac.to_vec();
    back.extend_from_slice(&[0x52, 0x55, 0x0a, 0, 2, 2, 0x88, 0xb5]);
    back.extend_from_slice(&[0xa5; 200]);
    for fault in [None, Some(Fault::RxCrcError)] {
        sim.with_device(|m, bus| {
            if let Some(x) = fault {
                m.inject(x);
            }
            m.inject_frame(bus, &back)
        });
        let r = rx.receive(&sim).expect("received");
        match r.verdict {
            RxVerdict::Deliver { len, checksum } => {
                println!("  received {len} bytes ({checksum:?})");
            }
            other => println!("  received a frame the driver drops: {other:?}"),
        }
        rx.post(&sim, r.slot, rx.addr_at(r.slot));
    }
    let ev = ctrl.irq_handle().take_irq();
    println!(
        "  interrupt: rx {} tx {} link {}",
        ev.rx, ev.tx, ev.link_change
    );
    ctrl.irq_enable();

    sim.run(ctrl.down(&sim, &pci, &mut tx)).expect("down");
    println!("  down; state {:?}", ctrl.state());
}
