//! The whole stack with no operating system underneath: `halos-rtw88`
//! probing an RTL8822BE model in `halos-sim` (power-on sequence, firmware
//! download through the reserved page and DDMA, the e-fuse and the feature
//! report), bringing it up (TX FIFO, H2C queue, general/PHY-DM info),
//! echoing a frame through the BE queue and the RX ring, asking the BT
//! firmware a question through an H2C mailbox, and restarting after a
//! firmware crash; built for `wasm32-wasip1` and run under wasmtime (or
//! natively; it is ordinary Rust).
//!
//!     cargo build -p halos-rtw88-model --example rtw88_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/rtw88_wasm_demo.wasm

#![allow(clippy::many_single_char_names)]

use hw::{DmaBuffer, PciKey, Segment};
use rtw88::ctrl::{C2hWait, Config, Controller, Escalation};
use rtw88::queue::TxQueue;
use rtw88::wire::h2c::{self, c2h};
use rtw88::wire::txdesc::TxDesc;
use rtw88::{RsvdPage, RxNext, RxRing, TxRing};
use rtw88_model::{ModelConfig, Rtw88Model, pci_config, test_firmware};
use sim::{DMA_BASE, Sim};

fn main() {
    let cfg = ModelConfig::rtl8822b();
    let pci = pci_config(&cfg);
    let config = Config::for_pci(PciKey::read_from(&pci)).expect("an rtw88 id");
    let chip = config.chip;
    println!(
        "{} ({}), firmware file {}",
        chip.name,
        PciKey::read_from(&pci).id,
        chip.fw_name
    );
    let sim = Sim::new(Rtw88Model::new(cfg), DMA_BASE);
    let mut ctrl = Controller::new(sim.mmio(), config).expect("attach");
    println!("cut {}, {} RF path(s)", ctrl.cut(), ctrl.rf_paths());

    let desc = chip.tx_pkt_desc_sz;
    let mut rsvd = RsvdPage::new(sim.alloc(16, 8), sim.alloc(48 + 4096, 8), desc).unwrap();
    let mut h2cq = TxRing::new(
        sim.mmio(),
        TxQueue::H2c,
        desc,
        sim.alloc(32 * 16, 8),
        sim.alloc(32 * 80, 8),
        32,
        80,
    )
    .unwrap();
    let mut beq = TxRing::new(
        sim.mmio(),
        TxQueue::Be,
        desc,
        sim.alloc(64 * 16, 8),
        sim.alloc(64 * 48, 8),
        64,
        48,
    )
    .unwrap();
    let mut rxq = RxRing::new(
        sim.mmio(),
        sim.alloc(32 * 8, 8),
        sim.alloc(32 * 2048, 8),
        32,
        2048,
    )
    .unwrap();
    let plans = [rsvd.plan(), h2cq.plan(), beq.plan(), rxq.plan()];
    let fw = test_firmware();

    // Probe: the e-fuse and the hardware feature report, then the PCIe PHY.
    let mut phy = vec![0u8; 1024];
    let mut log = vec![0u8; 1024];
    let p = sim
        .run(ctrl.probe(&sim, &plans, &mut rsvd, &fw, &mut phy, &mut log))
        .expect("probe");
    let m = p.efuse.mac_addr;
    println!(
        "MAC {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}, RFE {}, {:?}",
        m[0], m[1], m[2], m[3], m[4], m[5], p.efuse.rfe_option, p.hw_cap
    );
    sim.run(ctrl.init_pci(&sim, &pci)).expect("PCIe PHY");

    // Open.
    let v = sim
        .run(ctrl.bring_up(&sim, &plans, &mut rsvd, &mut h2cq, &fw))
        .expect("bring-up");
    println!(
        "firmware {v} running at {:?}, FIFO {:?}",
        sim.now(),
        ctrl.fifo().map(|l| l.rsvd_boundary)
    );

    // A frame out and back.
    let frame = b"pure rtw88 over halos-sim".to_vec();
    let mut buf = sim.alloc(64, 8);
    buf.write_bytes(0, &frame);
    buf.sync_for_device(0, frame.len());
    let d = TxDesc {
        tx_pkt_size: frame.len() as u16,
        offset: desc,
        ls: true,
        ..TxDesc::default()
    };
    let slot = beq
        .transmit(&d, Segment::new(buf.bus_addr(), frame.len() as u32))
        .unwrap();
    beq.kick(&sim);
    let irq = ctrl.irq_handle();
    let ev = irq.take_irq();
    println!(
        "interrupt: BE done {}, RX {}",
        ev.tx_done(TxQueue::Be),
        ev.rx()
    );
    println!(
        "reclaimed {:?} (sent in slot {slot})",
        beq.reclaim().unwrap().slots().collect::<Vec<_>>()
    );
    rxq.poll(&sim, 64).unwrap();
    while let RxNext::Buf(b) = rxq.next_buf() {
        let mut v = vec![0u8; usize::from(b.packet.map_or(0, |p| p.len))];
        rxq.read(&b, 0, &mut v);
        println!("echoed: {:?}", String::from_utf8_lossy(&v));
        rxq.release(&b);
    }
    rxq.publish(&sim);
    irq.enable(false);

    // A question for the BT firmware.
    let q = h2c::query_bt_mp_info(3, 0x00, 0, 0, 0);
    sim.run(ctrl.h2c_query(
        &sim,
        &q,
        &mut rxq,
        C2hWait {
            id: c2h::BT_MP_INFO,
            seq: Some(3),
        },
        |_, _, c| {
            println!(
                "BT MP info answered: C2H {:#04x} seq {} ({} bytes)",
                c.id, c.seq, c.len
            );
        },
        |_, _| {},
    ))
    .expect("C2H");

    // The firmware crashes: dump, stop, start over.
    sim.with_device(|m, _| m.crash());
    if irq.take_irq().c2h_cmd() && ctrl.on_c2h_cmd(&sim) == Ok(Escalation::Restart) {
        sim.run(ctrl.stop(&sim)).unwrap();
        h2cq.reset();
        beq.reset();
        rxq.reset();
        let v = sim
            .run(ctrl.bring_up(&sim, &plans, &mut rsvd, &mut h2cq, &fw))
            .expect("restart");
        println!("restarted firmware {v}: {:?}", ctrl.state());
    }
}
