//! The whole stack with no operating system underneath: `halos-rtw89`
//! bringing up an RTL8852BE model in `halos-sim` (power-on sequence,
//! download-mode DLE, PCIe pre-init, firmware download through the FWCMD
//! ring), echoing a frame through a TX data channel and RXQ, answering a
//! firmware echo command, and recovering a level-1 firmware error, built
//! for `wasm32-wasip1` and run under wasmtime (or natively; it is ordinary
//! Rust).
//!
//!     cargo build -p halos-rtw89-model --example rtw89_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/rtw89_wasm_demo.wasm

#![allow(clippy::many_single_char_names)]

use hw::{DmaBuffer, PciKey, Segment};
use rtw89::chip::{RxCh, TxCh};
use rtw89::ctrl::{Config, Controller};
use rtw89::ser::{self, SerAction};
use rtw89::wire::txwd::TxDesc;
use rtw89::{FwCmdRing, RxNext, RxRing, TxRing};
use rtw89_model::{ModelConfig, Rtw89Model, pci_config, test_firmware};
use sim::{DMA_BASE, Sim};

fn main() {
    let cfg = ModelConfig::rtl8852b();
    let pci = pci_config(&cfg);
    let config = Config::for_pci(PciKey::read_from(&pci)).expect("an rtw89 id");
    let chip = config.chip;
    let mut b = [0u8; 40];
    println!(
        "{} ({}), firmware file {}",
        chip.name,
        PciKey::read_from(&pci).id,
        chip.fw_name(chip.fw_format_max, &mut b)
    );
    let sim = Sim::new(Rtw89Model::new(cfg), DMA_BASE);
    let p = chip.pci;
    let mut ctrl = Controller::new(sim.mmio(), config).expect("attach");
    println!("cut {}", ctrl.cv());
    let mut fwcmd = FwCmdRing::new(
        sim.mmio(),
        &p.dma.tx[12],
        chip.fwcmd,
        sim.alloc(64 * 8, 8),
        sim.alloc(64 * 2048, 8),
        64,
    )
    .unwrap();
    let mut rxq = RxRing::new(
        sim.mmio(),
        RxCh::Rxq,
        &p.dma.rx[0],
        &p.rings,
        chip.rxd,
        false,
        sim.alloc(32 * 8, 8),
        sim.alloc(32 * 2048, 8),
        32,
        2048,
        1000,
    )
    .unwrap();
    let mut rpq = RxRing::new(
        sim.mmio(),
        RxCh::Rpq,
        &p.dma.rx[1],
        &p.rings,
        chip.rxd,
        false,
        sim.alloc(32 * 8, 8),
        sim.alloc(32 * 512, 8),
        32,
        512,
        1000,
    )
    .unwrap();
    let mut ach0: TxRing<_, _, 64> = TxRing::new(
        sim.mmio(),
        TxCh::Ach0,
        &p.dma.tx[0],
        &p.rings,
        sim.alloc(64 * 8, 8),
        sim.alloc(64 * 128, 128),
        64,
    )
    .unwrap();
    let plans = [fwcmd.plan(), rxq.plan(), rpq.plan(), ach0.plan()];
    let fw = test_firmware();
    let v = sim
        .run(ctrl.bring_up(&sim, &pci, &plans, &mut fwcmd, &fw))
        .expect("bring-up");
    println!("firmware {v} running at {:?}", sim.now());

    // A frame out and back.
    let frame: Vec<u8> = b"pure rtw89 over halos-sim".to_vec();
    let mut buf = sim.alloc(64, 8);
    buf.write_bytes(0, &frame);
    buf.sync_for_device(0, frame.len());
    let body = TxDesc {
        wd_page: true,
        pkt_size: frame.len() as u16,
        ..TxDesc::default()
    }
    .encode_v0();
    let h = ach0
        .transmit(&body, Segment::new(buf.bus_addr(), frame.len() as u32))
        .unwrap();
    ach0.kick(&sim);
    rxq.poll(&sim).unwrap();
    if let RxNext::Buf(rb) = rxq.next_buf().unwrap() {
        let mut v = vec![0u8; usize::from(rb.len)];
        rxq.read(&rb, 0, &mut v);
        println!("echoed: {:?}", String::from_utf8_lossy(&v));
        rxq.release(&rb);
    }
    rxq.publish(&sim);
    rpq.release_reports(&sim, |r| {
        let d = ach0.on_release(&r).unwrap();
        println!(
            "released page {} of {:?}: {:?}",
            d.handle.page, h.ch, d.status
        );
    })
    .unwrap();

    // A firmware echo command.
    sim.run(
        ctrl.h2c_command(&sim, &mut fwcmd, &mut rxq, 0, 1, 1, b"ping", |r, b| {
            let mut v = vec![0u8; usize::from(b.len)];
            r.read(b, 0, &mut v);
            println!("firmware answered: {:?}", String::from_utf8_lossy(&v[8..]));
        }),
    )
    .unwrap();

    // A level-1 firmware error, recovered.
    let irq = ctrl.irq_handle();
    sim.with_device(|m, cx| m.raise_error(cx.now(), ser::ERR_L1_ERR_DMAC));
    for _ in 0..3 {
        if !irq.take_irq().fw_error {
            break;
        }
        let err = sim.run(ctrl.fw_error(&sim)).unwrap();
        let plan = sim
            .run(ctrl.ser_handle(&sim, err, |a| {
                if a == SerAction::ResetRings {
                    fwcmd.reset();
                    rxq.reset();
                    rpq.reset();
                    ach0.reset(|_| {});
                }
            }))
            .unwrap()
            .unwrap();
        println!(
            "SER {err:#x}: {:?}, now {:?}",
            plan.escalation,
            ctrl.ser().state()
        );
        irq.enable();
        sim.advance(hw::time::ms(1));
    }
    println!("state {:?}", ctrl.state());
}
