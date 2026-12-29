//! The whole stack with no operating system underneath: `halos-mt76`
//! bringing up the MT7921 model in `halos-sim` (ownership, subsystem
//! reset, WFDMA, ROM patch and RAM code download), reading a register
//! through the firmware, echoing a frame through the data rings, then
//! surviving a firmware assert, built for `wasm32-wasip1` and run under
//! wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p halos-mt76-model --example mt76_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/mt76_wasm_demo.wasm

use core::time::Duration;

use hw::{DmaBuffer, PciKey, Segment};
use mt76::ctrl::{Config, Controller, Firmware, McuBuffers};
use mt76::queue::{RxRing, TxRing};
use mt76::wire::coredump::Coredump;
use mt76::wire::mcu::Cmd;
use mt76::{Escalation, Inbound};
use mt76_model::{ModelConfig, Mt76Model, firmware_files, pci_config};
use sim::{DMA_BASE, Instant, Sim};

fn main() {
    let cfg = ModelConfig::default();
    let pci = pci_config(&cfg);
    let mut config = Config::for_pci(PciKey::read_from(&pci)).expect("an mt7921 id");
    // Smaller rings than Linux's so the demo's memory stays small.
    config.geometry.wm = 16;
    config.geometry.fwdl = 8;
    config.geometry.wa_events = 16;
    println!(
        "chip {} (patch {}, ram {})",
        config.chip.name, config.chip.patch, config.chip.ram_wm
    );
    let sim = Sim::new(Mt76Model::new(cfg), DMA_BASE);
    let sz = config.geometry.sizes();
    let bufs = McuBuffers {
        wm_ring: sim.alloc(sz[0], 16),
        wm_msgs: sim.alloc(sz[1], 16),
        fwdl_ring: sim.alloc(sz[2], 16),
        fwdl_msgs: sim.alloc(sz[3], 16),
        event_ring: sim.alloc(sz[4], 16),
        event_bufs: sim.alloc(sz[5], 16),
        wa_events: Some((sim.alloc(sz[6], 16), sim.alloc(sz[7], 16))),
        wa_cmds: None,
        main_wa_events: None,
        band1_wa_events: None,
    };
    let mut ctrl = Controller::new(sim.mmio(), bufs, config).expect("attach");
    ctrl.init_pci(&pci);
    let l = config.chip.layout;
    let mut tx = TxRing::new(sim.alloc(64 * 16, 16), sim.mmio(), l.tx_data.regs(), 64).unwrap();
    let mut rx = RxRing::new(sim.alloc(32 * 16, 16), sim.mmio(), l.rx_data.regs(), 32).unwrap();
    let rx_bufs = sim.alloc(32 * 2048, 16);
    let (patch, ram) = firmware_files();
    let fw = Firmware::new(&patch, &ram);
    sim.run(ctrl.start(&sim, &mut tx, &mut rx, None, &fw))
        .expect("start");
    let det = *ctrl.detected();
    println!(
        "running: rev {:#010x}, patch {:#x}, firmware {}",
        det.rev,
        det.patch.map_or(0, |p| p.hw_sw_ver),
        String::from_utf8_lossy(&det.ram.map_or([0; 10], |r| r.fw_ver))
    );
    let post = |rx: &mut RxRing<_, _>| {
        for i in 0..8usize {
            rx.post(Segment::new(rx_bufs.bus_addr_at(i * 2048), 2048))
                .unwrap();
        }
        rx.kick(&sim);
    };
    post(&mut rx);

    let (v, _) = sim
        .run(ctrl.mcu(
            &sim,
            Cmd::REG_READ,
            &[0x40, 0, 0, 0, 0, 0, 0, 0],
            &mut |_| {},
        ))
        .expect("reg read");
    println!("CE_QUERY(REG_READ) 0x40 -> {v:#010x}");

    let mut frame = sim.alloc(1200, 4);
    let bytes: Vec<u8> = (0..1200u32).map(|i| i as u8).collect();
    frame.write_bytes(0, &bytes);
    frame.sync_for_device(0, 1200);
    tx.push(&[Segment::new(frame.bus_addr(), 1200)]).unwrap();
    tx.kick(&sim);
    sim.advance(Duration::from_micros(100));
    let f = rx.take(&sim).expect("echo");
    let mut back = vec![0u8; f.done.len as usize];
    rx_bufs.sync_for_cpu(f.slot.0 as usize * 2048, back.len());
    rx_bufs.read_bytes(f.slot.0 as usize * 2048, &mut back);
    println!(
        "echo: {} bytes out, {} back, equal: {}, released {}",
        bytes.len(),
        back.len(),
        back == bytes,
        tx.reclaim().map_or(0, |r| r.count)
    );

    // The firmware asserts mid-command: collect the dump, then recover.
    sim.with_device(|m, cx| m.assert_fw(cx, b"assert: wf_main.c#1234 dump follows", 16));
    let mut dump = vec![0u8; 256];
    let mut core = Coredump::new(&mut dump);
    let e = sim
        .run(ctrl.mcu(&sim, Cmd::THERMAL_CTRL, &[0; 8], &mut |ib| {
            if let Inbound::Coredump(ev) = ib {
                core.push(ev);
            }
        }))
        .unwrap_err();
    sim.advance(Duration::from_millis(1));
    while let Some(ib) = ctrl.poll_mcu(&sim) {
        if let Inbound::Coredump(ev) = ib {
            core.push(ev);
        }
    }
    println!(
        "error: {e}; dump {:?}; escalation {:?}",
        String::from_utf8_lossy(core.bytes()),
        ctrl.escalation(&e)
    );
    assert_eq!(ctrl.escalation(&e), Escalation::Reset);
    sim.run(ctrl.recover(&sim, &mut tx, &mut rx, None, &fw))
        .expect("recover");
    post(&mut rx);
    println!(
        "recovered: {:?}, done after {:?} virtual, {} register accesses",
        ctrl.state(),
        sim.now().since(Instant::ZERO),
        sim.trace().len()
    );
}
