//! The whole stack with no operating system underneath: `halos-ath11k`
//! booting the QCA6390 model in `halos-sim` (PCIe reset, MHI firmware
//! download to mission mode, the QMI firmware boot: host caps, firmware
//! memory, board data, M3, `FW_READY`, the CE layout; the Copy Engines, HTC
//! and WMI) and sending one WMI command the model echoes, built for
//! `wasm32-wasip1` and run under wasmtime (or natively).
//!
//!     cargo build -p halos-ath11k-model --example ath11k_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/ath11k_wasm_demo.wasm

#![allow(clippy::many_single_char_names, clippy::large_types_passed_by_value)]

use ath11k::ce::ring_bytes;
use ath11k::ctrl::{Config, Controller};
use ath11k::hal::CeRing;
use ath11k::htc::Htc;
use ath11k::link::Link;
use ath11k::qmi_link::{QmiLink, SCRATCH, SLOT};
use ath11k::{FwFiles, FwMem, Rx, mhi_cfg};
use ath11k_model::{Ath11kModel, ModelConfig, image, pci_config, with_image};
use hw::{DmaBuffer, PciKey, Segment};
use mhi::host::{CMD_ELEMENTS, CtxLayout};
use mhi::image::{Bhie, Image};
use mhi::ring::{ring_align, ring_bytes as mhi_ring_bytes};
use sim::{DMA_BASE, Sim};

fn main() {
    const FW_LEN: usize = 4096;
    let fw = image(FW_LEN);
    let cfg = with_image(ModelConfig::qca6390(), &fw, mhi_cfg::SZ_512K as usize);
    let pci = pci_config(&cfg);
    // What the host loads from /lib/firmware: board-2.bin, m3.bin.
    let board2 = cfg.board2("");
    let m3_bytes = cfg.expect.m3.clone();
    let config = Config::for_pci(PciKey::read_from(&pci)).expect("an ath11k id");
    let sim = Sim::new(Ath11kModel::new(cfg), DMA_BASE);
    let c = config.mhi.controller;
    let ers = core::array::from_fn(|i| {
        sim.alloc(
            mhi_ring_bytes(c.events[i].num_elements),
            ring_align(c.events[i].num_elements),
        )
    });
    let mut ctrl: Controller<_, _, 2> = Controller::new(
        sim.mmio(),
        sim.alloc(CtxLayout::of(c).len, 64),
        sim.alloc(mhi_ring_bytes(CMD_ELEMENTS), ring_align(CMD_ELEMENTS)),
        ers,
        config,
    )
    .expect("attach");
    ctrl.init_pci(&pci);
    let chip = ctrl.identify(&sim).expect("identify");
    println!(
        "{} ({:?}), {} copy engines, shadow registers: {}",
        chip.name,
        chip.family,
        chip.ce_count(),
        chip.supports_shadow_regs
    );

    // The firmware file in DMA memory: the SBL for BHI, the image for BHIe.
    let mut sbl = sim.alloc(FW_LEN, 4096);
    sbl.write_bytes(0, &fw);
    sbl.sync_for_device(0, FW_LEN);
    let mut seg = sim.alloc(FW_LEN, 4096);
    seg.write_bytes(0, &fw);
    seg.sync_for_device(0, FW_LEN);
    let segments = [Segment::new(seg.bus_addr(), FW_LEN as u32)];
    let mut vector = sim.alloc(16, 64);
    let mut img = Image {
        sbl: Some(Segment::new(sbl.bus_addr(), FW_LEN as u32)),
        amss: Some(Bhie {
            segments: &segments,
            vector: &mut vector,
        }),
    };
    let ee = sim.run(ctrl.power_up(&sim, &mut img)).expect("power up");
    println!("MHI mission mode: EE {ee:?} at {:?}", sim.now());

    let n = c.channel(mhi_cfg::IPCR_UL).unwrap().num_elements;
    let ring = || sim.alloc(mhi_ring_bytes(n), ring_align(n));
    let pool = || sim.alloc(SLOT * n as usize, 64);
    let mut q = QmiLink::new(
        c,
        ring(),
        ring(),
        pool(),
        pool(),
        SLOT,
        chip.qmi_service_ins_id,
    )
    .expect("qmi link");
    let mut m3 = sim.alloc(m3_bytes.len(), 4096);
    m3.write_bytes(0, &m3_bytes);
    m3.sync_for_device(0, m3_bytes.len());
    let mut mem = FwMem::new([sim.alloc(1 << 20, 4096)]);
    let mut files = FwFiles {
        board2: Some(&board2),
        board: None,
        regdb: None,
        caldata: None,
        qdss: None,
        variant: "",
        m3: Some((&m3, m3_bytes.len())),
        mem: &mut mem,
        pmu: None,
    };
    let mut scratch = vec![0u8; SCRATCH];
    sim.run(ctrl.qmi_bring_up(&sim, &mut q, &mut files, &mut scratch))
        .expect("qmi");
    let d = ctrl.detected();
    println!(
        "firmware running (WLFW server {:?}): chip {:#x} board {:#x}, {} memory segments, board data from {:?}",
        q.server(),
        d.target.chip_id,
        d.target.board_id,
        mem.grants().len(),
        d.board
    );

    let mut link = Link::new(Htc::new(chip, 1).expect("htc"));
    for (ce, a) in chip.host_ce.iter().enumerate() {
        let ce = ce as u8;
        if a.src_nentries != 0 {
            let n = a.src_nentries.next_power_of_two();
            let staging = (sim.alloc(n as usize * 2048, 8), 2048);
            link.add_tx(
                ctrl.tx_pipe(
                    &sim,
                    ce,
                    sim.alloc(ring_bytes(CeRing::Src, n), 8),
                    Some(staging),
                )
                .expect("tx pipe"),
            );
        }
        if a.dest_nentries != 0 {
            let n = a.dest_nentries.next_power_of_two();
            let (d, s) = (
                sim.alloc(ring_bytes(CeRing::Dst, n), 8),
                sim.alloc(ring_bytes(CeRing::Status, n), 8),
            );
            link.add_rx(
                ctrl.rx_pipe(
                    &sim,
                    ce,
                    d,
                    s,
                    sim.alloc(n as usize * a.src_sz_max as usize, 8),
                )
                .expect("rx pipe"),
            );
        }
    }
    let mut buf = vec![0u8; 4096];
    let eid = sim
        .run(ctrl.htc_bring_up(&sim, &mut link, &mut buf))
        .expect("htc");
    let mut ignore = |_: Rx, _: &[u8]| {};
    let ready = sim
        .run(ctrl.wmi_init(&sim, &mut link, eid, &[], &mut buf, &mut ignore))
        .expect("wmi");
    println!(
        "WMI ready on endpoint {eid}: mac {:02x?}, {} peers",
        ready.mac_addr, ready.num_total_peers
    );

    let m = ctrl.mmio().clone();
    let t = ctrl.config().timeouts;
    sim.run(link.wmi_send(
        &sim,
        &m,
        eid,
        0x5001,
        &[(0x100, b"ping")],
        t.wmi_send,
        &mut buf,
        &mut ignore,
    ))
    .expect("send");
    let (a, z) = sim
        .run(link.wmi_event(&sim, &m, 0x5001, t.wmi_event, &mut buf, &mut ignore))
        .expect("echo");
    println!("WMI 0x5001 echoed: {:02x?}", &buf[a..z]);
    println!("done at {:?}", sim.now());
}
