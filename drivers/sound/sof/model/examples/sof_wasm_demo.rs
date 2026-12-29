//! The whole stack with no operating system underneath: `halos-sof`
//! probing the DSP model in `halos-sim`, downloading a firmware image over
//! the code loader (Skylake: its code-loader DMA), taking `FW_READY`,
//! talking IPC3 and IPC4, loading an IPC4 library, surviving a panic, built for `wasm32-wasip1` and run under wasmtime (or natively;
//! it is ordinary Rust).
//!
//!     cargo build -p halos-sof-model --example sof_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/sof_wasm_demo.wasm

use hw::{PciKey, Window};
use sim::{DMA_BASE, Sim};
use sof::wire::ipc3::{self, CmdHdr, PanicCode};
use sof::wire::ipc4::Header;
use sof::{CodeLoader, Config, Controller, Image, ImageKind, IpcType, Request};
use sof_model::{DSP_BAR, ModelConfig, SofModel, firmware_file, library_file, payload, pci_config};

fn run(cfg: &ModelConfig) {
    let pci = pci_config(cfg);
    let config = Config::for_pci(PciKey::read_from(&pci))
        .expect("an SOF DSP")
        .with_ipc(cfg.ipc);
    let chip = config.board.chip;
    println!(
        "{} ({}, {:?}, {} cores, IPC{})",
        config.board.name,
        chip.platform,
        chip.ip,
        chip.cores_num,
        if cfg.ipc == IpcType::Ipc3 { 3 } else { 4 }
    );
    let sim = Sim::new(SofModel::new(cfg.clone()), DMA_BASE);
    let mut ctrl = Controller::new(
        Window::new(sim.mmio(), 0),
        Window::new(sim.mmio(), DSP_BAR),
        config,
    );
    let file = firmware_file(cfg, &payload(0x4000));
    let kind = match cfg.ipc {
        IpcType::Ipc3 => ImageKind::Ipc3,
        IpcType::Ipc4 => ImageKind::Ipc4,
    };
    let img = Image::parse(&file, kind, chip.man4_fw_hdr_offset).expect("image");
    let mut loader = CodeLoader::new(sim.alloc(4096, 128), sim.alloc(0x1_0000, 4096)).unwrap();
    if chip.iccmax {
        loader = loader
            .with_iccmax(sim.alloc(4096, 128), sim.alloc(4096, 4096))
            .unwrap();
    }
    ctrl.init_pci(&pci);
    sim.run(ctrl.probe(&sim, &pci)).expect("probe");
    let d = ctrl.detected();
    println!(
        "  probe: {} capture + {} playback streams, PP capability at {:#x}",
        d.num_capture,
        d.num_playback,
        d.caps.pp.unwrap_or(0)
    );
    sim.run(ctrl.boot(&sim, &pci, &mut loader, &img))
        .expect("boot");
    let d = ctrl.detected();
    println!(
        "  boot: {} bytes downloaded in {} attempt(s); {}",
        img.payload.len(),
        d.boot_attempts,
        ctrl.rom_status()
    );
    if let Some(r) = d.fw.ready {
        println!("  FW_READY: firmware {}", r.version);
    }
    if let Some(c) = d.fw.config {
        println!(
            "  FW_CONFIG: version {}, {} pipelines, {} libraries",
            c.version.unwrap_or_default(),
            c.max_pipelines.unwrap_or(0),
            c.max_libs.unwrap_or(0)
        );
    }
    let mut reply = [0u8; 128];
    let n = match cfg.ipc {
        IpcType::Ipc3 => {
            let m = CmdHdr::new(8, ipc3::glb::DEBUG | ipc3::cmd::DEBUG_MEM_USAGE).to_bytes();
            sim.run(ctrl.ipc(
                &sim,
                Request::Ipc3(&m),
                &mut reply,
                &mut sof::ignore_inbound,
            ))
        }
        IpcType::Ipc4 => sim.run(ctrl.ipc(
            &sim,
            Request::Ipc4 {
                header: Header::fw_config(128),
                payload: &[],
            },
            &mut reply,
            &mut sof::ignore_inbound,
        )),
    }
    .expect("ipc");
    println!("  IPC: a {n}-byte reply");
    if cfg.ipc == IpcType::Ipc4 && !matches!(chip.boot, sof::Boot::SklClDma) {
        let file = library_file(cfg, 0x1000);
        let lib = sof::Ipc4Image::parse(&file, chip.man4_fw_hdr_offset, 1).expect("library");
        sim.run(ctrl.load_library(&sim, &mut loader, &lib))
            .expect("library load");
        println!(
            "  library {} loaded as id 1: modules {:#x}..",
            lib.header.name_str(),
            lib.modules().next().map_or(0, |m| m.id)
        );
    }
    if chip.d0i3.is_some() {
        sim.run(ctrl.set_d0i3(&sim, true)).expect("d0i3");
        println!("  D0i3 entered: {}", sim.with_device(|m, _| m.in_d0i3()));
    }
    sim.with_device(|m, _| m.panic(PanicCode::Assert));
    let req = match cfg.ipc {
        IpcType::Ipc3 => Request::Ipc3(&[0; 8]),
        IpcType::Ipc4 => Request::Ipc4 {
            header: Header::fw_config(16),
            payload: &[],
        },
    };
    let e = sim
        .run(ctrl.ipc(&sim, req, &mut [], &mut sof::ignore_inbound))
        .expect_err("the crash surfaces");
    println!("  crash: {e} -> {:?}", ctrl.escalation(&e));
    let report = ctrl.crash_report();
    if let (Some(o), Some(p)) = (report.oops, report.panic) {
        println!("    {o}\n    {p}");
    } else {
        println!("    {}", report.rom);
    }
    sim.run(ctrl.power_down(&sim)).expect("power down");
    sim.run(ctrl.boot(&sim, &pci, &mut loader, &img))
        .expect("reboot");
    println!("  rebooted: {:?}", ctrl.state());
}

fn main() {
    for cfg in [ModelConfig::tgl(), ModelConfig::mtl(), ModelConfig::skl()] {
        run(&cfg);
    }
}
