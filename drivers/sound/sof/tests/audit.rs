//! `probe`'s audits over the driver, and a surprise removal at every
//! register access of bring-up and an IPC exchange.
//!
//! * Fences and syncs: the boot hands the ROM host memory (the payload and
//!   the BDLs) and starts a stream on it; every byte must be synced for
//!   the device and fenced before the first register write after it. The
//!   IPC is register traffic only (the mailboxes are DSP SRAM behind BAR
//!   4), so it must add no finding. BAR 0 sits at offset 0, so the
//!   `HDA` map names its rows; BAR 4's accesses count as ordered.
//! * Removal: both BARs wrapped in `probe::Faulty` sharing one
//!   `Removal::after(k)` for every `k` up to the clean run's access count.
//!   Each run, under `Sim::run_within`, ends `Gone`, or `Ok` with the
//!   clean run's result having lost no read.

mod common;

use core::cell::RefCell;
use core::time::Duration;

use common::*;
use hw::regmap::Width;
use hw::{Kind, Mmio, Window};
use probe::fault::{Faulty, Plan, Removal};
use probe::{Stamped, audit, decode};
use sim::pci::ConfigBytes;
use sim::{DMA_BASE, Sim};
use sof::regs::HDA;
use sof::wire::ipc3::{self, CmdHdr};
use sof::wire::ipc4::{self, Header};
use sof::{CodeLoader, Controller, IpcType, Request};
use sof_model::{DSP_BAR, ModelConfig, SofModel, library_file, pci_config};

/// What the scenario returns: the reply bytes of the exchange.
type Up = Vec<u8>;

/// Probe, boot, one exchange with a payload reply, a D0i3 round trip
/// (where the chip has D0i3), an IPC4 library load (where the chip loads
/// libraries), and power down.
async fn scenario<M: Mmio>(
    sim: &S,
    ctrl: &mut Controller<M>,
    pci: &ConfigBytes,
    loader: &mut CodeLoader<Dma>,
    file: &[u8],
    lib: &[u8],
) -> sof::Result<Up> {
    let kind = match ctrl.config().ipc {
        IpcType::Ipc3 => sof::ImageKind::Ipc3,
        IpcType::Ipc4 => sof::ImageKind::Ipc4,
    };
    let img = sof::Image::parse(file, kind, ctrl.chip().man4_fw_hdr_offset)?;
    ctrl.init_pci(pci);
    ctrl.probe(sim, pci).await?;
    ctrl.boot(sim, pci, loader, &img).await?;
    let mut reply = vec![0u8; 128];
    let n = match ctrl.config().ipc {
        IpcType::Ipc3 => {
            let m = CmdHdr::new(8, ipc3::glb::DEBUG | ipc3::cmd::DEBUG_MEM_USAGE).to_bytes();
            ctrl.ipc(sim, Request::Ipc3(&m), &mut reply, &mut sof::ignore_inbound)
                .await?
        }
        IpcType::Ipc4 => {
            ctrl.ipc(
                sim,
                Request::Ipc4 {
                    header: Header::fw_config(128),
                    payload: &[],
                },
                &mut reply,
                &mut sof::ignore_inbound,
            )
            .await?
        }
    };
    if ctrl.chip().d0i3.is_some() {
        ctrl.set_d0i3(sim, true).await?;
        ctrl.set_d0i3(sim, false).await?;
    }
    if matches!(ctrl.config().ipc, IpcType::Ipc4)
        && !matches!(ctrl.chip().boot, sof::Boot::SklClDma)
    {
        let lib = sof::Ipc4Image::parse(lib, ctrl.chip().man4_fw_hdr_offset, 1)?;
        ctrl.load_library(sim, loader, &lib).await?;
    }
    let dx = ipc4::DxState::core(0, true).to_bytes();
    if matches!(ctrl.config().ipc, IpcType::Ipc4) {
        ctrl.ipc(
            sim,
            Request::Ipc4 {
                header: Header::set_dx(),
                payload: &dx,
            },
            &mut [],
            &mut sof::ignore_inbound,
        )
        .await?;
    }
    ctrl.power_down(sim).await?;
    reply.truncate(n);
    Ok(reply)
}

fn parts(cfg: &ModelConfig) -> (S, ConfigBytes, CodeLoader<Dma>, Vec<u8>, Vec<u8>) {
    let pci = pci_config(cfg);
    let sim = Sim::new(SofModel::new(cfg.clone()), DMA_BASE);
    let l = if matches!(cfg.chip().boot, sof::Boot::SklClDma) {
        // A 4 KiB code-loader buffer: several fills, each awaited.
        CodeLoader::new(sim.alloc(4096, 128), sim.alloc(0x1000, 4096)).unwrap()
    } else {
        loader(&sim, cfg.chip())
    };
    (sim, pci, l, file(cfg, 0x2000), library_file(cfg, 0x1000))
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(HDA).span(t, from.saturating_sub(6), to));
}

fn audit_clean(cfg: &ModelConfig) {
    let (sim, pci, mut l, f, lib) = parts(cfg);
    let mut ctrl = Controller::new(
        Window::new(sim.mmio(), 0),
        Window::new(sim.mmio(), DSP_BAR),
        config_for(cfg),
    );
    let reply = sim
        .run(scenario(&sim, &mut ctrl, &pci, &mut l, &f, &lib))
        .unwrap();
    assert_ne!(reply.len(), 0);
    let t = sim.records();
    let unfenced: Vec<_> = audit::fences(&t, HDA).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "sof: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(&t, HDA).collect();
    assert_eq!(unsynced, [], "sof: DMA accesses without cache maintenance");
    // The boot published memory, so there was something to audit.
    assert!(sim::trace::fences(&sim.trace()).count() >= 1);
}

#[test]
fn cavs_ipc3_bring_up_and_exchange_pass_the_audits() {
    audit_clean(&ModelConfig::tgl());
}

#[test]
fn cavs15_bring_up_and_exchange_pass_the_audits() {
    audit_clean(&ModelConfig::apl());
}

#[test]
fn ace_ipc4_bring_up_and_exchange_pass_the_audits() {
    audit_clean(&ModelConfig::mtl());
}

#[test]
fn skl_code_loader_dma_bring_up_passes_the_audits() {
    audit_clean(&ModelConfig::skl());
}

/// Records the offset of every read made after the removal.
struct LostReads<'a> {
    removal: &'a Removal,
    at: RefCell<Vec<usize>>,
    /// The shared access index of the last read.
    last_read: core::cell::Cell<u64>,
}

impl Plan for LostReads<'_> {
    fn read(&self, _: u64, offset: usize, _: Width, device: impl FnOnce() -> u64) -> u64 {
        if self.removal.is_gone() {
            self.at.borrow_mut().push(offset);
        }
        self.last_read.set(self.removal.accesses());
        device()
    }
}

/// Far beyond every bound the scenario waits under: a run that outlives
/// it is a hang.
const HANG: Duration = Duration::from_secs(60);

fn removed_after(cfg: &ModelConfig, k: u64) -> (sof::Result<Up>, u64, Vec<usize>, u64) {
    let (sim, pci, mut l, f, lib) = parts(cfg);
    let removal = Removal::after(k);
    let lost = LostReads {
        removal: &removal,
        at: RefCell::new(Vec::new()),
        last_read: core::cell::Cell::new(0),
    };
    let hda = Faulty::new(Window::new(sim.mmio(), 0), (&lost, &removal));
    let dsp = Faulty::new(Window::new(sim.mmio(), DSP_BAR), (&lost, &removal));
    let mut ctrl = Controller::new(hda, dsp, config_for(cfg));
    let r = sim
        .run_within(HANG, scenario(&sim, &mut ctrl, &pci, &mut l, &f, &lib))
        .unwrap_or_else(|| panic!("sof: gone after {k} accesses hung"));
    let at = lost.at.take();
    (r, removal.accesses(), at, lost.last_read.get())
}

fn sweep(cfg: &ModelConfig) {
    let (clean, n, lost, last_read) = removed_after(cfg, u64::MAX);
    let clean = clean.expect("clean run");
    assert_eq!(lost, []);
    assert!(n > 200, "the scenario made {n} accesses");
    eprintln!(
        "sof {:#x}: the clean scenario makes {n} register accesses",
        cfg.device_id
    );
    let mut finished = 0;
    for k in 0..=n {
        let (r, _, lost, _) = removed_after(cfg, k);
        match r {
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "gone after {k} of {n}: {e:?}"),
            Ok(v) => {
                assert_eq!(lost, [], "gone after {k} of {n}: Ok having read all ones");
                assert_eq!(v, clean, "gone after {k}: Ok, differently");
                finished += 1;
            }
        }
    }
    // Exactly the removals after the last read (power_down ends with
    // status-clearing writes) go unnoticed.
    assert_eq!(finished, n - last_read, "{finished} runs finished");
}

/// Findings it pins: without `Controller::gone_or` (a failure re-checks
/// presence), a removal mid-boot read an all-ones `FW_READY` as
/// `Fault::Abi` (access 219 of 416, TGL) and a removal mid-D0i3 an
/// all-ones `D0I3C` as `Fault::D0i3Mismatch` (351 of 451, MTL).
#[test]
fn surprise_removal_at_every_access_is_gone_cavs() {
    sweep(&ModelConfig::tgl());
}

#[test]
fn surprise_removal_at_every_access_is_gone_ace() {
    sweep(&ModelConfig::mtl());
}

#[test]
fn surprise_removal_at_every_access_is_gone_skl() {
    sweep(&ModelConfig::skl());
}
