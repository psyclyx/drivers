//! `probe`'s audits over the driver: the fence and sync auditors over
//! bring-up, a mode set, a page flip and unblanking, and a surprise-removal
//! sweep that takes the device away after every register access of that
//! bring-up, over both register interfaces.
//!
//! * Fences and syncs: the device does no DMA (VRAM is a BAR the caller
//!   maps; no row of `BOCHS_MMIO`/`BOCHS_PORTS` publishes memory), so both
//!   auditors must find nothing; they guard against a future path that
//!   hands the device host memory without the driver fencing for it.
//! * Removal: the register block is wrapped in `probe::Faulty` with a
//!   shared `Removal::after(k)` for every `k` up to the clean run's access
//!   count. Each run, under `Sim::run_within`, ends `Gone`, or `Ok` with
//!   the clean run's result having lost no read the driver decides on. The
//!   one read whose value the driver discards by design is `VGA_IS1_RC` in
//!   `blank` (Linux `bochs_hw_blank()` reads it only to reset the attribute
//!   flip-flop).

mod common;

use core::cell::RefCell;
use core::time::Duration;

use bochs::regs::{BOCHS_MMIO, BOCHS_PORTS, VGA_IS1_RC, vga_offset};
use bochs::{Controller, HwInfo, Layout, MmioTransport, Pan, PortTransport, Transport};
use bochs_model::{BochsModel, Interface, ModelConfig};
use common::*;
use hw::Kind;
use hw::regmap::{RegMap, Width};
use probe::fault::{Faulty, Plan, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, Sim};

/// What bring-up returns.
type Up = (HwInfo, (u16, u16), Layout, Pan);

/// `bochs_hw_init()`, `bochs_connector_helper_get_modes()`, then the
/// atomic commit's `bochs_hw_setmode()`, `bochs_hw_setformat()`,
/// `bochs_hw_setbase()` (a flip to the second page) and
/// `bochs_hw_blank(false)`.
fn up<T: Transport>(sim: &S, ctrl: &mut Controller<T>) -> bochs::Result<Up> {
    let info = ctrl.identify(sim)?;
    let mode = ctrl.preferred_mode();
    let layout = ctrl.set_mode(mode.0, mode.1)?;
    ctrl.set_format(fb::fourcc::DRM_FORMAT_XRGB8888)?;
    let pan = ctrl.flip(1)?;
    ctrl.blank(false);
    Ok((info, mode, layout, pan))
}

/// `base` with an EDID whose preferred mode is not the default, so a lost EDID read
/// would change the outcome.
fn model(base: &ModelConfig) -> ModelConfig {
    ModelConfig {
        edid: Some((1280, 800)),
        ..base.clone()
    }
}

fn show(t: &[Stamped], map: RegMap, what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(map).span(t, from.saturating_sub(4), to));
}

fn audit_clean(t: &[Stamped], map: RegMap) {
    let unfenced: Vec<_> = audit::fences(t, map).collect();
    for u in &unfenced {
        show(t, map, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "bochs: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(t, map).collect();
    assert_eq!(
        unsynced,
        [],
        "bochs: DMA accesses without cache maintenance"
    );
}

#[test]
fn mmio_bring_up_passes_the_fence_and_sync_audits() {
    let (sim, mut ctrl) = world(model(&ModelConfig::default()));
    up(&sim, &mut ctrl).unwrap();
    ctrl.blank(true);
    ctrl.disable();
    audit_clean(&sim.records(), BOCHS_MMIO);
}

#[test]
fn port_bring_up_passes_the_fence_and_sync_audits() {
    let (sim, mut ctrl) = port_world(model(&ModelConfig::vga_ports()));
    up(&sim, &mut ctrl).unwrap();
    audit_clean(&sim.records(), BOCHS_PORTS);
}

/// Records the offset of every read made after the removal (the reads
/// the shared [`Removal`] answers with all ones).
struct LostReads<'a> {
    removal: &'a Removal,
    at: RefCell<Vec<usize>>,
}

impl Plan for LostReads<'_> {
    fn read(&self, _: u64, offset: usize, _: Width, device: impl FnOnce() -> u64) -> u64 {
        if self.removal.is_gone() {
            self.at.borrow_mut().push(offset);
        }
        device()
    }
}

/// Every bound is far below this; bring-up does not wait at all, so a run
/// that outlives it is a hang.
const HANG: Duration = Duration::from_secs(60);

/// Bring-up of `cfg` with the device gone after `k` accesses: the
/// outcome, the accesses made and the offsets of the reads lost.
fn removed_after(cfg: &ModelConfig, k: u64) -> (bochs::Result<Up>, u64, Vec<usize>) {
    let config = config_for(cfg);
    let sim = Sim::new(BochsModel::new(cfg.clone()), DMA_BASE);
    let removal = Removal::after(k);
    let lost = LostReads {
        removal: &removal,
        at: RefCell::new(Vec::new()),
    };
    let regs = Faulty::new(sim.mmio(), (&lost, &removal));
    let r = match cfg.interface {
        Interface::Mmio => {
            let mut ctrl = Controller::new(MmioTransport::new(&regs), config).expect("attach");
            sim.run_within(HANG, async { up(&sim, &mut ctrl) })
        }
        Interface::Ports => {
            let mut ctrl = Controller::new(PortTransport::new(&regs), config).expect("attach");
            sim.run_within(HANG, async { up(&sim, &mut ctrl) })
        }
    };
    let r = r.unwrap_or_else(|| panic!("bochs: bring-up gone after {k} accesses hung"));
    let at = lost.at.take();
    (r, removal.accesses(), at)
}

fn sweep(base: &ModelConfig) {
    let cfg = model(base);
    let what = format!("bochs {:?} (vga: {})", cfg.interface, cfg.vga);
    let is1 = match cfg.interface {
        Interface::Mmio => vga_offset(VGA_IS1_RC).unwrap(),
        Interface::Ports => usize::from(VGA_IS1_RC),
    };
    let (clean, n, lost) = removed_after(&cfg, u64::MAX);
    let clean = clean.expect("clean bring-up");
    assert_eq!(lost, []);
    assert!(n > 20, "bring-up made {n} accesses");
    eprintln!("{what}: clean bring-up makes {n} register accesses");
    let mut finished = 0;
    for k in 0..=n {
        let (r, _, lost) = removed_after(&cfg, k);
        match r {
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "{what}: gone after {k} of {n}: {e:?}"),
            Ok(v) => {
                assert!(
                    lost.iter().all(|&o| o == is1),
                    "{what}: gone after {k} of {n}, reads of all ones at {lost:#x?}, and Ok"
                );
                assert_eq!(v, clean, "{what}: gone after {k}: Ok, differently");
                finished += 1;
            }
        }
    }
    // Only the writes after `set_mode`'s read-back (format, flip, blank:
    // Linux reads nothing back there either) may be lost unnoticed.
    assert!(finished <= 12, "{what}: {finished} runs finished");
}

/// The MMIO BAR of QEMU's `VGA`.
#[test]
fn surprise_removal_during_mmio_bring_up_is_gone() {
    sweep(&ModelConfig::default());
}

/// `bochs-display`: the MMIO BAR without VGA ports.
#[test]
fn surprise_removal_during_bochs_display_bring_up_is_gone() {
    sweep(&ModelConfig::bochs_display());
}

/// `-vga std` through the legacy I/O ports.
#[test]
fn surprise_removal_during_port_bring_up_is_gone() {
    sweep(&ModelConfig::vga_ports());
}
