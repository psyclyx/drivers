//! IPC4 library loading (`sof_ipc4_load_library()` →
//! `hda_dsp_ipc4_load_library()`): the library's manifest parsed with its
//! id, its payload sent over the code-loader host stream between
//! `LOAD_LIBRARY_PREPARE` and `LOAD_LIBRARY`, against the model's
//! firmware.

mod common;

use common::*;
use sof::regs;
use sof::wire::image::{Ipc4Image, MOD_LIB_ID_SHIFT};
use sof::wire::ipc4::{GlobalType, Header, Status};
use sof::{Error, Fault, Invalid, State};
use sof_model::{ModelConfig, library_file};

fn up(cfg: ModelConfig) -> (S, Ctrl, sim::pci::ConfigBytes, sof::CodeLoader<Dma>) {
    let (sim, mut ctrl, pci) = world(cfg);
    let l = bring_up(&sim, &mut ctrl, &pci);
    (sim, ctrl, pci, l)
}

/// The global message types the firmware received, in order.
fn globals(sim: &S) -> Vec<(u8, u32)> {
    sim.with_device(|m, _| {
        m.received()
            .iter()
            .map(|r| Header::new(r.primary, r.extension))
            .filter(|h| matches!(h.target(), sof::wire::ipc4::Target::FwGen))
            .map(|h| (h.ty(), h.primary))
            .collect()
    })
}

fn loads(sim: &S) -> usize {
    globals(sim)
        .iter()
        .filter(|(t, _)| *t == GlobalType::LoadLibrary as u8)
        .count()
}

#[test]
fn a_library_loads_in_two_steps() {
    let cfg = ModelConfig::tgl_ipc4();
    let (sim, mut ctrl, _pci, mut l) = up(cfg.clone());
    let file = library_file(&cfg, 0x1800);
    let lib = Ipc4Image::parse(&file, ctrl.chip().man4_fw_hdr_offset, 2).unwrap();
    assert_eq!(lib.header.name_str(), "LIBTEST");
    // sof_ipc4_load_library(): the module ids carry the library id.
    let m = lib.modules().next().unwrap();
    assert_eq!(m.id, 2 << MOD_LIB_ID_SHIFT);
    assert_eq!(lib.find(&[0x5a; 16]).map(|m| m.id), Some(0x2000));

    sim.run(ctrl.load_library(&sim, &mut l, &lib)).unwrap();
    assert_eq!(ctrl.state(), State::Running);
    assert_eq!(ctrl.detected().libraries, 1 << 2);
    // The firmware read exactly the payload after the manifest.
    let got = sim.with_device(|m, _| m.libraries().to_vec());
    assert_eq!(got, [(2, lib.payload().to_vec())]);
    // PREPARE with DMA id 0 (stream tag 1), then LOAD_LIBRARY(0, 2).
    let g = globals(&sim);
    assert_eq!(
        g,
        [
            (
                GlobalType::LoadLibraryPrepare as u8,
                Header::load_library_prepare(0).primary
            ),
            (
                GlobalType::LoadLibrary as u8,
                Header::load_library(0, 2).primary
            ),
        ]
    );
    // The stream ran with tag 1 and is clean again; L1 stays forbidden.
    let t = sim.trace();
    let sd = regs::sd_base(7);
    assert!(
        wr(&t, sd)
            .iter()
            .any(|v| v & 2 != 0 && (v >> 20) & 0xf == 1)
    );
    assert_eq!(wr(&t, sd).last(), Some(&0));
    assert!(ctrl.detected().l1_disabled);
    // Loaded once: asking again sends nothing.
    sim.run(ctrl.load_library(&sim, &mut l, &lib)).unwrap();
    assert_eq!(loads(&sim), 1);
}

#[test]
fn a_firmware_without_prepare_loads_in_one_step() {
    let cfg = ModelConfig {
        library_prepare: false,
        ..ModelConfig::mtl()
    };
    let (sim, mut ctrl, _pci, mut l) = up(cfg.clone());
    let file = library_file(&cfg, 0x1000);
    let lib = Ipc4Image::parse(&file, ctrl.chip().man4_fw_hdr_offset, 1).unwrap();
    sim.run(ctrl.load_library(&sim, &mut l, &lib)).unwrap();
    // PREPARE answered "unknown message type" (-EOPNOTSUPP), then the load.
    assert_eq!(loads(&sim), 1);
    assert_eq!(sim.with_device(|m, _| m.libraries().len()), 1);
    assert_eq!(ctrl.detected().libraries, 1 << 1);
    // ACE: no DMI L1 workaround.
    assert!(!ctrl.detected().l1_disabled);
}

#[test]
fn bad_requests_are_refused_before_any_io() {
    let cfg = ModelConfig::tgl_ipc4();
    let (sim, mut ctrl, _pci, mut l) = up(cfg.clone());
    let file = library_file(&cfg, 0x1000);
    let off = ctrl.chip().man4_fw_hdr_offset;
    // The model's firmware reports MAX_LIBS_COUNT 4: ids 1..4.
    assert_eq!(ctrl.max_libraries(), 4);
    for id in [0, 4, 9] {
        let lib = Ipc4Image::parse(&file, off, id).unwrap();
        assert_eq!(
            sim.run(ctrl.load_library(&sim, &mut l, &lib)),
            Err(Invalid::LibraryId { id, max: 4 }.into())
        );
    }
    assert_eq!(globals(&sim), []);
    // IPC3 does not load libraries.
    let (sim3, mut ctrl3, _p, mut l3) = up(ModelConfig::tgl());
    let lib = Ipc4Image::parse(&file, off, 1).unwrap();
    assert_eq!(
        sim3.run(ctrl3.load_library(&sim3, &mut l3, &lib)),
        Err(Invalid::WrongIpc.into())
    );
    // Not before the firmware runs.
    sim.run(ctrl.power_down(&sim)).unwrap();
    assert_eq!(
        sim.run(ctrl.load_library(&sim, &mut l, &lib)),
        Err(Invalid::NotRunning.into())
    );
}

#[test]
fn a_refused_library_leaves_the_stream_clean() {
    let cfg = ModelConfig::tgl_ipc4();
    let (sim, mut ctrl, _pci, mut l) = up(cfg.clone());
    // A library whose payload the firmware will not take.
    let mut file = library_file(&cfg, 0x1000);
    let lib0 = Ipc4Image::parse(&file, ctrl.chip().man4_fw_hdr_offset, 1).unwrap();
    let at = lib0.payload_offset();
    file[at..at + 4].copy_from_slice(b"JUNK");
    let lib = Ipc4Image::parse(&file, ctrl.chip().man4_fw_hdr_offset, 1).unwrap();
    let r = sim.run(ctrl.load_library(&sim, &mut l, &lib));
    assert_eq!(r, Err(Error::Device(Fault::Ipc4Reply(Status(14)))));
    assert_eq!(ctrl.detected().libraries, 0);
    assert_eq!(ctrl.state(), State::Running, "the firmware still runs");
    let t = sim.trace();
    assert_eq!(wr(&t, regs::sd_base(7)).last(), Some(&0));
    // And a good one loads after it.
    let good = library_file(&cfg, 0x1000);
    let lib = Ipc4Image::parse(&good, ctrl.chip().man4_fw_hdr_offset, 1).unwrap();
    sim.run(ctrl.load_library(&sim, &mut l, &lib)).unwrap();
    assert_eq!(ctrl.detected().libraries, 1 << 1);
}

#[test]
fn libraries_survive_an_imr_boot_and_not_a_full_one() {
    let cfg = ModelConfig::mtl();
    let (sim, mut ctrl, pci, mut l) = up(cfg.clone());
    let file = library_file(&cfg, 0x1000);
    let lib = Ipc4Image::parse(&file, ctrl.chip().man4_fw_hdr_offset, 3).unwrap();
    sim.run(ctrl.load_library(&sim, &mut l, &lib)).unwrap();
    assert_eq!(loads(&sim), 1);

    // IMR boot: FW_READY says the libraries were restored; not resent.
    sim.run(ctrl.power_down(&sim)).unwrap();
    sim.run(ctrl.boot_imr(&sim, &pci)).unwrap();
    assert!(ctrl.detected().booted_from_imr);
    assert!(ctrl.detected().fw.lib_restored);
    assert_eq!(ctrl.detected().libraries, 1 << 3);
    sim.run(ctrl.load_library(&sim, &mut l, &lib)).unwrap();
    assert_eq!(loads(&sim), 1, "restored: the reload is skipped");

    // A full boot starts without them: the reload goes out.
    sim.run(ctrl.power_down(&sim)).unwrap();
    let f = file_for(&cfg);
    let img = image(&ctrl, &f);
    sim.run(ctrl.boot(&sim, &pci, &mut l, &img)).unwrap();
    assert_eq!(ctrl.detected().libraries, 0);
    sim.run(ctrl.load_library(&sim, &mut l, &lib)).unwrap();
    assert_eq!(loads(&sim), 2);
    assert_eq!(ctrl.detected().libraries, 1 << 3);
}

fn file_for(cfg: &ModelConfig) -> Vec<u8> {
    file(cfg, 0x2000)
}

#[test]
fn a_library_larger_than_the_buffer_is_refused() {
    let cfg = ModelConfig::tgl_ipc4();
    let (sim, mut ctrl, _pci, mut l) = up(cfg.clone());
    let big = library_file(&cfg, 0x2_0000);
    let lib = Ipc4Image::parse(&big, ctrl.chip().man4_fw_hdr_offset, 1).unwrap();
    assert!(matches!(
        sim.run(ctrl.load_library(&sim, &mut l, &lib)),
        Err(Error::Invalid(Invalid::BufferTooSmall { .. }))
    ));
    assert_eq!(globals(&sim), []);
}
