//! The QMI firmware boot against a firmware that requires it: host
//! capabilities, firmware memory (with the "delayed" fallback), board
//! data from `board-2.bin` down Linux's name ladder, the regulatory
//! database and calibration data where Linux sends them, the M3 image,
//! `FW_READY`, and the start (`WLAN_INI`/`WLAN_CFG`/`WLAN_MODE`). The
//! model refuses to come up when any of it is missing or wrong.

#![allow(clippy::many_single_char_names, clippy::large_types_passed_by_value)]

mod common;

use ath11k::ctrl::State;
use ath11k::qmi_link::SCRATCH;
use ath11k::quirks::HwRev;
use ath11k::wire::board::{BoardError, Ie, NameKind, Source};
use ath11k::wire::qmi::{bdf_type, msg};
use ath11k::{Error, FwFiles, Invalid, Wait};
use ath11k_model::{FW_MEM_STAMP, ModelConfig, pci_config};
use common::*;
use hw::{DmaBuffer, Kind};

/// A powered-up chip in mission mode, ready for the QMI boot.
fn powered(mc: ModelConfig) -> (S, Ctrl, Fw) {
    let (sim, mut ctrl) = world(mc);
    let mut fw = Fw::load(&sim);
    let mc = sim.with_device(|d, _| d.config().clone());
    ctrl.init_pci(&pci_config(&mc));
    ctrl.identify(&sim).unwrap();
    sim.run(ctrl.power_up(&sim, &mut fw.image())).unwrap();
    (sim, ctrl, fw)
}

fn run_qmi(sim: &S, ctrl: &mut Ctrl, files: &mut FwFiles<'_, Dma, 2>) -> Result<(), Error> {
    let mut q = qmi_link(sim, ctrl);
    let mut scratch = vec![0u8; SCRATCH];
    sim.run(ctrl.qmi_bring_up(sim, &mut q, files, &mut scratch))
}

fn refusals(sim: &S) -> Vec<String> {
    sim.with_device(|d, _| d.wlfw().refusals.clone())
}

#[test]
fn qca6390_firmware_gets_everything_in_linux_order() {
    let (sim, mut ctrl) = world(model(HwRev::Qca6390Hw20));
    let mut fw = Fw::load(&sim);
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    assert_eq!(ctrl.state(), State::Running);
    let w = sim.with_device(|d, _| d.wlfw().clone());
    let mc = sim.with_device(|d, _| d.config().clone());
    // ath11k_qmi_event_server_arrive() .. ath11k_qmi_firmware_start().
    let bdf = |n| vec![msg::BDF_DOWNLOAD; n];
    let want = [
        vec![msg::IND_REGISTER, msg::HOST_CAP, msg::RESPOND_MEM, msg::CAP],
        bdf(3), // 13000 bytes of ELF board data in 6144-byte segments
        vec![msg::M3_INFO, msg::WLAN_INI, msg::WLAN_CFG, msg::WLAN_MODE],
    ]
    .concat();
    assert_eq!(w.requests, want);
    assert_eq!(w.refusals, Vec::<String>::new());
    // The board data went over whole; no calibration data after an ELF.
    assert_eq!(w.files[&bdf_type::ELF].data, mc.expect.board.1);
    assert!(!w.files.contains_key(&bdf_type::CALDATA));
    assert_eq!(w.m3_ok, Some(true));
    // HOST_CAP as Linux fills it for QCA6390.
    let hc = w.host_cap.unwrap();
    assert_eq!(hc.nm_modem, Some(0x1e));
    assert_eq!(
        (hc.bdf_support, hc.m3_support, hc.mem_cfg_mode),
        (Some(1), Some(1), Some(0))
    );
    // The memory is the device's: the firmware stamped every segment.
    let grants = fw.files.mem.grants().to_vec();
    assert_eq!(grants.len(), 3);
    for g in &grants {
        let b = &fw.files.mem.buffers()[0];
        let off = (g.addr - b.bus_addr().0) as usize;
        let mut got = [0u8; 8];
        b.sync_for_cpu(off, 8);
        b.read_bytes(off, &mut got);
        assert_eq!(&got, FW_MEM_STAMP);
    }
    // The target's identity, the board's source, cal_done, flow control.
    let d = ctrl.detected();
    assert_eq!((d.target.chip_id, d.target.board_id), (2, 0x106));
    assert_eq!(
        d.target.fw_build_id.as_str(),
        "QC_IMAGE_VERSION_STRING=WLAN.MODEL.1.0"
    );
    assert_eq!(d.board, Some(Source::Api2(NameKind::Full)));
    assert!(d.cal_done);
    assert!(w.resumes > 0, "the firmware asked for RESUME_TX and got it");
}

#[test]
fn qcn9074_sends_caldata_and_starts_on_init_done() {
    let (sim, mut ctrl) = world(model(HwRev::Qcn9074Hw10));
    let mut fw = Fw::load(&sim);
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    let w = sim.with_device(|d, _| d.wlfw().clone());
    let mc = sim.with_device(|d, _| d.config().clone());
    assert_eq!(w.files[&bdf_type::BIN].data, mc.expect.board.1);
    assert_eq!(
        &w.files[&bdf_type::CALDATA].data,
        mc.expect.caldata.as_ref().unwrap()
    );
    // No WLAN_INI on QCN9074 (`fw_wmi_diag_event` off); mem mode 2.
    assert!(!w.wlan_ini);
    assert_eq!(w.host_cap.unwrap().mem_cfg_mode, Some(2));
    assert_eq!(w.host_cap.unwrap().nm_modem, None);
}

#[test]
fn qcn9074_without_caldata_is_refused_by_the_driver() {
    let (sim, mut ctrl, mut fw) = powered(model(HwRev::Qcn9074Hw10));
    let mut f = fw.files.fw();
    f.caldata = None;
    assert_eq!(
        run_qmi(&sim, &mut ctrl, &mut f).unwrap_err(),
        Error::from(Invalid::NoCaldata)
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn eeprom_calibration_is_a_request_without_data() {
    let mut mc = model(HwRev::Qcn9074Hw10);
    mc.expect.cap.eeprom_caldata = 1;
    mc.expect.caldata = Some(Vec::new());
    let (sim, mut ctrl, mut fw) = powered(mc);
    let mut f = fw.files.fw();
    f.caldata = None;
    run_qmi(&sim, &mut ctrl, &mut f).unwrap();
    let w = sim.with_device(|d, _| d.wlfw().clone());
    let e = &w.files[&bdf_type::EEPROM];
    assert!(e.eeprom && e.done && e.data.is_empty());
}

#[test]
fn a_wrong_m3_image_keeps_the_firmware_down() {
    let (sim, mut ctrl, mut fw) = powered(model(HwRev::Qca6390Hw20));
    fw.files.m3.write_bytes(0, b"not m3");
    let mut f = fw.files.fw();
    let e = run_qmi(&sim, &mut ctrl, &mut f).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::FwReady,
                ..
            }
        ),
        "{e:?}"
    );
    assert!(
        refusals(&sim).iter().any(|r| r.contains("M3")),
        "{:?}",
        refusals(&sim)
    );
}

#[test]
fn no_m3_is_the_callers_error() {
    let (sim, mut ctrl, mut fw) = powered(model(HwRev::Qca6390Hw20));
    let mut f = fw.files.fw();
    f.m3 = None;
    assert_eq!(
        run_qmi(&sim, &mut ctrl, &mut f).unwrap_err(),
        Error::from(Invalid::NoM3)
    );
}

#[test]
fn the_board_name_ladder_falls_back_without_the_variant() {
    // WCN6855 searches by bus and board; the file has no "variant=LE" entry.
    let (sim, mut ctrl, mut fw) = powered(model(HwRev::Wcn6855Hw21));
    let mut f = fw.files.fw();
    f.variant = "LE";
    run_qmi(&sim, &mut ctrl, &mut f).unwrap();
    assert_eq!(
        ctrl.detected().board,
        Some(Source::Api2(NameKind::Fallback))
    );
    // The regulatory database came from board-2.bin's bus-type entry.
    let w = sim.with_device(|d, _| d.wlfw().clone());
    let mc = sim.with_device(|d, _| d.config().clone());
    assert_eq!(
        &w.files[&bdf_type::REGDB].data,
        mc.expect.regdb.as_ref().unwrap()
    );
}

#[test]
fn board_bin_and_regdb_bin_are_the_api1_fallbacks() {
    let (sim, mut ctrl, mut fw) = powered(model(HwRev::Wcn6855Hw21));
    let mc = sim.with_device(|d, _| d.config().clone());
    let mut f = fw.files.fw();
    f.board2 = None;
    f.board = Some(&mc.expect.board.1);
    let regdb = mc.expect.regdb.clone().unwrap();
    f.regdb = Some(&regdb);
    run_qmi(&sim, &mut ctrl, &mut f).unwrap();
    assert_eq!(ctrl.detected().board, Some(Source::Api1));
}

#[test]
fn no_board_data_for_this_board_is_the_callers_error() {
    let (sim, mut ctrl, mut fw) = powered(model(HwRev::Qca6390Hw20));
    // A board-2.bin for another board id.
    let mut other = sim.with_device(|d, _| d.config().clone());
    other.expect.cap.board_id = 0x200;
    let b2 = other.board2("");
    let mut f = fw.files.fw();
    f.board2 = Some(&b2);
    assert_eq!(
        run_qmi(&sim, &mut ctrl, &mut f).unwrap_err(),
        Error::from(Invalid::Board(BoardError::NotFound(Ie::Board)))
    );
}

#[test]
fn ath11k_ignores_a_missing_regdb_but_this_firmware_will_not_start() {
    let (sim, mut ctrl, mut fw) = powered(model(HwRev::Wcn6855Hw21));
    let mc = sim.with_device(|d, _| d.config().clone());
    let mut f = fw.files.fw();
    // Board data only: no regdb anywhere.
    f.board2 = None;
    f.board = Some(&mc.expect.board.1);
    let e = run_qmi(&sim, &mut ctrl, &mut f).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::FwReady,
                ..
            }
        ),
        "{e:?}"
    );
    let ev = sim.events();
    assert!(ev.iter().any(|e| e.contains("Regdb")), "{ev:?}");
}

#[test]
fn ath12k_needs_the_regdb() {
    let (sim, mut ctrl, mut fw) = powered(model(HwRev::Wcn7850Hw20));
    let mc = sim.with_device(|d, _| d.config().clone());
    let mut f = fw.files.fw();
    f.board2 = None;
    f.board = Some(&mc.expect.board.1);
    assert_eq!(
        run_qmi(&sim, &mut ctrl, &mut f).unwrap_err(),
        Error::from(Invalid::Board(BoardError::NotFound(Ie::Regdb)))
    );
}

#[test]
fn qca6390_big_block_is_delayed_then_chunked() {
    // Two 192 KiB buffers: the 256 KiB block fits neither.
    let mc = model(HwRev::Qca6390Hw20);
    let (sim, mut ctrl, mut fw) = powered(mc.clone());
    fw.files = Files::with_pool(
        &sim,
        [sim.alloc(192 << 10, 4096), sim.alloc(192 << 10, 4096)],
        &mc,
    );
    let mut f = fw.files.fw();
    run_qmi(&sim, &mut ctrl, &mut f).unwrap();
    assert_eq!(ctrl.detected().mem_delays, 1);
    let w = sim.with_device(|d, _| d.wlfw().clone());
    assert_eq!(w.mem_requests, 2);
    assert_eq!(w.mem.len(), 6);
    assert_eq!(
        w.requests
            .iter()
            .filter(|&&m| m == msg::RESPOND_MEM)
            .count(),
        2
    );
}

#[test]
fn wcn7850_big_block_is_delayed_then_chunked_on_64k() {
    let mc = model(HwRev::Wcn7850Hw20);
    let (sim, mut ctrl, mut fw) = powered(mc.clone());
    fw.files = Files::with_pool(
        &sim,
        [sim.alloc(768 << 10, 1 << 16), sim.alloc(768 << 10, 1 << 16)],
        &mc,
    );
    let mut f = fw.files.fw();
    run_qmi(&sim, &mut ctrl, &mut f).unwrap();
    assert_eq!(ctrl.detected().mem_delays, 1);
    let grants = fw.files.mem.grants().to_vec();
    // HOST_DDR ×4, M3_DUMP, BDF (not provided by ath12k), PAGEABLE, MLO.
    assert_eq!(grants.len(), 8);
    assert!(grants.iter().all(|g| g.addr % (64 << 10) == 0));
    assert_eq!(grants[5].addr, 0);
}

#[test]
fn a_pool_too_small_for_the_chunks_fails() {
    let mc = model(HwRev::Qca6390Hw20);
    let (sim, mut ctrl, mut fw) = powered(mc.clone());
    fw.files = Files::with_pool(
        &sim,
        [sim.alloc(64 << 10, 4096), sim.alloc(64 << 10, 4096)],
        &mc,
    );
    let mut f = fw.files.fw();
    let e = run_qmi(&sim, &mut ctrl, &mut f).unwrap_err();
    assert!(
        matches!(e, Error::Invalid(Invalid::BufferTooSmall { .. })),
        "{e:?}"
    );
}

#[test]
fn a_restart_hands_the_firmware_the_same_memory() {
    let (sim, mut ctrl) = world(model(HwRev::Qca6390Hw20));
    let mut fw = Fw::load(&sim);
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    let first = fw.files.mem.grants().to_vec();
    sim.run(ctrl.power_down(&sim)).unwrap();
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    assert_eq!(fw.files.mem.grants(), first);
    // cal_done is sent from the second boot on.
    let hc = sim.with_device(|d, _| d.wlfw().host_cap.unwrap());
    assert_eq!(hc.cal_done, Some(1));
}

#[test]
fn removal_mid_download_is_gone() {
    let (sim, mut ctrl, mut fw) = powered(model(HwRev::Qcn9074Hw10));
    sim.with_device(|d, cx| d.inject(cx, ath11k_model::Fault::VanishInBoardDownload));
    let mut f = fw.files.fw();
    let e = run_qmi(&sim, &mut ctrl, &mut f).unwrap_err();
    assert_eq!(e.kind(), Kind::Gone);
    assert!(sim.with_device(|d, _| d.wlfw().files.contains_key(&bdf_type::BIN)));
}
