//! The per-chip rows against the model: ath12k QCN9274 (static windows,
//! the MHI alias, sixteen CEs), WCN6855 hw2.1's sub-version ladder, and
//! WCN7850 over its ath12k shadow-register layout.

#![allow(clippy::many_single_char_names, clippy::large_types_passed_by_value)]

mod common;

use ath11k::ctrl::State;
use ath11k::hal::CeRing;
use ath11k::qmi_link::SCRATCH;
use ath11k::quirks::HwRev;
use ath11k::wire::qmi::msg;
use ath11k_model::{MEM_AFC, pci_config};
use common::*;

#[test]
fn qcn9274_comes_up() {
    let (sim, mut ctrl) = world(model(HwRev::Qcn9274Hw20));
    let mut fw = Fw::load(&sim);
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    assert_eq!(ctrl.state(), State::Running);
    assert_eq!(ctrl.chip().unwrap().name, "qcn9274 hw2.0");
}

#[test]
fn wcn6855_sub_versions_pick_the_row() {
    for (rev, name) in [
        (HwRev::Wcn6855Hw20, "wcn6855 hw2.0"),
        (HwRev::Wcn6855Hw21, "wcn6855 hw2.1"),
        (HwRev::Qca2066Hw21, "qca2066 hw2.1"),
        (HwRev::Qca6698aqHw21, "qca6698aq hw2.1"),
    ] {
        let (sim, mut ctrl) = world(model(rev));
        let mc = sim.with_device(|d, _| d.config().clone());
        ctrl.init_pci(&pci_config(&mc));
        assert_eq!(ctrl.identify(&sim).unwrap().name, name);
    }
}

#[test]
fn wcn6855_comes_up() {
    let (sim, mut ctrl) = world(model(HwRev::Wcn6855Hw21));
    let mut fw = Fw::load(&sim);
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    assert_eq!(ctrl.state(), State::Running);
}

#[test]
fn wcn7850_comes_up_over_shadow_registers() {
    let (sim, mut ctrl) = world(model(HwRev::Wcn7850Hw20));
    let mut fw = Fw::load(&sim);
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    assert_eq!(ctrl.state(), State::Running);
    // The ath12k shadow plan: 29 non-CE rings, then CE0 src, CE1 dst +
    // status, CE2 dst + status, CE3 src, CE4 src; sent as shadow_reg_v3.
    let shadow = sim.with_device(|d, _| d.wlfw().shadow.clone());
    assert_eq!(shadow.len(), 36);
    assert_eq!(shadow[0], 0x00a3_8000 + 0x3048 + 4);
    assert_eq!(ctrl.ce_doorbell(CeRing::Src, 0), Ok(0x8fc + 4 * 29));
    // PHY_CAP said two radios and single-chip MLO: HOST_CAP advertised it.
    assert_eq!(ctrl.detected().num_radios, 2);
    assert!(ctrl.detected().mlo);
    let hc = sim.with_device(|d, _| d.wlfw().host_cap).unwrap();
    assert_eq!(hc.mlo.unwrap().chips[0].hw_link_id, [0, 1]);
    assert_eq!(hc.feature_list, Some(0x18));
}

#[test]
fn init_pci_disables_aspm_and_enables_msi() {
    let (sim, mut ctrl) = world(model(HwRev::Qca6390Hw20));
    let mc = sim.with_device(|d, _| d.config().clone());
    let pci = pci_config(&mc);
    ctrl.init_pci(&pci);
    assert_eq!(ctrl.detected().aspm, Some(3));
    let exp = hw::pci::pcie::ExpCap::find(&pci).unwrap();
    assert_eq!(exp.lnkctl(&pci).get(hw::pci::pcie::Lnkctl::ASPMC), 0);
    ctrl.restore_aspm(&pci);
    assert_eq!(exp.lnkctl(&pci).get(hw::pci::pcie::Lnkctl::ASPMC), 3);
}

#[test]
fn qcc2072_comes_up_with_its_auxiliary_microcode() {
    let (sim, mut ctrl) = world(model(HwRev::Qcc2072Hw10));
    let mut fw = Fw::load(&sim);
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    assert_eq!(ctrl.state(), State::Running);
    assert_eq!(ctrl.chip().unwrap().name, "qcc2072 hw1.0");
    let (w, resets, hot) = sim.with_device(|d, _| {
        (
            d.wlfw().clone(),
            d.global_resets,
            [d.soc(0x01e6_5304), d.soc(0x01e4_02bc)],
        )
    });
    assert_eq!(w.aux_uc_ok, Some(true));
    assert_eq!(w.host_cap.unwrap().feature_list, Some(0x58));
    // The software reset ran, over this chip's hot-reset register only.
    assert_eq!((resets, hot), (1, [0x10, 0]));
}

#[test]
fn peach_boots_as_cnss2_does_it() {
    let mc = model(HwRev::PeachHw20);
    let mut config = config_for(&mc);
    config.platform.wake_msi = Some(13);
    config.platform.name = Some("qcom,canoe");
    let (sim, mut ctrl) = world_with(mc, config);
    let mut fw = Fw::load(&sim);
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    assert_eq!(ctrl.state(), State::Running);
    let (w, resets, warm) = sim.with_device(|d, _| {
        (
            d.wlfw().clone(),
            d.global_resets,
            d.soc(ath11k::regs::soc::GCC_GCC_PCIE_HOT_RST),
        )
    });
    // WLAN_EN reset the chip: no software reset touched it.
    assert_eq!((resets, warm), (0, 0));
    // cnss_wlfw_server_arrive() .. cnss_fw_mem_ready_hdlr(), then the WLAN
    // driver's enable; no PHY_CAP.
    let want = [
        vec![msg::IND_REGISTER, msg::HOST_CAP, msg::RESPOND_MEM, msg::CAP],
        vec![msg::BDF_DOWNLOAD; 4], // regdb, then 13000 bytes of board data
        vec![msg::M3_INFO, msg::AUX_UC_INFO],
        vec![msg::WLAN_INI, msg::WLAN_CFG, msg::WLAN_MODE],
    ]
    .concat();
    assert_eq!(w.requests, want);
    assert_eq!(w.refusals, Vec::<String>::new());
    assert!(!w.fw_ready_enable);
    assert_eq!(
        w.platform,
        (Some(13), Some("qcom,canoe".into()), Some(2)),
        "wake MSI, platform, release build"
    );
    assert_eq!(w.aux_uc_ok, Some(true));
    // The AFC segment, which ath12k would answer with address zero.
    assert!(w.mem.iter().any(|g| g.ty == MEM_AFC && g.addr != 0));
    // WCN7850's shadow layout over CE2 and CE3 of 3520 bytes.
    assert_eq!(w.shadow.len(), 36);
    assert_eq!(ctrl.ce_doorbell(CeRing::Src, 0), Ok(0x8fc + 4 * 29));
    assert_eq!(ctrl.chip().unwrap().host_ce[3].src_sz_max, 3520);
}

#[test]
fn peach_gets_the_trace_configuration_last() {
    let mc = model(HwRev::PeachHw20);
    let config = config_for(&mc);
    let (sim, mut ctrl) = world_with(mc, config);
    let mut fw = Fw::load(&sim);
    let file: Vec<u8> = (0..13_000u32).map(|n| n as u8).collect();
    fw.files.qdss = Some(file.clone());
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    assert_eq!(ctrl.state(), State::Running);
    let w = sim.with_device(|d, _| d.wlfw().clone());
    assert_eq!(w.qdss, file);
    let aux = w.requests.iter().position(|r| *r == msg::AUX_UC_INFO);
    let after = &w.requests[aux.unwrap() + 1..];
    assert_eq!(after[..3], [msg::QDSS_CONFIG; 3]);
    assert_eq!(after[3], msg::WLAN_INI);
}

#[test]
fn peach_restarts_after_a_power_cycle() {
    let (sim, mut ctrl) = world(model(HwRev::PeachHw20));
    let mut fw = Fw::load(&sim);
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    sim.run(ctrl.power_down(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Off);
    sim.with_device(|d, _| d.power_cycle());
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    assert_eq!(ctrl.state(), State::Running);
}

#[test]
fn peach_v1_is_refused() {
    let mut mc = model(HwRev::PeachHw20);
    mc.soc_version = 0x100;
    let (sim, mut ctrl) = world(mc);
    assert!(matches!(
        ctrl.identify(&sim),
        Err(ath11k::Error::Unsupported(ath11k::Unsupported::Soc(_)))
    ));
}

#[test]
fn peach_without_the_microcode_it_asks_for_is_refused() {
    let mc = model(HwRev::PeachHw20);
    let (sim, mut ctrl) = world(mc);
    let mut fw = Fw::load(&sim);
    fw.files.mem = ath11k::FwMem::new([sim.alloc(2 << 20, 1 << 16), sim.alloc(1 << 20, 1 << 16)]);
    ctrl.identify(&sim).unwrap();
    sim.run(ctrl.power_up(&sim, &mut fw.image())).unwrap();
    let mut q = qmi_link(&sim, &ctrl);
    let mut scratch = vec![0u8; ath11k::qmi_link::SCRATCH];
    assert_eq!(
        sim.run(ctrl.qmi_bring_up(&sim, &mut q, &mut fw.files.fw(), &mut scratch)),
        Err(ath11k::Error::from(ath11k::Invalid::NoAuxUc))
    );
}

#[test]
fn peach_without_a_regulatory_database_ignores_it() {
    let mut mc = model(HwRev::PeachHw20);
    mc.expect.regdb = None;
    let (sim, mut ctrl) = world(mc);
    let mut fw = Fw::load(&sim);
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    assert_eq!(ctrl.state(), State::Running);
}

#[test]
fn peach_calibrates_once_and_says_so_the_next_time() {
    let mc = model(HwRev::PeachHw20);
    let config = config_for(&mc);
    let (sim, mut ctrl) = world_with(mc.clone(), config);
    let mut fw = Fw::load(&sim);
    ctrl.init_pci(&pci_config(&mc));
    ctrl.identify(&sim).unwrap();
    sim.run(ctrl.power_up(&sim, &mut fw.image())).unwrap();
    let mut q = qmi_link(&sim, &ctrl);
    let mut scratch = vec![0u8; SCRATCH];
    sim.run(ctrl.qmi_calibrate(&sim, &mut q, &mut fw.files.fw(), &mut scratch))
        .unwrap();
    let w = sim.with_device(|d, _| d.wlfw().clone());
    assert_eq!(w.host_cap.unwrap().cal_done, Some(0));
    // cnss_fw_ready_hdlr(), cnss_cold_boot_cal_done_hdlr()
    assert!(w.requests.ends_with(&[
        msg::AUX_UC_INFO,
        msg::CAL_REPORT,
        msg::WLAN_MODE,
        msg::WLAN_MODE
    ]));
    assert_eq!(w.refusals, Vec::<String>::new());
    assert!(ctrl.detected().cal_done);
}
