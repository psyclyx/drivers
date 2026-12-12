//! The per-chip rows against the model: ath12k QCN9274 (static windows,
//! the MHI alias, sixteen CEs), WCN6855 hw2.1's sub-version ladder, and
//! WCN7850 over its ath12k shadow-register layout.

#![allow(clippy::many_single_char_names, clippy::large_types_passed_by_value)]

mod common;

use ath11k::ctrl::State;
use ath11k::hal::CeRing;
use ath11k::quirks::HwRev;
use ath11k_model::pci_config;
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
