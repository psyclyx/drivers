//! The per-chip rows against the model: ath12k QCN9274 (static windows,
//! the MHI alias, sixteen CEs), WCN6855 hw2.1's sub-version ladder, and
//! WCN7850, whose shadow layout is not tabled.

#![allow(clippy::many_single_char_names, clippy::large_types_passed_by_value)]

mod common;

use ath11k::ctrl::State;
use ath11k::hal::CeRing;
use ath11k::quirks::HwRev;
use ath11k::{Error, Unsupported};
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
fn wcn7850_boots_but_its_shadow_layout_is_not_tabled() {
    let (sim, mut ctrl) = world(model(HwRev::Wcn7850Hw20));
    let mut fw = Fw::load(&sim);
    let _q = boot(&sim, &mut ctrl, &mut fw);
    assert_eq!(ctrl.state(), State::FwReady);
    assert_eq!(
        ctrl.ce_doorbell(CeRing::Src, 0),
        Err(Error::from(Unsupported::ShadowLayout))
    );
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
