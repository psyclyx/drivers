//! Per-function services against the model: resets, power states,
//! MSI/MSI-X, MPS, link retraining, ACS/ARI/PTM, ASPM and SR-IOV.

mod common;

use core::time::Duration;

use common::*;
use pure_hw::{ArrayMmio, MsiMsg, MsixTable};
use pure_pci::bus::Bdf;
use pure_pci::error::{Error, Invalid, Reset, Unsupported, Wait};
use pure_pci::wire::aspm::LinkState;
use pure_pci::wire::bar::BarKind;
use pure_pci::wire::pcie::PortType;
use pure_pci::wire::pm::PowerState;
use pure_pci_model::{Fault, ModelConfig, PciModel, Spec};
use pure_sim::trace;

fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

#[test]
fn flr_resets_the_function_and_waits_for_it() {
    let (sim, ctrl, ids, topo) = std_world();
    let d = dev(&ctrl, &topo, Bdf::new(4, 0, 0));
    assert!(d.has_flr());
    d.enable(true, false);
    d.set_master(true);
    assert_eq!(peek(&sim, ids.nvme, 4, 2) & 0x6, 0x6);
    let bar = peek(&sim, ids.nvme, 0x10, 4);
    assert_ne!(bar & !0xf, 0);
    let t0 = sim.now();
    sim.clear_trace();
    sim.run(d.flr(&sim)).expect("flr");
    // FLR returned the function to its defaults: decoding off, BAR cleared.
    assert_eq!(peek(&sim, ids.nvme, 4, 2) & 0x7, 0);
    assert_eq!(peek(&sim, ids.nvme, 0x10, 4) & !0xf, 0);
    assert!(sim.now() - t0 >= ms(100), "waited the FLR delay");
    let devctl = Bdf::new(4, 0, 0).ecam_offset() + 0x40 + 0x08;
    let _ = devctl;
    let flr_write = sim
        .trace()
        .iter()
        .position(|a| matches!(a, pure_sim::Access::Write { value, .. } if value & 0x8000 != 0));
    assert!(flr_write.is_some());
}

#[test]
fn flr_gives_up_on_a_function_that_never_returns() {
    let (sim, ctrl, ids, topo) = std_world();
    sim.with_device(|m, _| m.inject(Fault::SlowReset(ids.nvme, 10_000)));
    let d = dev(&ctrl, &topo, Bdf::new(4, 0, 0));
    let e = sim.run(d.flr(&sim)).unwrap_err();
    assert_eq!(e, Error::NotReady { after: Reset::Flr });
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("not ready") && l.contains("FLR"))
    );
    // A function without FLR, and a quirked one, refuse.
    let nic = dev(&ctrl, &topo, Bdf::new(0, 1, 0));
    assert_eq!(
        sim.run(nic.flr(&sim)),
        Err(Error::Unsupported(Unsupported::Flr))
    );
    let mut f = *topo.find_bdf(Bdf::new(4, 0, 0)).unwrap();
    f.quirks |= pure_pci::Quirks::NO_FLR_RESET;
    assert!(!ctrl.device(&f).has_flr());
}

#[test]
fn power_states_follow_the_pm_rules() {
    let (sim, ctrl, ids, topo) = std_world();
    let d = dev(&ctrl, &topo, Bdf::new(0, 1, 0));
    assert_eq!(d.power_state(), Ok(PowerState::D0));
    let t0 = sim.now();
    sim.run(d.set_power_state(&sim, PowerState::D3hot)).unwrap();
    assert!(sim.now() - t0 >= ms(10));
    assert_eq!(d.power_state(), Ok(PowerState::D3hot));
    // D3hot to D1 is going the wrong way.
    assert!(matches!(
        sim.run(d.set_power_state(&sim, PowerState::D1)),
        Err(Error::Invalid(Invalid::PowerTransition { .. }))
    ));
    // Back to D0: the function was reset (NO_SOFT_RESET clear).
    sim.run(d.set_power_state(&sim, PowerState::D0)).unwrap();
    assert_eq!(d.power_state(), Ok(PowerState::D0));
    assert_eq!(peek(&sim, ids.nic, 0x10, 4) & !0xf, 0);
    // The NVMe's PMC has no D1/D2.
    let n = dev(&ctrl, &topo, Bdf::new(4, 0, 0));
    assert_eq!(
        sim.run(n.set_power_state(&sim, PowerState::D2)),
        Err(Error::Unsupported(Unsupported::PowerState(PowerState::D2)))
    );
    // The NIC's has D1 (PMC 0xc823 has no D1 bit: refused by the device).
    sim.run(n.pm_reset(&sim)).unwrap();
    n.pme_enable(true).unwrap();
    let pm = topo.find_bdf(Bdf::new(4, 0, 0)).unwrap().caps.pm.unwrap();
    assert_ne!(peek(&sim, ids.nvme, u16::from(pm) + 4, 2) & 0x0100, 0);
    // A function without PM.
    let up = dev(&ctrl, &topo, Bdf::new(2, 0, 0));
    assert_eq!(
        up.power_state(),
        Err(Error::Unsupported(Unsupported::PowerManagement))
    );
}

#[test]
fn a_device_that_refuses_a_state_is_reported() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    let f = m.add(root, 0, 0, Spec::endpoint(E1000E, 0x02_0000).pm(0x0603));
    m.inject(Fault::StuckPower(f));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    let d = dev(&ctrl, &topo, Bdf::new(0, 0, 0));
    assert_eq!(
        sim.run(d.set_power_state(&sim, PowerState::D1)),
        Err(Error::PowerStateRefused {
            wanted: PowerState::D1,
            actual: PowerState::D0
        })
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("Refused to change power state"))
    );
}

#[test]
fn msi_programs_the_message_and_vector_count() {
    let (sim, ctrl, ids, topo) = std_world();
    let d = dev(&ctrl, &topo, Bdf::new(0, 1, 0));
    let info = d.msi_info().unwrap();
    assert_eq!(info.vec_count(), 4);
    assert!(info.is_64 && info.can_mask);
    let msg = MsiMsg {
        address: 0x0000_0001_fee0_0000,
        data: 0x4040,
    };
    assert_eq!(d.msi_enable(msg, 3), Ok(4));
    let pos = u16::from(topo.find_bdf(Bdf::new(0, 1, 0)).unwrap().caps.msi.unwrap());
    let flags = peek(&sim, ids.nic, pos + 2, 2);
    assert_eq!(flags & 0x1, 1, "enabled");
    assert_eq!((flags >> 4) & 7, 2, "4 vectors");
    assert_eq!(peek(&sim, ids.nic, pos + 4, 4), 0xfee0_0000);
    assert_eq!(peek(&sim, ids.nic, pos + 8, 4), 1);
    assert_eq!(peek(&sim, ids.nic, pos + 12, 2), 0x4040);
    assert_eq!(
        peek(&sim, ids.nic, pos + 16, 4),
        0b1000,
        "vector 3 stays masked"
    );
    assert_ne!(peek(&sim, ids.nic, 4, 2) & 0x0400, 0, "INTx disabled");
    d.msi_set_masked(0, true).unwrap();
    assert_eq!(peek(&sim, ids.nic, pos + 16, 4), 0b1001);
    assert_eq!(
        d.msi_set_masked(9, true),
        Err(Error::Invalid(Invalid::MsiVectors(9)))
    );
    assert_eq!(
        d.msi_enable(msg, 5),
        Err(Error::Invalid(Invalid::MsiVectors(5)))
    );
    d.msi_disable().unwrap();
    assert_eq!(peek(&sim, ids.nic, pos + 2, 2) & 1, 0);
    assert_eq!(peek(&sim, ids.nic, 4, 2) & 0x0400, 0, "INTx back");
    let nv = dev(&ctrl, &topo, Bdf::new(4, 0, 0));
    assert_eq!(nv.msi_info(), Err(Error::Unsupported(Unsupported::Msi)));
}

#[test]
fn msix_is_enabled_masked_programmed_and_unmasked_in_order() {
    let (sim, ctrl, ids, topo) = std_world();
    let d = dev(&ctrl, &topo, Bdf::new(4, 0, 0));
    let cap = d.msix_cap().unwrap();
    assert_eq!(
        (cap.table_size, cap.table_bir, cap.table_offset),
        (8, 0, 0x2000)
    );
    let regs = ArrayMmio::<32>::new();
    let table = MsixTable::new(&regs, cap.table_size);
    let msgs = [
        MsiMsg {
            address: 0xfee0_0000,
            data: 0x30,
        },
        MsiMsg {
            address: 0xfee0_1000,
            data: 0x31,
        },
    ];
    sim.clear_trace();
    d.msix_enable(&table, &msgs).unwrap();
    assert_eq!(table.read_message(1), Some(msgs[1]));
    assert!(!table.is_masked(0) && !table.is_masked(1));
    assert!(table.is_masked(2), "unused entries stay masked");
    let ctl_off = Bdf::new(4, 0, 0).ecam_offset() + usize::from(cap.offset) + 2;
    let w = trace::writes(&sim.trace(), ctl_off);
    assert_eq!(w.len(), 3, "{w:?}");
    assert_eq!(w[1].1 & 0xc000, 0xc000, "enable with function mask");
    assert_eq!(w[2].1 & 0xc000, 0x8000, "function mask dropped last");
    assert_eq!(
        peek(&sim, ids.nvme, u16::from(cap.offset) + 2, 2) & 0xc000,
        0x8000
    );
    assert_eq!(
        d.msix_enable(&table, &[msgs[0]; 9]),
        Err(Error::Invalid(Invalid::MsixEntry(9)))
    );
    d.msix_disable(&table).unwrap();
    assert_eq!(
        peek(&sim, ids.nvme, u16::from(cap.offset) + 2, 2) & 0xc000,
        0
    );
    assert!(table.is_masked(0));
}

#[test]
fn mps_and_read_request_size() {
    let (_sim, ctrl, _ids, topo) = std_world();
    let d = dev(&ctrl, &topo, Bdf::new(4, 0, 0));
    assert_eq!(d.mps(), Ok(128));
    d.set_mps(256).unwrap();
    assert_eq!(d.mps(), Ok(256));
    assert_eq!(
        d.set_mps(512),
        Err(Error::Invalid(Invalid::Mps(512))),
        "above MPSS"
    );
    assert_eq!(d.set_mps(300), Err(Error::Invalid(Invalid::Mps(300))));
    assert_eq!(d.readrq(), Ok(512));
    d.set_readrq(4096).unwrap();
    assert_eq!(d.readrq(), Ok(4096));
}

#[test]
fn link_wait_and_retrain() {
    let (sim, ctrl, ids, topo) = std_world();
    let rp = dev(&ctrl, &topo, Bdf::new(0, 3, 0));
    assert!(rp.link_status().unwrap().active);
    sim.run(rp.wait_for_link(&sim, true)).unwrap();
    let t0 = sim.now();
    sim.run(rp.retrain_link(&sim)).unwrap();
    assert!(sim.now() - t0 >= ms(2));
    sim.with_device(|m, _| m.inject(Fault::TrainingStuck(ids.rp3)));
    let e = sim.run(rp.retrain_link(&sim)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::LinkTraining,
            ..
        }
    ));
    let ep = dev(&ctrl, &topo, Bdf::new(4, 0, 0));
    assert_eq!(
        sim.run(ep.retrain_link(&sim)),
        Err(Error::Unsupported(Unsupported::NotBridge))
    );
}

#[test]
fn secondary_bus_reset_resets_the_hierarchy_below() {
    let (sim, ctrl, ids, topo) = std_world();
    let ds = dev(&ctrl, &topo, Bdf::new(3, 0, 0));
    let ep = dev(&ctrl, &topo, Bdf::new(4, 0, 0));
    ep.enable(true, false);
    assert_ne!(peek(&sim, ids.nvme, 0x10, 4) & !0xf, 0);
    sim.run(ds.secondary_bus_reset(&sim));
    sim.run(ds.wait_for_secondary_bus(&sim, &ep, Reset::BusReset))
        .unwrap();
    assert_eq!(peek(&sim, ids.nvme, 0x10, 4) & !0xf, 0);
    assert_eq!(peek(&sim, ids.nvme, 4, 2), 0);
    let bc = Bdf::new(3, 0, 0).ecam_offset() + 0x3e;
    let w = trace::writes(&sim.trace(), bc);
    assert!(w.iter().any(|(_, v)| v & 0x40 != 0) && w.last().unwrap().1 & 0x40 == 0);
}

#[test]
fn acs_ari_and_ptm() {
    let (sim, ctrl, ids, topo) = std_world();
    let rp = dev(&ctrl, &topo, Bdf::new(0, 3, 0));
    let ctl = rp.enable_acs(false).unwrap();
    assert_eq!(ctl, 0x001d, "SV RR CR UF, not TB");
    let acs = sim.with_device(|m, _| m.caps(ids.rp3)).acs.unwrap();
    assert_eq!(peek(&sim, ids.rp3, acs + 6, 2), 0x001d);
    assert_eq!(rp.set_ari_forwarding(true), Ok(true));
    let ptm = rp.ptm_cap().unwrap();
    assert!(ptm.root && ptm.responder);
    rp.enable_ptm(ptm.granularity, true).unwrap();
    let p = sim.with_device(|m, _| m.caps(ids.rp3)).ptm.unwrap();
    assert_eq!(peek(&sim, ids.rp3, p + 8, 4) & 0x3, 0x3);
    rp.disable_ptm().unwrap();
    assert_eq!(peek(&sim, ids.rp3, p + 8, 4) & 0x3, 0);
    let ep = dev(&ctrl, &topo, Bdf::new(4, 0, 0));
    assert_eq!(ep.ptm_cap(), Err(Error::Unsupported(Unsupported::Ptm)));
}

#[test]
fn aspm_and_l1_substates_are_enabled_in_spec_order() {
    let (sim, ctrl, ids, topo) = std_world();
    let up = dev(&ctrl, &topo, Bdf::new(0, 2, 0));
    let down = dev(&ctrl, &topo, Bdf::new(1, 0, 0));
    let before = pure_pci::aspm::read(&up, &down, true).unwrap();
    assert!(before.capable.contains(LinkState::L1));
    assert!(before.capable.contains(LinkState::L1_2));
    assert_eq!(before.enabled, LinkState::NONE);
    sim.clear_trace();
    let want = LinkState::L1 | LinkState::L1_1 | LinkState::L1_2;
    let got = pure_pci::aspm::configure(&up, &down, want, true).unwrap();
    assert_eq!(got, want);
    let after = pure_pci::aspm::read(&up, &down, true).unwrap();
    assert_eq!(after.enabled, want);
    // L1 set upstream before downstream.
    let t = sim.trace();
    let up_lnkctl = Bdf::new(0, 2, 0).ecam_offset() + 0x40 + 0x10;
    let dn_off = sim.with_device(|m, _| m.caps(ids.slot_nvme)).exp.unwrap();
    let dn_lnkctl = Bdf::new(1, 0, 0).ecam_offset() + usize::from(dn_off) + 0x10;
    let rp_exp = sim.with_device(|m, _| m.caps(ids.slot_port)).exp.unwrap();
    let up_lnkctl = up_lnkctl - 0x40 + usize::from(rp_exp);
    let a = trace::find_write(&t, up_lnkctl, |v| v & 2 != 0).expect("upstream L1");
    let b = trace::find_write(&t, dn_lnkctl, |v| v & 2 != 0).expect("downstream L1");
    assert!(a < b);
    // Turning everything off again.
    let got = pure_pci::aspm::configure(&up, &down, LinkState::NONE, true).unwrap();
    assert_eq!(got, LinkState::NONE);
    assert_eq!(
        pure_pci::aspm::read(&up, &down, true).unwrap().enabled,
        LinkState::NONE
    );
    // Without an LTR path L1.2 is not offered.
    assert!(
        !pure_pci::aspm::read(&up, &down, false)
            .unwrap()
            .capable
            .contains(LinkState::L1_2)
    );
}

#[test]
fn sriov_enables_vfs_within_the_bus_range() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    let rp = m.add(root, 1, 0, root_port(1, None));
    let pf = m.add(
        m.child(rp),
        0,
        0,
        Spec::endpoint(PciId_PF, 0x02_0000)
            .bar(0, BarKind::Mem64 { prefetch: true }, 0x2_0000)
            .pcie(PortType::Endpoint, DEVCAP_FLR, lnkcap(0), None)
            .ari(0)
            .sriov(8, 0x80, 2, 0x10ed),
    );
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    let d = dev(&ctrl, &topo, Bdf::new(1, 0, 0));
    let info = d.sriov_info().unwrap();
    assert_eq!(
        (info.total_vfs, info.vf_device, info.enabled),
        (8, 0x10ed, false)
    );
    assert_eq!(d.vf_bdf(8, 0), Ok(Bdf::from_devfn(1, 0x80)));
    assert_eq!(d.vf_bdf(8, 7), Ok(Bdf::from_devfn(1, 0x8e)));
    assert_eq!(d.sriov_set_page_size(12), Ok(4096));
    assert_eq!(
        sim.run(d.sriov_enable(&sim, 9, 1, true)),
        Err(Error::Invalid(Invalid::VfCount(9)))
    );
    sim.run(d.sriov_enable(&sim, 4, 1, true)).unwrap();
    let s = sim.with_device(|m, _| m.caps(pf)).sriov.unwrap();
    assert_eq!(peek(&sim, pf, s + 8, 2) & 0x19, 0x19, "VFE, MSE, ARI");
    assert_eq!(peek(&sim, pf, s + 0x10, 2), 4);
    assert!(d.sriov_info().unwrap().enabled);
    assert_eq!(
        sim.run(d.sriov_enable(&sim, 4, 1, true)),
        Err(Error::Sriov(pure_pci::error::SriovError::AlreadyEnabled))
    );
    sim.run(d.sriov_disable(&sim)).unwrap();
    assert_eq!(peek(&sim, pf, s + 0x10, 2), 0);
    let nic = dev(&ctrl, &topo, Bdf::new(1, 0, 0));
    let _ = nic;
}

#[allow(non_upper_case_globals)]
const PciId_PF: pure_hw::PciId = pure_hw::PciId::new(0x8086, 0x10fb);

#[test]
fn a_gone_function_is_reported() {
    let (sim, ctrl, ids, topo) = std_world();
    sim.with_device(|m, _| m.inject(Fault::Vanish(ids.nvme)));
    let d = dev(&ctrl, &topo, Bdf::new(4, 0, 0));
    assert!(d.is_gone());
    assert_eq!(d.power_state(), Err(Error::ControllerGone));
    assert_eq!(sim.run(d.flr(&sim)), Err(Error::ControllerGone));
}
