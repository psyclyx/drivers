//! Fault injection: every bounded wait reports what it waited for, a
//! vanished device is `Gone`, `SYSErr` leads to recovery, and a
//! failed sequence leaves the controller `Failed` until reset.

mod common;

use common::*;
use hw::pci::{PCI_STATUS, PciKey};
use hw::{PciConfig, PciId};
use r8169::ctrl::{Config, State};
use r8169::wire::TxOpts;
use r8169::{Error, Timeouts, Wait};
use r8169_model::{Chip, Fault};

fn waited_for(r: Result<impl core::fmt::Debug, Error>) -> Wait {
    match r {
        Err(Error::Timeout { waiting_for, .. }) => waiting_for,
        other => panic!("expected a timeout, got {other:?}"),
    }
}

#[test]
fn chip_reset_that_never_completes() {
    let (sim, mut ctrl, _) = world(model(Chip::Rtl8169sc));
    sim.with_device(|m, _| m.inject(Fault::ResetNeverDone));
    let t0 = sim.now();
    assert_eq!(waited_for(sim.run(ctrl.reset(&sim))), Wait::ChipReset);
    assert_eq!(ctrl.state(), State::Failed);
    // Bounded by Linux's rtl_loop_wait_low(.., 100, 100): 10 ms.
    let took = sim.now().since(t0);
    assert!(
        took >= Timeouts::LINUX.chip_reset.limit && took < Timeouts::LINUX.chip_reset.limit * 2,
        "{took:?}"
    );
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert!(e.to_string().contains("rtl_chipcmd_cond"), "{e}");
    // Clear the fault: a reset recovers.
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.reset(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Reset);
}

#[test]
fn rtl_hw_initialize_waits() {
    let (sim, mut ctrl, _) = world(model(Chip::Rtl8168h));
    sim.with_device(|m, _| m.inject(Fault::FifoNeverEmpty));
    assert_eq!(waited_for(sim.run(ctrl.reset(&sim))), Wait::TxcfgEmpty);
    let (sim, mut ctrl, _) = world(model(Chip::Rtl8125b));
    sim.with_device(|m, _| m.inject(Fault::FifoNeverEmpty));
    assert_eq!(waited_for(sim.run(ctrl.reset(&sim))), Wait::RxtxEmpty);
    let (sim, mut ctrl, _) = world(model(Chip::Rtl8168h));
    sim.with_device(|m, _| m.inject(Fault::LinkListNeverReady));
    assert_eq!(waited_for(sim.run(ctrl.reset(&sim))), Wait::LinkListReady);
}

#[test]
fn indirect_windows_that_never_answer() {
    // ERI: the 8168h reads its MAC address through it.
    let (sim, mut ctrl, _) = world(model(Chip::Rtl8168h));
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(Fault::EriNeverDone));
    assert_eq!(
        waited_for(sim.run(ctrl.read_mac_addr(&sim))),
        Wait::EriarFlag
    );

    // GPHY OCP: the 8168h PHY.
    let (sim, mut ctrl, pci) = world(model(Chip::Rtl8168h));
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, RING as usize);
    sim.with_device(|m, _| m.inject(Fault::GphyOcpNeverDone));
    assert_eq!(
        waited_for(open(&sim, &mut ctrl, &pci, &mut tx, &mut rx, &bufs, None)),
        Wait::GphyOcpFlag
    );
    assert_eq!(ctrl.state(), State::Failed);

    // PHYAR: the 8169 PHY.
    let (sim, mut ctrl, pci) = world(model(Chip::Rtl8169sc));
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    sim.with_device(|m, _| m.inject(Fault::PhyarNeverDone));
    assert_eq!(
        waited_for(open(&sim, &mut ctrl, &pci, &mut tx, &mut rx, &bufs, None)),
        Wait::PhyarFlag
    );

    // EPHY: rtl_hw_start_8168h_1()'s ephy table.
    let (sim, mut ctrl, pci) = world(model(Chip::Rtl8168h));
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    sim.with_device(|m, _| m.inject(Fault::EphyNeverDone));
    assert_eq!(
        waited_for(open(&sim, &mut ctrl, &pci, &mut tx, &mut rx, &bufs, None)),
        Wait::EphyarFlag
    );

    // CSI: the ASPM entry latency when extended config space is not reachable.
    let pci = pci_for(Chip::Rtl8168h);
    let mut config = Config::for_pci(PciKey::read_from(&pci)).unwrap();
    config.ext_cfg_space = false;
    let (sim, mut ctrl) = world_with(model(Chip::Rtl8168h), config);
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    sim.with_device(|m, _| m.inject(Fault::CsiNeverDone));
    assert_eq!(
        waited_for(open(&sim, &mut ctrl, &pci, &mut tx, &mut rx, &bufs, None)),
        Wait::CsiarFlag
    );
    // Without the fault the latency byte goes through CSI 0x070c.
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.reset(&sim)).unwrap();
    open(&sim, &mut ctrl, &pci, &mut tx, &mut rx, &bufs, None).unwrap();
    assert_eq!(sim.with_device(|m, _| m.csi(0x070c)) >> 24, 0x27);
}

#[test]
fn phy_reset_that_never_completes() {
    let (sim, mut ctrl, pci) = world(model(Chip::Rtl8125b));
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, RING as usize);
    sim.with_device(|m, _| m.inject(Fault::PhyResetStuck));
    assert_eq!(
        waited_for(open(&sim, &mut ctrl, &pci, &mut tx, &mut rx, &bufs, None)),
        Wait::PhyReset
    );
}

#[test]
fn counters_that_never_complete() {
    let l = live(model(Chip::Rtl8168h));
    let buf = l.sim.alloc(256, 64);
    l.sim.with_device(|m, _| m.inject(Fault::CountersStuck));
    assert_eq!(
        waited_for(l.sim.run(l.ctrl.dump_counters(&l.sim, &buf))),
        Wait::CountersCmd
    );
}

#[test]
fn cleanup_resets_even_when_the_fifo_never_drains() {
    // Linux waits rtl_loop_wait_high(.., 100, 42) and resets anyway.
    let mut l = live(model(Chip::Rtl8168h));
    l.sim.with_device(|m, _| m.inject(Fault::FifoNeverEmpty));
    let before = l.sim.with_device(|m, _| m.resets);
    l.sim
        .run(l.ctrl.down(&l.sim, &l.pci, &mut l.tx))
        .expect("down");
    assert_eq!(l.sim.with_device(|m, _| m.resets), before + 1);
    assert!(
        l.sim
            .events()
            .iter()
            .any(|s| s.starts_with("r8169: ignored Quiesce"))
    );
}

#[test]
fn vanished_device() {
    let mut l = live(model(Chip::Rtl8168h));
    l.sim.with_device(|m, _| m.vanish());
    assert!(irq(&l.ctrl).take_irq().gone);
    assert!(matches!(
        l.sim.run(l.ctrl.check_link(&l.sim)),
        Err(Error::Gone)
    ));
    assert!(matches!(l.sim.run(l.ctrl.reset(&l.sim)), Err(Error::Gone)));
    // A transmit never completes; the data path does not wait.
    let (_b, h) = l.transmit(&test_frame(60), TxOpts::default());
    assert!(!l.tx.reclaim(&l.sim, &h));
    // And a fresh attach refuses.
    let sim = sim::Sim::new(
        r8169_model::R8169Model::new(model(Chip::Rtl8168h)),
        sim::DMA_BASE,
    );
    sim.with_device(|m, _| m.vanish());
    let cfg = Config::for_pci(PciKey::new(PciId::new(0x10ec, 0x8168))).unwrap();
    assert!(matches!(Ctrl::new(sim.mmio(), cfg), Err(Error::Gone)));
}

#[test]
fn sys_err_on_8169_is_a_pci_error_and_recovers() {
    let mut l = live(model(Chip::Rtl8169sc));
    l.sim.with_device(|m, _| m.inject(Fault::SysErr));
    let ev = irq(&l.ctrl).take_irq();
    assert!(ev.ours && ev.pci_error);
    // rtl8169_pcierr_interrupt(): clear PCI_STATUS, reset.
    l.pci.write16(PCI_STATUS, 0x2000);
    let _ = r8169::pcie::status_get_and_clear_errors(&l.pci);
    let resets = l.sim.with_device(|m, _| m.resets);
    l.sim
        .run(l.ctrl.recover(
            &l.sim,
            &l.pci,
            None,
            &mut l.tx,
            core::slice::from_mut(&mut l.rx),
        ))
        .expect("recover");
    assert_eq!(l.sim.with_device(|m, _| m.resets), resets + 1);
    // Traffic flows again from descriptor 0.
    assert_eq!(l.rx.cur().0, 0);
    let f = test_frame(200);
    let r = l.inject(&f).unwrap();
    assert_eq!(l.rx_bytes(&r), f);
    let (_b, h) = l.transmit(&test_frame(60), TxOpts::default());
    assert!(l.tx.reclaim(&l.sim, &h));
    // On an 8168 SYSErr is neither unmasked nor a PCI error.
    let l = live(model(Chip::Rtl8168h));
    // Acknowledge the LinkChg left from bring-up.
    let _ = irq(&l.ctrl).take_irq();
    l.ctrl.irq_enable();
    l.sim.with_device(|m, _| m.inject(Fault::SysErr));
    let ev = irq(&l.ctrl).take_irq();
    assert!(!ev.ours && !ev.pci_error);
}
