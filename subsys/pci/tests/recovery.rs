//! Error reporting and recovery against the model: AER, DPC and native
//! hotplug, including fault injection.

mod common;

use common::*;
use pci::assign;
use pci::bus::Bdf;
use pci::error::{Error, Wait};
use pci::hotplug::SlotPort;
use pci::topology::WindowKind;
use pci::wire::aer::Severity;
use pci::wire::dpc::TriggerReason;
use pci::wire::hotplug::{Action, Slot, SlotState};
use pci_model::{Fault, ModelConfig};

#[test]
fn aer_reports_reach_the_root_port_with_the_source() {
    let (sim, ctrl, ids, topo) = std_world();
    let rp = dev(&ctrl, &topo, Bdf::new(0, 3, 0));
    let ep = dev(&ctrl, &topo, Bdf::new(4, 0, 0));
    rp.aer_root_enable().unwrap();
    ep.aer_enable_reporting().unwrap();
    assert!(!sim.irq_asserted());
    assert_eq!(rp.take_aer_irq(), Ok(None));
    // A correctable Bad TLP (bit 6) at 04:00.0.
    sim.with_device(|m, _| {
        m.inject(Fault::Aer {
            func: ids.nvme,
            correctable: true,
            bit: 6,
            fatal: false,
        });
    });
    assert!(sim.irq_asserted(), "root port signals the error");
    let errs = rp.take_aer_irq().unwrap().expect("an error");
    let e0 = errs[0].unwrap();
    assert_eq!(e0.severity, Severity::Correctable);
    assert_eq!(Bdf::from_rid(e0.source_id), Bdf::new(4, 0, 0));
    assert!(errs[1].is_none());
    assert!(!sim.irq_asserted(), "acknowledged");
    let r = ep.aer_report(Severity::Correctable).unwrap();
    assert_eq!(r.unmasked(), 1 << 6);
    let line = r.errors().next().unwrap();
    assert_eq!(line.name, "BadTLP");
    ep.aer_clear(&r).unwrap();
    assert_eq!(ep.aer_report(Severity::Correctable).unwrap().status, 0);
    // A non-fatal Completion Timeout (bit 14): first error pointer.
    sim.with_device(|m, _| {
        m.inject(Fault::Aer {
            func: ids.nvme,
            correctable: false,
            bit: 14,
            fatal: false,
        });
    });
    let errs = rp.take_aer_irq().unwrap().unwrap();
    assert_eq!(errs[0].unwrap().severity, Severity::NonFatal);
    let r = ep.aer_report(Severity::NonFatal).unwrap();
    assert_eq!(r.first_error, Some(14));
    assert!(r.errors().any(|l| l.first));
    let _ = ctrl;
}

#[test]
fn fatal_error_triggers_dpc_and_recovery_brings_the_link_back() {
    let (sim, ctrl, ids, topo) = std_world();
    let rp = dev(&ctrl, &topo, Bdf::new(0, 2, 0));
    let ep = dev(&ctrl, &topo, Bdf::new(1, 0, 0));
    rp.dpc_enable().unwrap();
    assert_eq!(rp.take_dpc_irq(), Ok(None));
    ep.enable(true, false).unwrap();
    sim.with_device(|m, _| {
        m.inject(Fault::Aer {
            func: ids.slot_nvme,
            correctable: false,
            bit: 18, // Malformed TLP
            fatal: true,
        });
    });
    // Containment: the link is down and the endpoint gone.
    assert!(sim.irq_asserted());
    let ev = rp.take_dpc_irq().unwrap().expect("triggered");
    assert_eq!(ev.reason, TriggerReason::ErrFatal);
    assert_eq!(ev.source_id.map(Bdf::from_rid), Some(Bdf::new(1, 0, 0)));
    assert!(ep.is_gone());
    assert!(!rp.link_status().unwrap().active);
    sim.run(rp.dpc_reset_link(&sim, Some(&ep))).unwrap();
    assert!(!ep.is_gone());
    assert!(rp.link_status().unwrap().active);
    assert_eq!(rp.take_dpc_irq(), Ok(None));
    // The endpoint came back reset.
    assert_eq!(peek(&sim, ids.slot_nvme, 4, 2), 0);
}

#[test]
fn hotplug_insertion_and_surprise_removal() {
    // Boot with the slot empty and off.
    let (mut m, ids) = std_model(ModelConfig::default());
    m.set_card(ids.slot_port, false);
    m.set_slot_power(ids.slot_port, false);
    let (sim, ctrl) = world(m);
    let mut topo = bring_up(&sim, &ctrl);
    assert!(topo.find_bdf(Bdf::new(1, 0, 0)).is_none());
    let port_idx = topo.index_of(Bdf::new(0, 2, 0)).unwrap();
    let port_fn = *topo.get(port_idx).unwrap();
    let windows = port_fn.bridge.unwrap().windows;
    assert!(
        windows[WindowKind::Mem.index()].range.is_some(),
        "hotplug reserve"
    );
    let mut sp = SlotPort::new(
        ctrl.function(port_fn.bdf),
        port_fn.pcie.unwrap(),
        *ctrl.timeouts(),
    )
    .unwrap();
    assert!(sp.caps().power_controller && sp.caps().attention_button);
    let occupied = sp.init();
    assert!(!occupied);
    let mut slot = Slot::new(sp.caps(), occupied);
    sim.run(sp.enable_notification(&sim, true)).unwrap();
    let mut pfd = false;
    // Insert a card: presence changes.
    sim.with_device(|m, _| m.inject(Fault::Insert(ids.slot_port)));
    let ev = sp.take_irq(&mut pfd).unwrap();
    assert_ne!(ev.events & 0x0008, 0, "PDC");
    let acts = slot.presence_or_link_change(ev.events, sp.card_present(), sp.link_active());
    assert_eq!(slot.state, SlotState::PowerOn);
    assert!(acts.iter().any(|a| a == Action::EnableSlot));
    sim.run(sp.enable_slot(&sim, &mut pfd)).unwrap();
    assert!(sp.powered() && sp.link_active());
    let _ = slot.enable_done(true);
    assert_eq!(slot.state, SlotState::On);
    // Configure what is behind it.
    let n = sim
        .run(pci::enumerate::rescan_bridge(
            &sim,
            ctrl.space(),
            port_idx,
            ctrl.config(),
            &mut topo,
        ))
        .unwrap();
    assert_eq!(n, 1);
    let out = assign::assign_below(&mut topo, port_idx, &ctrl.config().assign);
    assert_eq!((out.assigned, out.failed), (1, 0));
    ctrl.program(&topo).unwrap();
    let ep = topo.find_bdf(Bdf::new(1, 0, 0)).unwrap();
    let bar = ep.bar_mem(0).unwrap();
    assert!(
        windows[WindowKind::Mem.index()]
            .range
            .unwrap()
            .contains(&bar)
    );
    assert_eq!(
        u64::from(peek(&sim, ids.slot_nvme, 0x10, 4) & !0xf),
        bar.start
    );
    // The link event the power-on caused is acknowledged, not acted on.
    let ev = sp.take_irq(&mut pfd).unwrap();
    let _ = ev;
    // Surprise removal.
    sim.with_device(|m, _| m.inject(Fault::Remove(ids.slot_port)));
    let ev = sp.irq_handle().take_irq(&mut pfd).unwrap();
    let acts = slot.presence_or_link_change(ev.events, sp.card_present(), sp.link_active());
    assert!(
        acts.iter()
            .any(|a| a == Action::DisableSlot { surprise: true })
    );
    topo.remove_buses(1, 1);
    sim.run(sp.disable_slot(&sim)).unwrap();
    assert!(!sp.powered());
    assert!(topo.find_bdf(Bdf::new(1, 0, 0)).is_none());
}

#[test]
fn slot_commands_time_out_and_latch_and_link_failures_are_reported() {
    let (mut m, ids) = std_model(ModelConfig::default());
    m.set_card(ids.slot_port, false);
    m.set_slot_power(ids.slot_port, false);
    m.inject(Fault::CommandHang(ids.slot_port));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    let f = topo.find_bdf(Bdf::new(0, 2, 0)).unwrap();
    let mut sp = SlotPort::new(ctrl.function(f.bdf), f.pcie.unwrap(), *ctrl.timeouts()).unwrap();
    let e = sim.run(sp.power_on(&sim)).unwrap_err();
    assert!(
        !sp.command_pending(),
        "a timed-out command is not waited for again"
    );
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::CommandCompleted,
            ..
        }
    ));
    assert!(
        sim.events()
            .iter()
            .any(|l| l.contains("wait CommandCompleted timed out"))
    );
    // No card: the link never comes up and the slot is turned off again.
    let (mut m, ids) = std_model(ModelConfig::default());
    m.set_card(ids.slot_port, false);
    m.set_slot_power(ids.slot_port, false);
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    let f = topo.find_bdf(Bdf::new(0, 2, 0)).unwrap();
    let mut sp = SlotPort::new(ctrl.function(f.bdf), f.pcie.unwrap(), *ctrl.timeouts()).unwrap();
    let mut pfd = false;
    assert_eq!(
        sim.run(sp.enable_slot(&sim, &mut pfd)),
        Err(Error::Device(pci::error::Fault::LinkDown))
    );
    assert!(!sp.powered());
    // A power fault during enable.
    sim.with_device(|m, _| m.inject(Fault::Insert(ids.slot_port)));
    pfd = true;
    let _ = sp.take_irq(&mut pfd);
    let mut pf = false;
    sim.with_device(|m, _| m.inject(Fault::PowerFault(ids.slot_port)));
    let r = sim.run(sp.enable_slot(&sim, &mut pf));
    // Power-on clears the stale fault; the model raises none afterwards.
    assert_eq!(r, Ok(()));
    // A port without a slot is refused.
    let rp = topo.find_bdf(Bdf::new(0, 3, 0)).unwrap();
    assert!(SlotPort::new(ctrl.function(rp.bdf), rp.pcie.unwrap(), *ctrl.timeouts()).is_err());
}

#[test]
fn attention_button_runs_the_state_machine() {
    let (sim, ctrl, ids, topo) = std_world();
    let f = topo.find_bdf(Bdf::new(0, 2, 0)).unwrap();
    let mut sp = SlotPort::new(ctrl.function(f.bdf), f.pcie.unwrap(), *ctrl.timeouts()).unwrap();
    let occupied = sp.init();
    assert!(occupied);
    let mut slot = Slot::new(sp.caps(), occupied);
    let mut pfd = false;
    sim.with_device(|m, _| m.inject(Fault::AttentionButton(ids.slot_port)));
    let ev = sp.take_irq(&mut pfd).unwrap();
    assert_eq!(ev.events & 1, 1);
    let acts = slot.button_press();
    assert_eq!(slot.state, SlotState::BlinkingOff);
    for a in acts.iter() {
        if let Action::SetIndicators { power, attention } = a {
            sim.run(sp.set_indicators(&sim, power, attention)).unwrap();
        }
    }
    let acts = slot.button_timer_fired();
    assert_eq!(acts.get(0), Some(Action::DisableSlot { surprise: false }));
    sim.run(sp.disable_slot(&sim)).unwrap();
    let _ = slot.disable_done();
    assert_eq!(slot.state, SlotState::Off);
    assert!(!sp.powered());
    assert!(!sp.link_active());
}

#[test]
fn a_port_irq_reports_aer_and_dpc_together() {
    let (sim, ctrl, ids, topo) = std_world();
    let rp = dev(&ctrl, &topo, Bdf::new(0, 2, 0));
    let ep = dev(&ctrl, &topo, Bdf::new(1, 0, 0));
    rp.aer_root_enable().unwrap();
    rp.dpc_enable().unwrap();
    ep.aer_enable_reporting().unwrap();
    // The interrupt context gets its own copy of the stateless handle.
    let irq = rp;
    assert!(irq.take_irq().unwrap().is_none());
    sim.with_device(|m, _| {
        m.inject(Fault::Aer {
            func: ids.slot_nvme,
            correctable: false,
            bit: 18,
            fatal: true,
        });
    });
    assert!(sim.irq_asserted());
    let got = irq.take_irq().unwrap();
    assert_eq!(got.dpc.map(|e| e.reason), Some(TriggerReason::ErrFatal));
    let aer = got.aer.expect("root error")[0].unwrap();
    assert_eq!(aer.severity, Severity::Fatal);
    assert!(!sim.irq_asserted(), "both acknowledged");
    // A port with neither service reports nothing and no error.
    let ep_irq = dev(&ctrl, &topo, Bdf::new(0, 1, 0));
    assert!(ep_irq.take_irq().unwrap().is_none());
}

#[test]
fn the_slot_irq_leaves_command_completion_to_the_command_wait() {
    let (sim, ctrl, _ids, topo) = std_world();
    let f = topo.find_bdf(Bdf::new(0, 2, 0)).unwrap();
    let mut sp = SlotPort::new(ctrl.function(f.bdf), f.pcie.unwrap(), *ctrl.timeouts()).unwrap();
    let irq = sp.irq_handle();
    sp.init();
    sim.run(sp.enable_notification(&sim, false)).unwrap();
    // A command issued without waiting completes while the interrupt
    // context runs: it acknowledges nothing the command wait needs.
    sim.run(sp.set_indicators(&sim, Some(pci::wire::hotplug::Indicator::Blink), None))
        .unwrap();
    assert!(sp.command_pending());
    sim.run(sp.disable_notification(&sim)).unwrap(); // waits out the previous command
    let mut pfd = false;
    let ev = irq.take_irq(&mut pfd).unwrap();
    assert!(!ev.command_completed);
    sim.run(sp.wait_command(&sim)).unwrap();
    assert!(
        !sim.events()
            .iter()
            .any(|l| l.contains("CommandCompleted timed out"))
    );
}
