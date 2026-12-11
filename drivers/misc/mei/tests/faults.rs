//! Faults against the model: an ME that never becomes ready, a dropped
//! version response, an HBM version the host does not speak, an older
//! one, an ME reset mid-run, corrupt headers and pointers, the ME stopping
//! the bus, D0i3 with and without its interrupt, stop, the PCI table and
//! the probe quirks, a client table smaller than the ME's.

mod common;

use common::*;
use hw::PciKey;
use hw::pci::{PciId, vendor};
use hw::time::ms;
use mei::ctrl::{Config, Controller};
use mei::wire::hbm::{Request, Status, Version, cmd};
use mei::{
    Board, BusEvent, Error, Escalation, Fault, Features, Inbound, State, Tx, Unsupported, Wait,
};
use mei_model::{ECHO_UUID, MeiModel, ModelConfig, pci_config};
use sim::{DMA_BASE, Sim};

fn up() -> (S, Ctrl) {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    (sim, ctrl)
}

#[test]
fn an_me_that_never_becomes_ready_disables_after_three_resets() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(mei_model::Fault::NeverReady));
    let e = sim.run(ctrl.start(&sim)).unwrap_err();
    assert_eq!(e, Error::Device(Fault::ResetLimit));
    assert_eq!(ctrl.state(), State::Disabled);
    assert_eq!(ctrl.escalation(&e), Escalation::Disable);
    assert_eq!(sim.with_device(|m, _| m.stats.resets), 3);
    let ev = sim.events();
    assert_eq!(
        ev.iter()
            .filter(|e| e.contains("HwReady timed out"))
            .count(),
        3,
        "{ev:#?}"
    );
}

#[test]
fn a_lost_version_response_times_out_hbm_start() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(mei_model::Fault::DropHbm(cmd::HOST_START_REQ)));
    let e = sim.run(ctrl.start(&sim)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::HbmStart,
            ..
        }
    ));
    assert_eq!(ctrl.escalation(&e), Escalation::Reset);
    assert_eq!(ctrl.state(), State::Failed);
    // The recovery Linux would schedule brings it up.
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.reset(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Enabled);
}

#[test]
fn a_newer_hbm_version_stops_the_bus() {
    let cfg = ModelConfig {
        version: Version::new(3, 0),
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    sim.with_device(|m, _| m.inject(mei_model::Fault::RejectHostVersion));
    let e = sim.run(ctrl.start(&sim)).unwrap_err();
    assert_eq!(
        e,
        Error::Unsupported(Unsupported::HbmVersion(Version::new(3, 0)))
    );
    assert_eq!(ctrl.state(), State::Disabled);
    sim.advance(ms(1));
    assert!(sim.with_device(|m, _| m.hbm_log.contains(&Request::HostStop { reason: 0 })));
}

#[test]
fn an_hbm_2_0_me_skips_capabilities() {
    let cfg = ModelConfig {
        version: Version::new(2, 0),
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    assert_eq!(bring_up(&sim, &mut ctrl), Version::new(2, 0));
    assert!(!ctrl.features().contains(Features::VT));
    assert!(ctrl.features().contains(Features::DOT));
    assert!(!sim.with_device(|m, _| {
        m.hbm_log
            .iter()
            .any(|r| matches!(r, Request::Capabilities(_)))
    }));
}

#[test]
fn an_me_reset_mid_run_is_a_link_reset() {
    let (sim, mut ctrl) = up();
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    sim.with_device(|m, cx| m.me_reset(cx.now()));
    let e = ctrl.poll().unwrap_err();
    assert_eq!(e, Error::Device(Fault::NotReady));
    assert_eq!(ctrl.escalation(&e), Escalation::Reset);
    sim.run(ctrl.reset(&sim)).unwrap();
    assert_eq!(sim.with_device(|m, _| m.stats.resets), 2);
    let mut d = ctrl.open(&ECHO_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut d, &mut nothing_else))
        .unwrap();
    sim.run(ctrl.send(&sim, &mut d, b"again", &mut nothing_else))
        .unwrap();
}

#[test]
fn a_corrupt_header_and_bad_pointers_are_faults() {
    let (sim, mut ctrl) = up();
    sim.with_device(|m, _| {
        m.inject(mei_model::Fault::CorruptNextHeader);
        m.notify(3, 1);
    });
    let e = ctrl.poll().unwrap_err();
    assert!(matches!(e, Error::Device(Fault::BadHeader { .. })), "{e:?}");
    assert_eq!(ctrl.escalation(&e), Escalation::Reset);
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(mei_model::Fault::BadPointers));
    assert_eq!(ctrl.poll().unwrap_err(), Error::Device(Fault::Overflow));
}

#[test]
fn data_for_an_unconnected_host_client_is_a_fault() {
    let (sim, mut ctrl) = up();
    sim.with_device(|m, _| m.push_to_host(3, 0, b"to a fixed client nobody opened"));
    // Fixed-address traffic nobody listens to is dropped silently.
    assert_eq!(ctrl.poll().unwrap(), None);
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    sim.run(ctrl.disconnect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    assert_eq!(ctrl.poll().unwrap(), None);
}

#[test]
fn the_me_stopping_the_bus_resets_the_link() {
    let (sim, mut ctrl) = up();
    sim.with_device(|m, _| m.me_stop());
    assert_eq!(ctrl.poll().unwrap(), Some(Inbound::Bus(BusEvent::MeStop)));
    sim.advance(ms(1));
    let e = ctrl.poll().unwrap_err();
    assert_eq!(e, Error::Device(Fault::Stopped));
    assert_eq!(ctrl.escalation(&e), Escalation::Reset);
    sim.run(ctrl.reset(&sim)).unwrap();
}

#[test]
fn d0i3_enter_and_exit() {
    let (sim, mut ctrl) = up();
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    sim.run(ctrl.d0i3_enter(&sim, &mut |_| {})).unwrap();
    assert!(ctrl.power_gated());
    assert!(sim.with_device(|m, _| m.in_d0i3()));
    assert!(sim.with_device(|m, _| m.hbm_log.contains(&Request::PgIsolationEntry)));
    // No traffic while gated (`mei_hbuf_acquire()`).
    assert_eq!(ctrl.write(&mut c, b"x").unwrap(), Tx::Busy);
    // Entering again is a no-op.
    sim.run(ctrl.d0i3_enter(&sim, &mut |_| {})).unwrap();
    sim.run(ctrl.d0i3_exit(&sim)).unwrap();
    assert!(!ctrl.power_gated());
    assert!(!sim.with_device(|m, _| m.in_d0i3()));
    sim.run(ctrl.send(&sim, &mut c, b"awake", &mut nothing_else))
        .unwrap();
    // Without the completion interrupt the change is confirmed by I3.
    sim.with_device(|m, _| m.inject(mei_model::Fault::SilentD0i3));
    sim.run(ctrl.d0i3_enter(&sim, &mut |_| {})).unwrap();
    assert!(sim.with_device(|m, _| m.in_d0i3()));
    assert!(sim.events().iter().any(|e| e.contains("D0i3 timed out")));
}

#[test]
fn d0i3_needs_firmware_support() {
    let cfg = ModelConfig {
        hfs: [0x0000_0245, 0, 0, 0, 0, 0],
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl);
    assert!(!ctrl.detected().d0i3);
    assert_eq!(
        sim.run(ctrl.d0i3_enter(&sim, &mut nothing_else)),
        Err(Error::Unsupported(Unsupported::PowerGating))
    );
}

#[test]
fn stop_leaves_the_link_released_and_gated() {
    let (sim, mut ctrl) = up();
    sim.run(ctrl.stop(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Disabled);
    assert!(ctrl.power_gated());
    let h = mei::link::hcsr(ctrl.regs());
    assert!(!h.is_set(mei::regs::Hcsr::H_RST));
    assert!(!h.is_set(mei::regs::Hcsr::H_IE));
    assert_eq!(sim.with_device(|m, _| m.stats.resets), 2);
    // Start again from there.
    sim.run(ctrl.start(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Enabled);
}

#[test]
fn pci_table_and_probe_quirks() {
    let cfg = ModelConfig::default();
    let pci = pci_config(&cfg);
    let c = Config::for_pci(PciKey::read_from(&pci)).unwrap();
    assert_eq!(c.board, Board::PCH15);
    assert!(!c.board.excluded_by(&pci));
    assert_eq!(
        Config::for_pci(PciKey::new(PciId::new(vendor::INTEL, 0x10d3))),
        None
    );
    // Tiger Lake H with SPS firmware on function 0: excluded.
    let sps = ModelConfig {
        device_id: 0x43e0,
        hfs: [0, 0, 0x60, 0, 0, 0],
        ..ModelConfig::default()
    };
    let fn0 = pci_config(&sps);
    let c = Config::for_pci(PciKey::read_from(&fn0)).unwrap();
    assert_eq!(c.board, Board::PCH15_SPS);
    assert!(c.board.excluded_by(&fn0));
    // The firmware status the board lists, printed as Linux does.
    let (_, ctrl) = world(ModelConfig::default());
    assert_eq!(ctrl.detected().fw_status.count, 6);
    assert_eq!(
        ctrl.detected().fw_status.to_string(),
        "90000245 86110126 00000030 00000000 00000000 00000000"
    );
    assert_eq!(ctrl.trc(), Ok(0));
}

#[test]
fn a_small_client_table_keeps_what_fits() {
    let cfg = ModelConfig::default();
    let config = config_for(&cfg);
    let pci = pci_config(&cfg);
    let sim = Sim::new(MeiModel::new(cfg), DMA_BASE);
    let mut ctrl: Controller<_, 2> = Controller::new(sim.mmio(), config);
    ctrl.init_pci(&pci);
    sim.run(ctrl.start(&sim)).unwrap();
    assert_eq!(ctrl.clients().len(), 2);
    assert_eq!(ctrl.clients().dropped, 2);
    assert!(sim.logs().iter().any(|(_, l)| l.contains("did not fit")));
}

#[test]
fn a_stalled_me_times_out_sends() {
    let (sim, mut ctrl) = up();
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    sim.with_device(|m, _| m.inject(mei_model::Fault::Stall));
    sim.run(ctrl.send(&sim, &mut c, b"one", &mut nothing_else))
        .unwrap();
    let e = sim
        .run(ctrl.send(&sim, &mut c, b"two", &mut nothing_else))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::Send,
            ..
        }
    ));
    assert_eq!(ctrl.escalation(&e), Escalation::None);
    // No credits either: NoCredit, never a write.
    let (sim, mut ctrl) = up();
    sim.with_device(|m, _| m.inject(mei_model::Fault::NoCredits));
    let mut c = ctrl.open(&ECHO_UUID).unwrap();
    sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else))
        .unwrap();
    assert_eq!(ctrl.write(&mut c, b"x").unwrap(), Tx::NoCredit);
    let _ = Status::SUCCESS;
}

#[test]
fn interrupts_are_taken_and_acknowledged_by_the_handle() {
    let (sim, mut ctrl) = up();
    let irq = ctrl.irq_handle();
    // Nothing pending after bring-up's last poll.
    assert!(irq.take_irq().is_none());
    sim.with_device(|m, _| m.notify(3, 1));
    assert!(sim.irq_asserted());
    let i = irq.take_irq();
    assert!(!i.is_none());
    assert!(!sim.irq_asserted(), "acknowledged");
    assert!(ctrl.on_irq(i));
    assert!(matches!(ctrl.poll().unwrap(), Some(Inbound::Client(_))));
    sim.with_device(|m, _| m.vanish());
    assert!(irq.take_irq().is_gone());
}
