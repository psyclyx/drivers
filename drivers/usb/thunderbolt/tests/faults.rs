//! Faults: lost and corrupted answers, routers that never get ready,
//! links that never train, locked adapters, unsupported router
//! operations, paths that never drain, malformed answers, a vanished NHI,
//! firmware CM mode.

mod common;

use common::*;
use hw::Kind;
use thunderbolt::ctrl::Controller;
use thunderbolt::error::{Error, Fault as DrvFault, Unsupported, Wait};
use thunderbolt::wire::Route;
use thunderbolt::wire::ctl::{CfgError, Space};
use thunderbolt_model::{Fault, ModelConfig, pci_config};

fn dock_route() -> Route {
    Route::ROOT.downstream(1).unwrap()
}

/// A world with fast bounds, the NHI reset and the channel running.
fn channel(cfg: ModelConfig) -> World {
    let pci = pci_config(&cfg);
    let config = fast_config(&cfg);
    let mut w = world_with(cfg, &config);
    w.sim.run(w.nhi.init_pci(&w.sim, &pci)).unwrap();
    w.sim.run(w.nhi.reset(&w.sim)).unwrap();
    w.ctl.start(&w.sim, &mut w.nhi).unwrap();
    w
}

fn fast_up(cfg: ModelConfig) -> World {
    let mut w = channel(cfg);
    w.sim
        .run(w.dom.start(&w.sim, &mut w.ctl, true))
        .expect("start");
    settle(&mut w);
    w
}

#[test]
fn a_lost_answer_is_retried_with_the_next_sequence_number() {
    let mut w = channel(ModelConfig::default());
    w.sim.with_device(|m, _| m.inject(Fault::DropAnswers(3)));
    let port = w.sim.run(w.ctl.upstream_port(&w.sim, Route::ROOT)).unwrap();
    assert_eq!(port, 5);
    let s = w.sim.with_device(|m, _| m.stats());
    assert_eq!((s.dropped, s.requests), (3, 4));
    // Four attempts lost: the read times out.
    w.sim.with_device(|m, _| m.inject(Fault::DropAnswers(4)));
    let e = w
        .sim
        .run(w.ctl.upstream_port(&w.sim, Route::ROOT))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::Response { .. },
                ..
            }
        ),
        "{e:?}"
    );
}

#[test]
fn a_corrupted_answer_is_dropped_and_retried() {
    let mut w = channel(ModelConfig::default());
    w.sim.with_device(|m, _| m.inject(Fault::CorruptAnswers(1)));
    let mut v = [0u32; 5];
    w.sim
        .run(w.ctl.read(&w.sim, Route::ROOT, Space::Switch, 0, 0, &mut v))
        .unwrap();
    assert_eq!(v[0] & 0xffff, 0x8086);
    assert_eq!(w.ctl.dropped(), 1);
}

#[test]
fn errors_from_routers_name_their_code() {
    let mut w = channel(ModelConfig::default());
    let mut v = [0u32; 1];
    // Adapter 0 has no adapter configuration space; adapter 30 does not exist.
    let e = w
        .sim
        .run(w.ctl.read(&w.sim, Route::ROOT, Space::Port, 0, 0, &mut v))
        .unwrap_err();
    assert!(thunderbolt::error::is_no_config_space(&e), "{e:?}");
    let e = w
        .sim
        .run(w.ctl.read(&w.sim, Route::ROOT, Space::Port, 30, 0, &mut v))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Device(DrvFault::Config {
                error: CfgError::NoSuchPort,
                ..
            })
        ),
        "{e:?}"
    );
    // Behind a locked adapter.
    let e = w
        .sim
        .run(w.ctl.upstream_port(&w.sim, dock_route()))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Device(DrvFault::Config {
                error: CfgError::Lock,
                port: 1,
                ..
            })
        ),
        "{e:?}"
    );
    // Behind an empty one.
    let e = w
        .sim
        .run(
            w.ctl
                .upstream_port(&w.sim, Route::ROOT.downstream(3).unwrap()),
        )
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Device(DrvFault::Config {
                error: CfgError::PortNotConnected,
                ..
            })
        ),
        "{e:?}"
    );
    // Lengths the packet cannot carry.
    let mut big = [0u32; 61];
    assert!(
        w.sim
            .run(
                w.ctl
                    .read(&w.sim, Route::ROOT, Space::Switch, 0, 0, &mut big)
            )
            .is_err()
    );
}

#[test]
fn malformed_answers_fail_start() {
    let mut w = channel(ModelConfig::default());
    w.sim.with_device(|m, _| m.inject(Fault::Malformed));
    let e = w
        .sim
        .run(w.dom.start(&w.sim, &mut w.ctl, true))
        .unwrap_err();
    assert!(
        matches!(e, Error::Device(DrvFault::Malformed { .. })),
        "{e:?}"
    );
}

#[test]
fn unsupported_buffer_allocation_falls_back_to_defaults() {
    let mut w = channel(ModelConfig::default());
    w.sim
        .with_device(|m, _| m.inject(Fault::RouterOpUnsupported));
    w.sim.run(w.dom.start(&w.sim, &mut w.ctl, true)).unwrap();
    settle(&mut w);
    let dock = w.dom.find(dock_route()).expect("dock still enumerated");
    assert!(!w.dom.topology().get(dock).unwrap().credits.allocation);
    w.sim
        .run(w.dom.authorize(&w.sim, &mut w.ctl, dock))
        .unwrap();
    // Legacy credits: 16 on a single lane.
    let h = w.sim.with_device(|m, _| m.hop(dock_route(), 1, 9)).unwrap();
    assert_eq!(h.initial_credits, 16);
    assert!(w.sim.events().iter().any(|e| e.contains("Credits")));
}

#[test]
fn a_router_that_never_gets_ready_is_skipped() {
    let mut w = channel(ModelConfig::default());
    w.sim.with_device(|m, _| m.inject(Fault::NeverReady));
    w.sim.run(w.dom.start(&w.sim, &mut w.ctl, true)).unwrap();
    let c = settle(&mut w);
    assert_eq!(c.added, 0);
    assert_eq!(w.dom.find(dock_route()), None);
    assert!(
        w.sim.events().iter().any(|e| e.contains("RouterReady")),
        "{:?}",
        w.sim.events()
    );
}

#[test]
fn a_link_that_never_trains_is_ignored() {
    let mut w = channel(ModelConfig::default());
    w.sim.with_device(|m, _| m.inject(Fault::LinkNeverUp));
    w.sim.run(w.dom.start(&w.sim, &mut w.ctl, true)).unwrap();
    let c = settle(&mut w);
    assert_eq!(c.added, 0);
    assert!(w.sim.events().iter().any(|e| e.contains("PortUp")));
}

#[test]
fn a_stuck_lock_is_an_enumeration_failure_not_an_error() {
    let mut w = channel(ModelConfig::default());
    w.sim.with_device(|m, _| m.inject(Fault::StuckLock));
    w.sim.run(w.dom.start(&w.sim, &mut w.ctl, true)).unwrap();
    let c = settle(&mut w);
    assert_eq!(c.added, 0);
    assert!(w.sim.events().iter().any(|e| e.contains("Enumerate")));
}

#[test]
fn a_path_that_never_drains_fails_the_tunnel() {
    let mut w = fast_up(ModelConfig::default());
    let dock = w.dom.find(dock_route()).unwrap();
    // Leave a stale enabled entry where the PCIe path goes, so activation
    // must drain it first.
    w.sim.with_device(|m, _| m.inject(Fault::HopsNeverDrain));
    let stale = thunderbolt::wire::config::Hop {
        enable: true,
        ..Default::default()
    }
    .encode();
    w.sim
        .run(w.ctl.write(&w.sim, Route::ROOT, Space::Hops, 6, 16, &stale))
        .unwrap();
    let e = w
        .sim
        .run(w.dom.authorize(&w.sim, &mut w.ctl, dock))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::HopDrain { .. },
                ..
            }
        ),
        "{e:?}"
    );
    assert!(
        w.dom
            .tunnels()
            .all(|t| t.kind != thunderbolt::tunnel::Kind::Pcie)
    );
    // The HopIDs went back.
    let lane = w
        .dom
        .topology()
        .port(thunderbolt::topology::PortRef::new(
            w.dom.root().unwrap(),
            6,
        ))
        .unwrap();
    assert!(!lane.hopid_used(true, 8));
}

#[test]
fn a_vanished_nhi_is_gone_everywhere() {
    let mut w = fast_up(ModelConfig::default());
    let dock = w.dom.find(dock_route()).unwrap();
    w.sim.with_device(|m, _| m.vanish());
    let e = w
        .sim
        .run(w.dom.authorize(&w.sim, &mut w.ctl, dock))
        .unwrap_err();
    assert_eq!(e.kind(), Kind::Gone, "{e:?}");
    assert_eq!(w.dom.state(), thunderbolt::cm::State::Failed);
    assert!(!w.nhi.is_present());
    assert_eq!(w.sim.run(w.nhi.reset(&w.sim)).unwrap_err(), Error::Gone);
    assert!(w.nhi.irq_handle().take_irq().gone);
    assert!(matches!(
        Controller::new(w.sim.mmio(), w.config),
        Err(Error::Gone)
    ));
}

#[test]
fn firmware_cm_mode_is_refused() {
    let cfg = ModelConfig {
        fw_mode: 3,
        ..ModelConfig::default()
    };
    let w = world(cfg);
    assert_eq!(
        w.nhi.require_software_cm().unwrap_err(),
        Error::Unsupported(Unsupported::FirmwareCm)
    );
    let w = world(ModelConfig::default());
    w.nhi.require_software_cm().unwrap();
}

#[test]
fn mailbox_commands_complete() {
    let mut w = world(ModelConfig::default());
    w.sim
        .run(
            w.nhi
                .mailbox(&w.sim, thunderbolt::ctrl::mailbox_cmd::DRV_UNLOADS, 0),
        )
        .unwrap();
}
