//! `probe`'s auditors over the xHCI bring-up and data path: BIOS handoff,
//! halt, reset, program, run, port reset, slot enablement, addressing,
//! configuration and bulk loopback across ring wraps. Every register write
//! that follows a CPU write to DMA memory (a TRB, a context, the DCBAA,
//! the ERST) is fenced, and every byte of that memory the driver hands to
//! the controller or reads back is synced. (`tests/hcd.rs` runs the same
//! audit after each USB-core scenario.)

#![allow(clippy::std_instead_of_core, clippy::missing_panics_doc)]

mod common;

use std::time::Duration;

use common::{Harness, pattern};
use xhci::ctrl::Timeouts;
use xhci::quirks::Quirks;
use xhci::wire::Command;
use xhci_model::audit::assert_audit_clean;
use xhci_model::{DeviceSpeed, ModelConfig};

fn scenario(quirks: Quirks, segments: usize, per_segment: u32, speed: DeviceSpeed, port: u8) {
    let mut h = Harness::new(ModelConfig::default(), quirks, segments, per_segment);
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    h.attach(port, speed);
    sim.run(h.wait_port_event(port)).unwrap();
    let dev = sim.run(h.enumerate_checked(port)).unwrap();
    for (i, len) in [0usize, 1, 512, 4096, 65537, 70000].into_iter().enumerate() {
        sim.run(h.loopback(&dev, &pattern(len, i as u32), i % 2 == 1))
            .unwrap();
    }
    assert_audit_clean(&sim, h.ctrl.capabilities());
}

#[test]
fn bring_up_enumeration_and_bulk_are_fenced_and_synced() {
    scenario(Quirks::NONE, 1, 256, DeviceSpeed::High, 1);
}

#[test]
fn small_rings_across_links_and_wraps_are_fenced_and_synced() {
    // 4-TRB segments: TDs cross Link TRBs, the rings wrap and toggle cycle.
    scenario(Quirks::NONE, 3, 4, DeviceSpeed::Super, 3);
}

#[test]
fn link_trb_quirk_rings_are_fenced_and_synced() {
    // Chained Link TRBs (AMD 0.96) change which TRBs the driver rewrites
    // when it hands a TD over.
    scenario(Quirks::LINK_TRB_QUIRK, 2, 8, DeviceSpeed::Full, 2);
}

/// The command channel's escalation: a command times out, the ring is
/// aborted (CRCR.CA), the stuck TRB becomes a No Op and the next command
/// restarts the ring. Bounds shortened so the trace stays small.
#[test]
fn command_abort_and_restart_are_fenced_and_synced() {
    let ms = Duration::from_millis;
    let timeouts = Timeouts {
        command: hw::Bound::new(ms(20), Duration::from_micros(100)),
        abort_event: hw::Bound::new(ms(5), Duration::from_micros(100)),
        ..common::fast()
    };
    let mut h = Harness::with_timeouts(ModelConfig::default(), Quirks::NONE, 1, 32, &timeouts);
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    h.attach(1, DeviceSpeed::High);
    sim.run(h.wait_port_event(1)).unwrap();
    let dev = sim.run(h.enumerate_checked(1)).unwrap();
    h.sim
        .with_device(|m, _| m.inject(xhci_model::Fault::StallCommandRing));
    let e = sim.run(h.command(Command::NoOp));
    assert_eq!(e, Err(xhci::Error::Device(xhci::Fault::CommandAborted)));
    assert!(sim.run(h.command(Command::NoOp)).is_ok());
    sim.run(h.loopback(&dev, &pattern(64, 2), false)).unwrap();
    assert_audit_clean(&sim, h.ctrl.capabilities());
}
