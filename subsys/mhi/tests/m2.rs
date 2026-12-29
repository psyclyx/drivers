//! M2, the device's low-power state: which doorbells the host may write
//! while the device sleeps (`db_access`), and the wake that ends it.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use mhi::pm::PmState;
use mhi::{ControllerConfig, CtrlEvent, MhiState, TreFlags};
use mhi_model::Fault;

/// cnss2's Peach and later: `.m2_no_db = true`.
const NO_DB: ControllerConfig = ControllerConfig {
    m2_no_db: true,
    ..CONTROLLER
};

fn cfg(no_db: bool) -> mhi::Config {
    mhi::Config {
        controller: if no_db { &NO_DB } else { &CONTROLLER },
        ..config()
    }
}

/// Every control event until the ring is empty.
fn settle(sim: &S, host: &mut H) -> Vec<CtrlEvent> {
    sim.advance(hw::time::ms(1));
    let mut out = Vec::new();
    while let Some(e) = host.poll_ctrl(sim).unwrap() {
        out.push(e);
    }
    out
}

fn message(sim: &S, fill: u8) -> Dma {
    let mut b = sim.alloc(64, 64);
    b.write_bytes(0, &[fill; 40]);
    b.sync_for_device(0, 40);
    b
}

#[test]
fn a_sleeping_device_gets_only_the_wake_doorbell() {
    let (sim, mut host) = world_with(model_config(), cfg(true));
    let mut fw = Fw::load(&sim);
    bring_up(&sim, &mut host, &mut fw);
    let (mut ul, mut dl, _rx) = ipcr(&sim, &mut host, 4);
    drain(&sim, &mut host, &mut ul, &mut dl);
    settle(&sim, &mut host);
    sim.with_device(|m, cx| m.inject(cx, Fault::Idle));
    assert_eq!(settle(&sim, &mut host), [CtrlEvent::State(MhiState::M1)]);
    assert_eq!(host.pm_state(), PmState::M2);

    // Two messages: both held back, one wake.
    let (a, b) = (message(&sim, 1), message(&sim, 2));
    let wakes = sim.with_device(|m, _| m.engine().stats().wake_writes);
    for x in [&a, &b] {
        host.queue(&sim, &mut ul, Segment::new(x.bus_addr(), 40), TreFlags::EOT)
            .unwrap();
    }
    sim.with_device(|m, _| {
        assert_eq!(m.engine().stats().m2_doorbells, 0);
        assert_eq!(m.engine().stats().wake_writes, wakes + 1);
        assert_eq!(m.engine().wake(), 1);
    });

    // The device wakes: the M0 transition rings the channel and lets go.
    assert_eq!(settle(&sim, &mut host), [CtrlEvent::State(MhiState::M0)]);
    assert_eq!(host.pm_state(), PmState::M0);
    let done = drain(&sim, &mut host, &mut ul, &mut dl);
    assert_eq!(done.iter().filter(|d| d.0 == ul.num()).count(), 2);
    assert_eq!(done.iter().filter(|d| d.0 == dl.num()).count(), 2);
    sim.with_device(|m, _| {
        assert_eq!(m.engine().wake(), 0);
        assert_eq!(m.engine().stats().m2_doorbells, 0);
    });
}

#[test]
fn a_command_in_m2_wakes_the_device_first() {
    let (sim, mut host) = world_with(model_config(), cfg(true));
    let mut fw = Fw::load(&sim);
    bring_up(&sim, &mut host, &mut fw);
    settle(&sim, &mut host);
    sim.with_device(|m, cx| m.inject(cx, Fault::Idle));
    settle(&sim, &mut host);
    assert_eq!(host.pm_state(), PmState::M2);
    let (ul, dl, _rx) = ipcr(&sim, &mut host, 1);
    assert_eq!((ul.in_flight(), dl.in_flight()), (0, 1));
    assert_eq!(host.pm_state(), PmState::M0);
}

#[test]
fn a_channel_reset_drops_its_held_doorbell() {
    let (sim, mut host) = world_with(model_config(), cfg(true));
    let mut fw = Fw::load(&sim);
    bring_up(&sim, &mut host, &mut fw);
    let (mut ul, _dl, _rx) = ipcr(&sim, &mut host, 0);
    sim.with_device(|m, cx| m.inject(cx, Fault::Idle));
    settle(&sim, &mut host);
    let a = message(&sim, 1);
    host.queue(&sim, &mut ul, Segment::new(a.bus_addr(), 40), TreFlags::EOT)
        .unwrap();
    let db = 0x400 + 8 * ul.num() as usize;
    // The reset command waits for M0, so the held doorbell goes first; a
    // second M0 must not repeat it.
    sim.run(host.reset_channel(&sim, &mut ul)).unwrap();
    let rung = count_writes(&sim.trace(), db);
    assert_eq!(rung, 1);
    sim.with_device(|m, cx| m.inject(cx, Fault::Idle));
    settle(&sim, &mut host);
    host.wake_get(&sim, true);
    settle(&sim, &mut host);
    assert_eq!(host.pm_state(), PmState::M0);
    assert_eq!(count_writes(&sim.trace(), db), rung);
}

/// Linux's default: M2 doorbells are allowed and no wake is toggled.
#[test]
fn other_controllers_ring_in_m2() {
    let (sim, mut host) = world_with(model_config(), cfg(false));
    let mut fw = Fw::load(&sim);
    bring_up(&sim, &mut host, &mut fw);
    let (mut ul, _dl, _rx) = ipcr(&sim, &mut host, 1);
    sim.with_device(|m, cx| m.inject(cx, Fault::Idle));
    settle(&sim, &mut host);
    let wakes = sim.with_device(|m, _| m.engine().stats().wake_writes);
    let a = message(&sim, 1);
    host.queue(&sim, &mut ul, Segment::new(a.bus_addr(), 40), TreFlags::EOT)
        .unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.engine().stats().m2_doorbells, 1);
        assert_eq!(m.engine().stats().wake_writes, wakes);
    });
}
