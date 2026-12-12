//! Power up through each load type, channel start, and a loopback
//! exchange over the IPCR channels.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use mhi::config::FwLoad;
use mhi::host::State;
use mhi::image::Image;
use mhi::pm::PmState;
use mhi::regs::{BHI_IMGTXDB, CCABAP_LOWER, CRDB_LOWER, MHICTRL};
use mhi::wire::ChState;
use mhi::{Ee, MhiState, TreFlags};
use mhi_model::ModelConfig;

#[test]
fn fbc_boot_reaches_mission_mode() {
    let (sim, mut host) = world(model_config());
    let mut fw = Fw::load(&sim);
    assert_eq!(bring_up(&sim, &mut host, &mut fw), Ee::AMSS);
    assert_eq!(host.state(), State::Mission);
    assert_eq!(host.pm_state(), PmState::M0);
    assert_eq!(host.dev_state(), MhiState::M0);
    assert_eq!(host.detected().serial, ModelConfig::default().serial);
    assert_eq!(host.detected().chdb_off, 0x400);
    assert!(host.detected().m0 >= 1);
    let t = sim.trace();
    // BHI doorbell written at the BHI block, context base programmed.
    assert_eq!(count_writes(&t, 0x200 + BHI_IMGTXDB.offset), 1);
    assert_eq!(count_writes(&t, CCABAP_LOWER.offset), 1);
    assert!(count_writes(&t, MHICTRL.offset) >= 1);
    sim.with_device(|m, _| {
        assert_eq!(m.engine().ee(), Ee::AMSS);
        // Wake asserted and released around the mission-mode transition.
        assert_eq!(m.engine().wake(), 0);
        assert!(m.engine().stats().wake_writes >= 2);
    });
    // Events: a SYS_ERR-free log of waits and transitions.
    assert!(
        sim.events().iter().any(|e| e.contains("Mission")),
        "{:?}",
        sim.events()
    );
}

#[test]
fn bhi_only_boot() {
    let mc = ModelConfig {
        fbc: false,
        ..model_config()
    };
    let cfg = mhi::Config {
        fw_load: FwLoad::Bhi,
        ..config()
    };
    let (sim, mut host) = world_with(mc, cfg);
    let mut fw = Fw::load(&sim);
    host.prepare(&sim).unwrap();
    let mut img = Image::bhi(Segment::new(fw.sbl.bus_addr(), 512));
    assert_eq!(sim.run(host.power_up(&sim, &mut img)), Ok(Ee::AMSS));
    let _ = &mut fw;
}

#[test]
fn bhie_in_pbl_boot() {
    let mc = ModelConfig {
        fbc: false,
        ..model_config()
    };
    let cfg = mhi::Config {
        fw_load: FwLoad::Bhie,
        ..config()
    };
    let (sim, mut host) = world_with(mc, cfg);
    let mut fw = Fw::load(&sim);
    assert_eq!(bring_up(&sim, &mut host, &mut fw), Ee::AMSS);
}

#[test]
fn already_in_mission_mode_skips_the_load() {
    let mc = ModelConfig {
        start_ee: Ee::AMSS,
        ..model_config()
    };
    let (sim, mut host) = world(mc);
    host.prepare(&sim).unwrap();
    let r = sim.run(host.power_up(&sim, &mut Image::none()));
    assert_eq!(r, Ok(Ee::AMSS));
    assert_eq!(count_writes(&sim.trace(), 0x200 + BHI_IMGTXDB.offset), 0);
}

#[test]
fn channels_start_and_echo() {
    let (sim, mut host) = world(model_config());
    let mut fw = Fw::load(&sim);
    bring_up(&sim, &mut host, &mut fw);
    let (mut ul, mut dl, rx) = ipcr(&sim, &mut host, 4);
    assert_eq!(ul.ch_state(), ChState::ENABLED);
    assert_eq!(dl.in_flight(), 4);
    // A command doorbell per start.
    assert_eq!(count_writes(&sim.trace(), CRDB_LOWER.offset), 2);

    let mut tx = sim.alloc(64, 64);
    let msg: Vec<u8> = (0..40).collect();
    tx.write_bytes(0, &msg);
    tx.sync_for_device(0, 40);
    let slot = host
        .queue(
            &sim,
            &mut ul,
            Segment::new(tx.bus_addr(), 40),
            TreFlags::EOT,
        )
        .unwrap();
    assert_eq!(slot.0, 0);
    let done = drain(&sim, &mut host, &mut ul, &mut dl);
    assert_eq!(done, vec![(20, 0, 40), (21, 0, 40)]);
    rx[0].sync_for_cpu(0, 40);
    let mut back = vec![0u8; 40];
    rx[0].read_bytes(0, &mut back);
    assert_eq!(back, msg);
    assert_eq!(ul.in_flight(), 0);
    assert_eq!(dl.in_flight(), 3);
    sim.with_device(|m, _| assert_eq!(m.engine().firmware().seen, vec![(20, msg.clone())]));

    // Stop and reset.
    sim.run(host.stop_channel(&sim, &mut ul)).unwrap();
    assert_eq!(ul.ch_state(), ChState::STOP);
    sim.run(host.reset_channel(&sim, &mut ul)).unwrap();
    assert_eq!(ul.ch_state(), ChState::DISABLED);
    sim.run(host.start_channel(&sim, &mut ul)).unwrap();
}

#[test]
fn ring_full_and_wraparound() {
    let (sim, mut host) = world(model_config());
    let mut fw = Fw::load(&sim);
    bring_up(&sim, &mut host, &mut fw);
    let (mut ul, mut dl, _rx) = ipcr(&sim, &mut host, 7);
    assert!(dl.is_full());
    let b = sim.alloc(64, 64);
    assert!(
        host.queue(&sim, &mut dl, Segment::new(b.bus_addr(), 64), TreFlags::EOT)
            .is_err()
    );
    // Send more than a ring's worth through the uplink, one at a time.
    for i in 0..20u8 {
        let mut tx = sim.alloc(8, 8);
        tx.write_bytes(0, &[i; 8]);
        tx.sync_for_device(0, 8);
        host.queue(&sim, &mut ul, Segment::new(tx.bus_addr(), 8), TreFlags::EOT)
            .unwrap();
        let done = drain(&sim, &mut host, &mut ul, &mut dl);
        assert!(done.iter().any(|d| d.0 == 20), "{done:?}");
        // Give the downlink its buffer back.
        for d in done.iter().filter(|d| d.0 == 21) {
            let _ = d;
            let b = sim.alloc(64, 64);
            host.queue(&sim, &mut dl, Segment::new(b.bus_addr(), 64), TreFlags::EOT)
                .unwrap();
        }
    }
    assert_eq!(host.poll_data(&sim, 1), Ok(None));
    // The device may fill all but one element of each event ring.
    assert_eq!(host.event_ring(1).used(), 31);
}

#[test]
fn power_down_and_up_again() {
    let (sim, mut host) = world(model_config());
    let mut fw = Fw::load(&sim);
    bring_up(&sim, &mut host, &mut fw);
    sim.run(host.power_down(&sim, true)).unwrap();
    assert_eq!(host.state(), State::Off);
    assert_eq!(host.pm_state(), PmState::DISABLE);
    // The device stayed in mission mode; power up goes straight to READY.
    let r = sim.run(host.power_up(&sim, &mut fw.image()));
    assert_eq!(r, Ok(Ee::AMSS));
}
