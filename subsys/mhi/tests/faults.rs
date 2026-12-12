//! Device faults and the escalation each leads to: BHI/BHIe errors, a
//! device that never becomes ready or never leaves reset, failed and
//! lost commands, SYS_ERR in mission mode (recovered, or dumped through
//! RDDM), a corrupt event pointer, and a bad EE at power on.

mod common;

use common::*;
use hw::{DmaBuffer, Kind, Segment};
use mhi::host::State;
use mhi::pm::PmState;
use mhi::{Ee, Error, Escalation, Fault as HostFault, TreFlags, Wait};
use mhi_model::{Fault, ModelConfig};

fn up() -> (S, H, Fw) {
    let (sim, mut host) = world(model_config());
    let mut fw = Fw::load(&sim);
    bring_up(&sim, &mut host, &mut fw);
    (sim, host, fw)
}

#[test]
fn bhi_error_is_reported_with_its_registers() {
    let (sim, mut host) = world(model_config());
    let mut fw = Fw::load(&sim);
    sim.with_device(|m, cx| m.inject(cx, Fault::BhiError(0x42)));
    host.prepare(&sim).unwrap();
    let e = sim.run(host.power_up(&sim, &mut fw.image())).unwrap_err();
    assert_eq!(e, Error::Device(HostFault::BhiError { code: 0x42 }));
    assert_eq!(host.bhi_error().unwrap().code, 0x42);
    assert_eq!(host.escalation(&e), Escalation::PowerCycle);
    assert_eq!(host.state(), State::Failed);
    assert_eq!(host.pm_state(), PmState::FW_DL_ERR);
}

#[test]
fn wrong_sbl_bytes_fail_the_transfer() {
    let mc = ModelConfig {
        sbl: Some(vec![0; 512]),
        ..model_config()
    };
    let (sim, mut host) = world(mc);
    let mut fw = Fw::load(&sim);
    host.prepare(&sim).unwrap();
    let e = sim.run(host.power_up(&sim, &mut fw.image())).unwrap_err();
    assert!(
        matches!(e, Error::Device(HostFault::BhiError { .. })),
        "{e:?}"
    );
}

#[test]
fn bhie_error_during_sbl() {
    let (sim, mut host) = world(model_config());
    let mut fw = Fw::load(&sim);
    sim.with_device(|m, cx| m.inject(cx, Fault::BhieError));
    host.prepare(&sim).unwrap();
    let e = sim.run(host.power_up(&sim, &mut fw.image())).unwrap_err();
    assert!(
        matches!(e, Error::Device(HostFault::BhieError { status: 3 })),
        "{e:?}"
    );
    assert_eq!(host.escalation(&e), Escalation::PowerCycle);
}

#[test]
fn never_ready_times_out() {
    let (sim, mut host) = world(model_config());
    let mut fw = Fw::load(&sim);
    sim.with_device(|m, cx| m.inject(cx, Fault::NeverReady));
    host.prepare(&sim).unwrap();
    let e = sim.run(host.power_up(&sim, &mut fw.image())).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::Ready,
                ..
            }
        ),
        "{e:?}"
    );
    assert_eq!(e.kind(), Kind::Timeout);
    assert_eq!(host.escalation(&e), Escalation::PowerCycle);
    assert!(sim.events().iter().any(|l| l.contains("Ready")));
}

#[test]
fn missing_image_is_refused() {
    let (sim, mut host) = world(model_config());
    host.prepare(&sim).unwrap();
    let e = sim
        .run(host.power_up(&sim, &mut mhi::Image::none()))
        .unwrap_err();
    assert_eq!(e, Error::Invalid(mhi::Invalid::NoImage));
}

#[test]
fn bad_ee_at_power_on() {
    let mc = ModelConfig {
        start_ee: Ee::SBL,
        ..model_config()
    };
    let (sim, mut host) = world(mc);
    let mut fw = Fw::load(&sim);
    host.prepare(&sim).unwrap();
    let e = sim.run(host.power_up(&sim, &mut fw.image())).unwrap_err();
    assert_eq!(e, Error::Device(HostFault::BadEe(Ee::SBL)));
}

#[test]
fn power_up_needs_prepare() {
    let (sim, mut host) = world(model_config());
    let mut fw = Fw::load(&sim);
    let e = sim.run(host.power_up(&sim, &mut fw.image())).unwrap_err();
    assert_eq!(e, Error::Invalid(mhi::Invalid::NotPrepared));
}

#[test]
fn failed_and_lost_commands() {
    let (sim, mut host, _fw) = up();
    sim.with_device(|m, cx| m.inject(cx, Fault::CmdFail(20)));
    let mut ul = channel(&sim, 0);
    let e = sim.run(host.start_channel(&sim, &mut ul)).unwrap_err();
    assert_eq!(
        e,
        Error::Device(HostFault::CmdFailed {
            chan: 20,
            code: 0x10
        })
    );
    assert_eq!(host.escalation(&e), Escalation::None);
    assert_eq!(ul.ch_state(), mhi::wire::ChState::DISABLED);
    // The wake vote is released on the error path.
    assert_eq!(host.wake().count(), 0);

    sim.with_device(|m, cx| m.inject(cx, Fault::DropCmds));
    let mut dl = channel(&sim, 1);
    let e = sim.run(host.start_channel(&sim, &mut dl)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::CmdCompletion,
                ..
            }
        ),
        "{e:?}"
    );
}

#[test]
fn channel_used_outside_its_ee_is_refused() {
    let (sim, mut host) = world(model_config());
    let mut ul = channel(&sim, 0);
    let e = sim.run(host.start_channel(&sim, &mut ul)).unwrap_err();
    assert!(
        matches!(e, Error::Invalid(mhi::Invalid::ChannelEe { chan: 20, .. })),
        "{e:?}"
    );
}

#[test]
fn syserr_in_mission_mode_recovers() {
    let mc = ModelConfig {
        rddm: false,
        ..model_config()
    };
    let cfg = mhi::Config {
        rddm: false,
        ..config()
    };
    let (sim, mut host) = world_with(mc, cfg);
    let mut fw = Fw::load(&sim);
    bring_up(&sim, &mut host, &mut fw);
    let (mut ul, _dl, _rx) = ipcr(&sim, &mut host, 2);
    let irq = host.irq_handle().unwrap();
    sim.with_device(|m, cx| m.inject(cx, Fault::SysErr));
    assert!(sim.asserted_vectors().contains(&0));
    let i = irq.take_irq();
    assert!(i.syserr());
    assert_eq!(host.on_irq(i), Escalation::Recover);
    assert_eq!(host.pm_state(), PmState::SYS_ERR_DETECT);
    // A second look changes nothing.
    assert_eq!(host.on_irq(irq.take_irq()), Escalation::None);
    // Data stops.
    let b = sim.alloc(8, 8);
    assert!(
        host.queue(&sim, &mut ul, Segment::new(b.bus_addr(), 8), TreFlags::EOT)
            .is_err()
    );

    let ee = sim.run(host.recover(&sim, &mut fw.image())).unwrap();
    assert_eq!(ee, Ee::AMSS);
    assert_eq!(host.state(), State::Mission);
    sim.with_device(|m, _| assert_eq!(m.engine().stats().resets, 1));
    // Channels from before are stale; starting them again works.
    let e = host
        .queue(&sim, &mut ul, Segment::new(b.bus_addr(), 8), TreFlags::EOT)
        .unwrap_err();
    assert!(
        matches!(e, Error::Invalid(mhi::Invalid::Stale { chan: 20 })),
        "{e:?}"
    );
    sim.run(host.start_channel(&sim, &mut ul)).unwrap();
}

#[test]
fn syserr_seen_by_a_wait() {
    let mc = ModelConfig {
        rddm: false,
        ..model_config()
    };
    let cfg = mhi::Config {
        rddm: false,
        ..config()
    };
    let (sim, mut host) = world_with(mc, cfg);
    let mut fw = Fw::load(&sim);
    bring_up(&sim, &mut host, &mut fw);
    sim.with_device(|m, cx| m.inject(cx, Fault::SysErr));
    let mut ul = channel(&sim, 0);
    let e = sim.run(host.start_channel(&sim, &mut ul)).unwrap_err();
    assert_eq!(e, Error::Device(HostFault::SysErr));
    assert_eq!(host.escalation(&e), Escalation::Recover);
}

#[test]
fn syserr_into_rddm_and_dump() {
    let (sim, mut host, _fw) = up();
    let dump: Vec<_> = (0..2).map(|_| sim.alloc(128, 64)).collect();
    let segs: Vec<_> = dump
        .iter()
        .map(|d| Segment::new(d.bus_addr(), 128))
        .collect();
    let mut vec = sim.alloc(32, 64);
    host.rddm_prepare(&sim, &segs, &mut vec).unwrap();
    let irq = host.irq_handle().unwrap();
    sim.with_device(|m, cx| m.inject(cx, Fault::SysErr));
    let i = irq.take_irq();
    assert_eq!(i.ee, Ee::RDDM);
    assert_eq!(host.on_irq(i), Escalation::Rddm);
    let st = sim.run(host.rddm_download(&sim)).unwrap();
    assert!(st.seq > 0);
    dump[1].sync_for_cpu(0, 128);
    assert_eq!(dump[1].read_u8(127), 0xd5);
    // Then a power cycle.
    sim.run(host.power_down(&sim, false)).unwrap();
    host.soc_reset(&sim).unwrap();
    host.prepare(&sim).unwrap();
    let mut fw = Fw::load(&sim);
    assert_eq!(sim.run(host.power_up(&sim, &mut fw.image())), Ok(Ee::AMSS));
}

#[test]
fn force_rddm() {
    let (sim, mut host, _fw) = up();
    sim.run(host.force_rddm(&sim)).unwrap();
    assert_eq!(host.ee(), Ee::RDDM);
}

#[test]
fn bad_event_pointer() {
    let (sim, mut host, _fw) = up();
    let (mut ul, mut dl, _rx) = ipcr(&sim, &mut host, 2);
    sim.with_device(|m, cx| m.inject(cx, Fault::BadEventPtr));
    let b = sim.alloc(8, 8);
    host.queue(&sim, &mut ul, Segment::new(b.bus_addr(), 8), TreFlags::EOT)
        .unwrap();
    sim.advance(hw::time::ms(1));
    let t = host.poll_data(&sim, 1).unwrap().unwrap();
    let e = host.complete(&sim, &mut ul, &t, |_| {}).unwrap_err();
    assert!(
        matches!(e, Error::Device(HostFault::BadRingPtr { .. })),
        "{e:?}"
    );
    let _ = &mut dl;
}

#[test]
fn stuck_reset_on_power_down_is_ignored() {
    let (sim, mut host, _fw) = up();
    sim.with_device(|m, cx| m.inject(cx, Fault::StuckReset));
    sim.run(host.power_down(&sim, true)).unwrap();
    assert!(
        sim.events()
            .iter()
            .any(|l| l.contains("ignored") || l.contains("Reset")),
        "{:?}",
        sim.events()
    );
    assert_eq!(host.pm_state(), PmState::DISABLE);
}

#[test]
fn gone_mid_bring_up() {
    let (sim, mut host) = world(model_config());
    let mut fw = Fw::load(&sim);
    host.prepare(&sim).unwrap();
    sim.with_device(|m, _| m.vanish());
    let e = sim.run(host.power_up(&sim, &mut fw.image())).unwrap_err();
    assert_eq!(e, Error::Gone);
    assert_eq!(host.escalation(&e), Escalation::None);
}
