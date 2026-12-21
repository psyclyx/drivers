//! Ownership, recovery and retention.
mod common;
use common::*;
use hw::{AmbaId, BusAddr, Mmio, Segment, time::us};
use pl330::{Binding, Config, Error, Fault, Invalid, Phase, State, Thread, Unsupported, Wait};
use pl330_model::{Fault as Inject, INSTRUCTION, ModelConfig};

#[test]
fn identify_and_secure_masks() {
    for bad in [
        ModelConfig {
            cell: 0,
            ..ModelConfig::default()
        },
        ModelConfig {
            id: AmbaId(0x0004_1011),
            ..ModelConfig::default()
        },
    ] {
        let (s, mut c) = world_with(config(), bad);
        assert_eq!(s.run(c.start(&s)), Err(Unsupported::Identity.into()));
        assert_eq!(c.state(), State::Failed);
        s.run(c.stop(&s)).unwrap();
    }
    let cfg = Config {
        channels: 2,
        requests: 1 << 7,
        ..config()
    };
    let model = ModelConfig {
        requests: 1 << 7 | 1 << 2,
        events: 1 << 31,
        ..ModelConfig::default()
    };
    let (s, mut c) = world_with(cfg, model);
    s.run(c.start(&s)).unwrap();
    let caps = c.capabilities().unwrap();
    assert_eq!(
        (caps.channels(), caps.events(), caps.requests()),
        (8, 32, 32)
    );
    assert_eq!(caps.max_burst(4), 16);
    assert_eq!(c.allocate(Some(0)), Err(Invalid::Binding.into()));
    assert_eq!(c.allocate(Some(2)), Err(Unsupported::Mask.into()));
    let t = c.allocate(Some(7)).unwrap();
    assert_eq!(
        t.binding(),
        Binding {
            channel: 1,
            event: 31,
            request: Some(7)
        }
    );
    s.run(c.stop(&s)).unwrap();
}
#[test]
fn suspend_reapplies_instruction_address() {
    let (s, mut c) = world();
    let t = bring_up(&s, &mut c);
    c.suspend(&s).unwrap();
    s.with_device(|m, _| {
        m.gate_power();
        assert_eq!(m.reg(INSTRUCTION), 0);
    });
    assert_eq!(c.state(), State::Suspended);
    s.run(c.resume(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.reg(INSTRUCTION), 11));
    assert_eq!(c.phase(t), Ok(Phase::Idle));
    c.release(t).unwrap();
    s.run(c.stop(&s)).unwrap();
    clean(&s);
}
#[test]
fn active_handoff_requires_takeover() {
    for takeover in [false, true] {
        let (s, mut c) = world_with(
            Config {
                takeover,
                ..config()
            },
            ModelConfig::default(),
        );
        s.with_device(|m, _| m.inject(Inject::Channel(1, 4)));
        let r = s.run(c.start(&s));
        if takeover {
            r.unwrap();
        } else {
            assert_eq!(r, Err(Invalid::Busy.into()));
        }
        s.run(c.stop(&s)).unwrap();
        s.with_device(|m, _| assert_eq!(m.reg(0x34), if takeover { 0 } else { 2 }));
        clean(&s);
    }
}
#[test]
fn fault_preempts_completion_and_can_be_recovered() {
    let (s, mut c) = world_with(
        Config {
            takeover: true,
            ..config()
        },
        ModelConfig::default(),
    );
    let t = bring_up(&s, &mut c);
    let (_buf, ring, _) = cyclic(&s);
    s.run(c.submit(&s, t, transfer(ring))).unwrap();
    s.with_device(|m, _| {
        m.signal(1);
        m.inject(Inject::Channel(0, 0x800));
    });
    assert_eq!(
        s.run(c.wait(&s, t)),
        Err(Fault::Channel { id: 0, kind: 0x800 }.into())
    );
    assert_eq!(c.phase(t), Ok(Phase::Failed));
    s.run(c.stop_channel(&s, t)).unwrap();
    assert_eq!(c.status(t), Ok(Thread::Stopped));
    s.run(c.submit(&s, t, transfer(ring))).unwrap();
    s.with_device(|m, _| m.inject(Inject::Manager(0x80)));
    assert_eq!(s.run(c.wait(&s, t)), Err(Fault::Manager(0x80).into()));
    assert_eq!(c.state(), State::Failed);
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.reg(0x30) | m.reg(0x34), 0));
    clean(&s);
}
#[test]
fn bounded_debug_stop_and_incomplete_fault() {
    for (fault, label) in [
        (Inject::DebugBusy, Wait::Debug),
        (Inject::KillStuck, Wait::Stopped),
        (Inject::Completing(0), Wait::Stable),
    ] {
        let (s, mut c) = world();
        let t = bring_up(&s, &mut c);
        let (_buf, ring, _) = cyclic(&s);
        s.run(c.submit(&s, t, transfer(ring))).unwrap();
        s.with_device(|m, _| m.inject(fault));
        let r = s
            .run_within(us(100), c.stop_channel(&s, t))
            .expect("bounded");
        assert!(
            matches!(r,Err(Error::Timeout{waiting_for,..}) if waiting_for==label),
            "{r:?}"
        );
        assert_eq!(c.phase(t), Ok(Phase::Failed));
        s.with_device(|m, _| m.clear_faults());
        s.run(c.stop_channel(&s, t)).unwrap();
        s.run(c.stop(&s)).unwrap();
        clean(&s);
    }
}
#[test]
fn no_completion_and_lost_write() {
    let mut cfg = config();
    cfg.timeouts.event.limit = us(12);
    let (s, mut c) = world_with(cfg, ModelConfig::default());
    let t = bring_up(&s, &mut c);
    let (_buf, ring, _) = cyclic(&s);
    s.with_device(|m, _| m.inject(Inject::DropWrite(0x20)));
    assert!(matches!(
        s.run(c.submit(&s, t, transfer(ring))),
        Err(Error::Device(Fault::Readback { offset: 0x20, .. }))
    ));
    s.run(c.stop_channel(&s, t)).unwrap();
    s.run(c.submit(&s, t, transfer(ring))).unwrap();
    assert!(matches!(
        s.run(c.wait(&s, t)),
        Err(Error::Timeout {
            waiting_for: Wait::Event,
            ..
        })
    ));
    assert_eq!(c.phase(t), Ok(Phase::Running));
    s.run(c.stop(&s)).unwrap();
    clean(&s);
}
#[test]
fn stale_event_blocks_launch_until_drained() {
    let (s, mut c) = world();
    let t = bring_up(&s, &mut c);
    let (_buf, ring, _) = cyclic(&s);
    s.with_device(|m, _| {
        m.signal(1);
        m.inject(Inject::DropWrite(0x2c));
    });
    let start = s.run(c.submit(&s, t, transfer(ring)));
    if start.is_ok() {
        assert_eq!(
            c.poll_event(&s, t),
            Ok(None),
            "false period before any peripheral request"
        );
    }
    assert_eq!(
        start,
        Err(Fault::Readback {
            offset: 0x24,
            wanted: 0,
            got: 1
        }
        .into())
    );
    assert_eq!(c.phase(t), Ok(Phase::Failed));
    assert_eq!(c.status(t), Ok(Thread::Stopped));
    assert_eq!(s.with_device(|m, _| m.executed()), 0);
    s.run(c.stop_channel(&s, t)).unwrap();
    s.run(c.submit(&s, t, transfer(ring))).unwrap();
    assert_eq!(c.poll_event(&s, t), Ok(None));
    s.run(c.stop(&s)).unwrap();
    clean(&s);
}

#[test]
fn lost_clear_blocks_reuse_and_resume_but_retains_foreign_events() {
    let (s, mut c) = world_with(
        Config {
            events: 1,
            ..config()
        },
        ModelConfig::default(),
    );
    let t = bring_up(&s, &mut c);
    let (_buf, ring, _) = cyclic(&s);
    s.run(c.submit(&s, t, transfer(ring))).unwrap();
    let fail = || {
        s.with_device(|m, _| {
            m.signal(u32::MAX);
            m.inject(Inject::DropWrite(0x2c));
        });
    };
    fail();
    assert!(matches!(
        s.run(c.stop_channel(&s, t)),
        Err(Error::Device(Fault::Readback { offset: 0x24, .. }))
    ));
    assert_eq!(c.release(t), Err(Invalid::Busy.into()));
    assert_eq!(c.suspend(&s), Err(Invalid::Busy.into()));
    s.run(c.stop_channel(&s, t)).unwrap();
    assert_eq!(s.mmio().read32(0x24), !1u32);
    c.suspend(&s).unwrap();
    fail();
    assert!(matches!(
        s.run(c.resume(&s)),
        Err(Error::Device(Fault::Readback { offset: 0x24, .. }))
    ));
    assert_eq!(c.state(), State::Failed);
    fail();
    assert!(s.run(c.stop(&s)).is_err());
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.mmio().read32(0x24), !1u32);
    clean(&s);
}

#[test]
fn only_owned_events_are_acknowledged() {
    let (s, mut c) = world_with(
        Config {
            events: 1,
            ..config()
        },
        ModelConfig::default(),
    );
    s.mmio().write32(0x20, 1 << 7);
    let t = bring_up(&s, &mut c);
    let (_buf, ring, _) = cyclic(&s);
    s.run(c.submit(&s, t, transfer(ring))).unwrap();
    s.with_device(|m, _| m.signal(u32::MAX));
    let irq = c.irq_handle().unwrap().take_irq().unwrap();
    assert_eq!(irq.events, 1);
    assert_eq!(s.mmio().read32(0x28), 1 << 7);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.mmio().read32(0x20), 1 << 7);
    clean(&s);
}
#[test]
fn invalid_binding_and_unrepresentable_cyclic_program() {
    let (s, mut c) = world();
    s.run(c.start(&s)).unwrap();
    let t = c.allocate(None).unwrap();
    let ring = dma::Cyclic {
        buffer: Segment::new(BusAddr(0x10000), 4096 * 512),
        period: 4096,
    };
    assert_eq!(
        s.run(c.submit(&s, t, transfer(ring))),
        Err(Invalid::Binding.into())
    );
    let t = c.allocate(Some(0)).unwrap();
    assert_eq!(
        s.run(c.submit(&s, t, transfer(ring))),
        Err(Unsupported::Loop.into())
    );
    s.run(c.stop(&s)).unwrap();
}
