//! Ownership, resource requests, peripheral faults and reset.
use super::{
    Controller, CoreModel, Engine, Error, Fault, Inject, Invalid, Kind, ModelConfig, Power, Queue,
    State, VBIF_BASE, Vote, Wait, Window, alloc, cfg, clean, inject, job, open, r, ready, shutdown,
    world, world_with,
};
use hw::{Mmio, time::us};
use qcom_rotator::{Mode, Unsupported};

#[test]
fn validation_is_effect_free_and_identity_precedes_takeover() {
    let s = world();
    let mut policy = cfg();
    policy.interface.input = policy.interface.output;
    let result: Result<CoreModel<2>, _> = open(&s, s.mmio(), &policy, 256);
    assert!(matches!(result, Err(Error::Invalid(Invalid::Config))));
    let bad = Controller::new(
        s.mmio(),
        Window::new(s.mmio(), VBIF_BASE),
        cfg(),
        [alloc(&s, 256)],
        Some(alloc(&s, 63)),
    );
    assert!(matches!(bad, Err(Error::Invalid(Invalid::Scratch))));
    assert_eq!(s.records(), [] as [probe::record::Stamped; 0]);
    let s = world_with(ModelConfig {
        mdss: 0x2000_0000,
        ..ModelConfig::default()
    });
    let mut c: CoreModel = open(&s, s.mmio(), &cfg(), 256).unwrap();
    let mut p = Power::default();
    assert_eq!(
        s.run(c.start(&s, &mut p)),
        Err(Unsupported::Mdss(0x2000_0000).into())
    );
    assert_eq!(s.with_device(|m, _| m.resets()), 0);
    shutdown(&s, c, p);
}
#[test]
fn software_timestamps_require_independent_storage_only_for_register_dma() {
    let s = world_with(ModelConfig {
        mdss: 0x4000_0000,
        ..ModelConfig::default()
    });
    for mode in [Mode::RegisterDma, Mode::Direct] {
        let mut policy = cfg();
        policy.mode = mode;
        let mut c: CoreModel<2> = Controller::new(
            s.mmio(),
            Window::new(s.mmio(), VBIF_BASE),
            policy,
            [alloc(&s, 256), alloc(&s, 256)],
            None,
        )
        .unwrap();
        let mut p = Power::default();
        let result = s.run(c.start(&s, &mut p));
        if mode == Mode::Direct {
            assert!(result.is_ok());
            s.run(c.run(&s, &mut p, &job(1))).unwrap();
        } else {
            assert_eq!(result, Err(Invalid::Scratch.into()));
        }
        shutdown(&s, c, p);
    }
}
#[test]
fn masked_vbif_words_restore_parent_state_and_neighbor_changes() {
    let s = world();
    let remap = r::VBIF_QOS_RP_REMAP.at(2, 8);
    let lim = r::VBIF_RD_LIM_CONF;
    s.with_device(|m, _| {
        m.seed(VBIF_BASE + remap.offset, 0x0900_7123);
        m.seed(VBIF_BASE + lim.offset, u32::MAX);
        m.seed(r::MDP_CLK_CTRL.offset, 0x80);
    });
    let (mut c, mut p) = ready(&s);
    s.with_device(|m, _| {
        assert_eq!(m.vbif(remap), 0x0900_2123);
        assert_eq!(m.vbif(lim), 0x09ff_ffff);
        assert_eq!(m.mdss(r::MDP_CLK_CTRL), 0x80);
        m.seed(VBIF_BASE + remap.offset, m.vbif(remap) | 0x0200_0000);
    });
    s.run(c.reserve(&s, &mut p, &[])).unwrap();
    assert_eq!(s.with_device(|m, _| m.vbif(lim)), u32::MAX);
    assert_eq!(
        c.submit(&s, Queue::High, &job(1)),
        Err(Invalid::Rate.into())
    );
    s.run(c.reserve(&s, &mut p, &[job(1)])).unwrap();
    s.run(c.stop(&s, &mut p)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.vbif(remap), 0x0b00_7123);
        assert_eq!(m.vbif(lim), u32::MAX);
        assert_eq!(m.vbif(r::VBIF_WRITE_GATHER_EN), 0);
        assert_eq!(m.vbif(r::VBIF_XIN_HALT_CTRL0), 0);
    });
    shutdown(&s, c, p);
}
#[test]
fn cancellation_between_clock_and_halt_is_stoppable() {
    let s = world();
    let mut c: CoreModel = open(&s, s.mmio(), &cfg(), 256).unwrap();
    let mut p = Power {
        delay: us(30),
        ..Power::default()
    };
    assert!(s.run_within(us(5), c.start(&s, &mut p)).is_none());
    assert_eq!(c.state(), State::Starting);
    s.run(c.stop(&s, &mut p)).unwrap();
    assert_eq!(p.vote, Vote::OFF);
    assert!(s.run_within(us(40), c.start(&s, &mut p)).is_none());
    assert_eq!(c.state(), State::Resetting);
    s.run(c.stop(&s, &mut p)).unwrap();
    s.run(c.start(&s, &mut p)).unwrap();
    let mut request = job(1);
    request.fps = 240;
    assert!(
        s.run_within(us(3), c.reserve(&s, &mut p, &[request]))
            .is_none()
    );
    assert_eq!(c.state(), State::Configuring);
    s.run(c.recover(&s, &mut p)).unwrap();
    assert_eq!(p.vote, c.reservation().vote);
    assert!(
        s.run_within(us(32), c.reserve(&s, &mut p, &[request]))
            .is_none()
    );
    assert_eq!(c.state(), State::Configuring);
    shutdown(&s, c, p);
}
#[test]
fn cancellation_during_completion_then_late_retirement() {
    let s = world();
    let (mut c, p) = ready(&s);
    let ticket = c.submit(&s, Queue::Low, &job(1)).unwrap();
    assert!(s.run_within(us(7), c.wait(&s)).is_none());
    assert!(c.active(ticket));
    assert_eq!(c.buffers().busy(), 3);
    assert!(s.run(c.wait(&s)).unwrap().contains(ticket));
    shutdown(&s, c, p);
}
#[test]
fn vote_failures_require_retry_and_preserve_prior_reservation() {
    let s = world();
    let (mut c, mut p) = ready(&s);
    let prior = c.reservation();
    let mut more = job(1);
    more.fps = 240;
    p.failure = Some(Kind::Timeout);
    assert_eq!(
        s.run(c.reserve(&s, &mut p, &[more])),
        Err(Error::Device(Fault::Vote(Kind::Timeout)))
    );
    assert_ne!(p.vote, prior.vote);
    assert_eq!(c.reservation(), prior);
    assert_eq!(c.state(), State::Failed);
    s.run(c.recover(&s, &mut p)).unwrap();
    assert_eq!(p.vote, prior.vote);
    p.failure = Some(Kind::Device);
    assert_eq!(
        s.run(c.stop(&s, &mut p)),
        Err(Fault::Vote(Kind::Device).into())
    );
    let before = s.trace().len();
    s.run(c.stop(&s, &mut p)).unwrap();
    assert_eq!(before, s.trace().len());
    shutdown(&s, c, p);
}
#[test]
fn admission_never_releases_or_rebinds_active_buffers() {
    let s = world();
    let (mut c, p) = ready(&s);
    let busy = Invalid::Buffer(blit::Error::Busy);
    assert_eq!(
        c.submit(&s, Queue::High, &job(0)),
        Err(Invalid::Buffer(blit::Error::Overlap).into())
    );
    assert_eq!(
        c.submit(&s, Queue::High, &job(15)),
        Err(Invalid::Buffer(blit::Error::Index).into())
    );
    assert!(s.with_device(|m, _| m.descriptors().is_empty()));
    let t = c.submit(&s, Queue::High, &job(1)).unwrap();
    assert_eq!(c.submit(&s, Queue::Low, &job(1)), Err(busy.into()));
    let mut conflict = job(2);
    conflict.source.storage = blit::Storage::one(1);
    assert_eq!(c.submit(&s, Queue::Low, &conflict), Err(busy.into()));
    assert_eq!(c.pending(), t.bit() as u16);
    assert_eq!(c.buffers().busy(), 3);
    shutdown(&s, c, p);
}
#[test]
fn hardware_faults_do_not_publish_affected_output() {
    let s = world();
    let (mut c, mut p) = ready(&s);
    for (injector, expected) in [
        (Inject::Interrupt(0x80003), Fault::RegisterDma(0x80003)),
        (Inject::Bus(8), Fault::Bus(8)),
        (Inject::Compression(1, 4), Fault::Compression(5)),
        (Inject::Collapse, Fault::Reset),
    ] {
        let pending = c.submit(&s, Queue::Low, &job(1)).unwrap();
        inject(&s, injector);
        assert_eq!(c.poll(&s), Err(expected.into()));
        assert_eq!(c.state(), State::Failed);
        assert!(c.active(pending));
        assert_eq!(c.buffers().busy(), 3);
        s.run(c.recover(&s, &mut p)).unwrap();
        assert!(!c.active(pending));
        s.run(c.run(&s, &mut p, &job(1))).unwrap();
    }
    inject(&s, Inject::Core);
    assert_eq!(
        c.submit(&s, Queue::High, &job(1)),
        Err(Fault::Status(0x100).into())
    );
    shutdown(&s, c, p);
}
#[test]
fn handshake_failures_retain_dma_until_both_xins_drain() {
    let s = world();
    let (mut c, mut p) = ready(&s);
    let t = c.submit(&s, Queue::High, &job(1)).unwrap();
    inject(&s, Inject::Stall(true));
    assert!(matches!(
        s.run(c.wait(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame,
            ..
        })
    ));
    assert!(c.active(t));
    inject(&s, Inject::Reset(true));
    assert_eq!(s.run(c.recover(&s, &mut p)), Err(Fault::Reset.into()));
    assert!(c.active(t));
    inject(&s, Inject::Reset(false));
    inject(&s, Inject::Halt(true));
    assert!(matches!(
        s.run(c.stop(&s, &mut p)),
        Err(Error::Timeout {
            waiting_for: Wait::Halt,
            ..
        })
    ));
    assert!(c.active(t));
    assert_ne!(p.vote, Vote::OFF);
    inject(&s, Inject::Halt(false));
    inject(&s, Inject::Stall(false));
    s.run(c.stop(&s, &mut p)).unwrap();
    assert_eq!(c.buffers().busy(), 0);
    s.run(c.start(&s, &mut p)).unwrap();
    let next = s.run(c.run(&s, &mut p, &job(1))).unwrap();
    assert_ne!(next, t);
    shutdown(&s, c, p);
}
#[test]
fn ignored_parent_write_rolls_back_before_gating() {
    let s = world();
    let mut c: CoreModel = open(&s, s.mmio(), &cfg(), 256).unwrap();
    let mut p = Power::default();
    let reg = r::VBIF_QOS_LVL_REMAP.at(3, 8);
    inject(&s, Inject::Ignore(Some(VBIF_BASE + reg.offset)));
    assert_eq!(
        s.run(c.start(&s, &mut p)),
        Err(Fault::Control(reg.offset as u32).into())
    );
    inject(&s, Inject::Ignore(None));
    s.run(c.stop(&s, &mut p)).unwrap();
    assert_eq!(s.with_device(|m, _| m.vbif(r::VBIF_WRITE_GATHER_EN)), 0);
    assert_eq!(p.vote, Vote::OFF);
    clean(&s);
}
#[test]
fn removal_retains_dma_until_external_isolation() {
    let s = world();
    let (mut c, mut p) = ready(&s);
    let t = c.submit(&s, Queue::High, &job(1)).unwrap();
    assert_eq!(s.run(c.isolated(&s, &mut p)), Err(Invalid::State.into()));
    s.with_device(|m, _| m.vanish());
    assert_eq!(s.run(c.wait(&s)), Err(Error::Gone));
    assert!(c.active(t));
    assert_eq!(s.run(c.stop(&s, &mut p)), Err(Error::Gone));
    let before = s.trace().len();
    s.run(c.isolated(&s, &mut p)).unwrap();
    assert_eq!(
        probe::query::fences(&s.trace()[before..]).count(),
        s.trace().len() - before
    );
    assert_eq!(c.state(), State::Gone);
    assert_eq!(p.vote, Vote::OFF);
    assert_eq!(c.pending(), 0);
    assert_eq!(s.run(c.start(&s, &mut p)), Err(Error::Gone));
}
#[test]
fn malformed_external_descriptor_is_diagnosed() {
    let s = world();
    let (mut c, mut p) = ready(&s);
    let m = s.mmio();
    m.write(r::REGDMA_QUEUE_SUBMIT, (2 << 30) | (100 << 14) | 0x3fc);
    assert_eq!(c.poll(&s), Err(Fault::RegisterDma(1 << 18).into()));
    assert_eq!(
        s.with_device(|m, _| m.errors().to_vec()),
        vec!["invalid queue descriptor"]
    );
    s.run(c.recover(&s, &mut p)).unwrap();
    s.run(c.stop(&s, &mut p)).unwrap();
}
