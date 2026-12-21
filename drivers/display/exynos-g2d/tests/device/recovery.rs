use super::{Device, setup};
use crate::common::{bring_up, cfg, job, layer, open, world};
use blit::Engine;
use exynos_g2d::{
    Controller, Error, Family, Fault, Invalid, State, Unsupported, Vote, Wait, regs as r,
};
use exynos_g2d_model::{Fault as Inject, Model, Power};
use hw::{BusAddr, Kind, dma::HostDma, testing::ZeroMmio, time::us};
use sim::Sim;

fn inject(s: &Sim<Model>, value: Inject) {
    s.with_device(|m, _| m.inject(value));
}
fn ready() -> (Sim<Model>, Device<3, 2>, Power) {
    let s = world();
    let mut c = open(&s, s.mmio(), cfg(), 512).unwrap();
    let mut p = Power::default();
    s.run(bring_up(&s, &mut c, &mut p)).unwrap();
    (s, c, p)
}

#[test]
fn invalid_command_resources_are_rejected_at_attach() {
    let memory = |address, bytes| HostDma::new(vec![0u8; bytes], BusAddr(address));
    let check = |address, bytes| {
        Controller::<_, _, 1, 1>::new(ZeroMmio, cfg(), [memory(128, 512)], memory(address, bytes))
            .err()
    };
    for (address, bytes) in [
        (2048, r::BYTES - 1),
        (2064, r::BYTES),
        (0xffff_ffc0, r::BYTES),
    ] {
        assert_eq!(check(address, bytes), Some(Invalid::Commands.into()));
    }
    assert_eq!(
        check(128, r::BYTES),
        Some(Invalid::Buffer(blit::Error::Overlap).into())
    );
    assert_eq!(check(1024, r::BYTES), None);
    let mut bad = cfg();
    bad.timeouts.frame.poll = us(0);
    assert_eq!(
        Controller::<_, _, 1, 1>::new(ZeroMmio, bad, [memory(128, 512)], memory(1024, r::BYTES))
            .err(),
        Some(Invalid::Config.into())
    );
    assert_eq!(
        Controller::<_, _, 1, 0>::new(ZeroMmio, cfg(), [memory(128, 512)], memory(1024, r::BYTES))
            .err(),
        Some(Invalid::Commands.into())
    );
}

#[test]
fn handoff_identity_precedes_any_reset() {
    let s = world();
    let mut cfg = cfg();
    cfg.revision = Some(1234);
    let mut c: Device<2, 1> = open(&s, s.mmio(), cfg, 32).unwrap();
    assert_eq!(s.trace().len(), 0);
    let mut p = Power::default();
    let version = s.with_device(|m, _| m.config().version);
    assert_eq!(
        s.run(c.start(&s, &mut p)),
        Err(Unsupported::Revision(version).into())
    );
    assert_eq!(s.with_device(|m, _| m.resets()), 0);
    assert_eq!(c.status(), Err(Invalid::State.into()));
    s.run(c.stop(&s, &mut p)).unwrap();
    assert_eq!(p.vote, Vote::OFF);
}

#[test]
fn suspended_inherited_job_blocks_drain() {
    let s = world();
    let mut c: Device<2, 1> = open(&s, s.mmio(), cfg(), 32).unwrap();
    let mut p = Power::default();
    inject(&s, Inject::State(15, r::JobState::Suspended));
    assert!(matches!(
        s.run(c.start(&s, &mut p)),
        Err(Error::Timeout {
            waiting_for: Wait::Idle,
            ..
        })
    ));
    assert_eq!(s.with_device(|m, _| m.resets()), 0);
    s.run(c.stop(&s, &mut p)).unwrap();
    let mut cfg = cfg();
    cfg.drain = false;
    let mut replacement: Device<2, 1> = open(&s, s.mmio(), cfg, 32).unwrap();
    s.run(replacement.start(&s, &mut p)).unwrap();
    assert_eq!(replacement.status().unwrap().suspended, 0);
}

#[test]
fn stall_and_reset_timeout_retain_grants() {
    let (s, mut c, mut p) = ready();
    inject(&s, Inject::Stall(true));
    let t = c.submit(&s, &job(1, &[layer()])).unwrap();
    assert!(matches!(
        s.run(c.wait(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame,
            ..
        })
    ));
    assert!(c.active(t));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.status().unwrap().running, 1);
    inject(&s, Inject::Reset(true));
    assert!(matches!(
        s.run(c.recover(&s, &mut p)),
        Err(Error::Timeout {
            waiting_for: Wait::Reset,
            ..
        })
    ));
    assert_eq!(c.buffers().busy(), 3);
    inject(&s, Inject::Reset(false));
    inject(&s, Inject::Stall(false));
    s.run(c.recover(&s, &mut p)).unwrap();
    assert!(!c.active(t));
    assert_eq!(c.buffers().busy(), 0);
    s.run(c.run(&s, &mut p, &job(2, &[layer()]))).unwrap();
}

#[test]
fn idle_without_completion_does_not_publish_output() {
    let (s, mut c, mut p) = ready();
    inject(&s, Inject::LoseCompletion(true));
    let t = c.submit(&s, &job(1, &[layer()])).unwrap();
    assert!(matches!(
        s.run(c.wait(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame,
            ..
        })
    ));
    assert_eq!(c.status().unwrap().fifo & 1, 1);
    assert!(c.active(t));
    s.run(c.stop(&s, &mut p)).unwrap();
    assert_eq!(p.vote, Vote::OFF);
}

#[test]
fn vanished_device_keeps_dma_until_isolation() {
    let (s, mut c, mut p) = ready();
    let t = c.submit(&s, &job(1, &[layer()])).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.irq_handle().take_irq(), Err(Error::Gone));
    assert_eq!(s.run(c.wait(&s)), Err(Error::Gone));
    assert!(c.active(t));
    assert_eq!(c.state(), State::Gone);
    assert_eq!(s.run(c.stop(&s, &mut p)), Err(Error::Gone));
    assert_eq!(s.run(c.recover(&s, &mut p)), Err(Error::Gone));
    let before = s.trace().len();
    s.run(c.isolated(&s, &mut p)).unwrap();
    assert_eq!(
        probe::query::fences(&s.trace()[before..]).count(),
        s.trace().len() - before
    );
    assert_eq!(p.vote, Vote::OFF);
    assert_eq!(c.pending(), 0);
    assert_eq!(c.buffers().busy(), 0);
    assert_eq!(s.run(c.start(&s, &mut p)), Err(Error::Gone));
}

#[test]
fn all_error_sources_and_rollback() {
    let (s, mut c, mut p) = ready();
    for status in [1u32 << 16, 1 << 17, 1 << 18, r::ERROR_MASK] {
        let t = c.submit(&s, &job(1, &[layer()])).unwrap();
        inject(&s, Inject::Interrupt(status));
        assert!(s.irq_asserted());
        let irq = c.irq_handle().take_irq().unwrap().unwrap();
        assert_eq!(irq.errors().0, status);
        assert_eq!(c.on_irq(&s, irq), Err(Fault::Status(status).into()));
        assert!(c.active(t));
        s.run(c.recover(&s, &mut p)).unwrap();
        assert!(!c.active(t));
        assert!(!s.irq_asserted());
    }
}

#[test]
fn changed_identity_and_collapse_are_detected() {
    let (s, mut c, mut p) = ready();
    let previous = c.revision().unwrap();
    for f in [Inject::Collapse, Inject::Version(1234)] {
        let t = c.submit(&s, &job(1, &[layer()])).unwrap();
        inject(&s, f);
        assert_eq!(c.poll(&s), Err(Fault::Reset.into()));
        assert!(c.active(t));
        if matches!(f, Inject::Version(_)) {
            assert_eq!(s.run(c.recover(&s, &mut p)), Err(Fault::Reset.into()));
            inject(&s, Inject::Version(previous));
        }
        s.run(c.recover(&s, &mut p)).unwrap();
        assert_eq!(c.pending(), 0);
    }
}

#[test]
fn spurious_ids_and_ack_failure_never_complete_a_live_job() {
    let (s, mut c, mut p) = ready();
    let layers = [layer()];
    let request = job(1, &layers);
    inject(&s, Inject::Completion(1));
    assert_eq!(c.submit(&s, &request), Err(Fault::Sequence(1).into()));
    s.run(c.recover(&s, &mut p)).unwrap();
    let t = c.submit(&s, &request).unwrap();
    inject(&s, Inject::Completion(1));
    assert_eq!(c.poll(&s), Err(Fault::Sequence(3).into()));
    assert!(c.active(t));
    s.run(c.recover(&s, &mut p)).unwrap();
    let t = c.submit(&s, &request).unwrap();
    s.advance(us(45));
    inject(&s, Inject::Ignore(Some(r::JOB_INT_ID.offset)));
    assert_eq!(c.poll(&s), Err(Fault::Sequence(1).into()));
    assert!(c.active(t));
    inject(&s, Inject::Ignore(None));
    s.run(c.recover(&s, &mut p)).unwrap();
}

#[test]
fn interrupted_start_reset_retune_and_stop_are_restartable() {
    let s = world();
    let mut c: Device<2, 1> = open(&s, s.mmio(), cfg(), 64).unwrap();
    let mut p = Power {
        delay: us(20),
        ..Power::default()
    };
    assert!(s.run_within(us(1), c.start(&s, &mut p)).is_none());
    assert_eq!(c.state(), State::Starting);
    s.run(c.stop(&s, &mut p)).unwrap();
    assert!(s.run_within(us(21), c.start(&s, &mut p)).is_none());
    assert_eq!(c.state(), State::Resetting);
    s.run(c.stop(&s, &mut p)).unwrap();
    s.run(c.start(&s, &mut p)).unwrap();
    assert!(
        s.run_within(us(1), c.reserve(&s, &mut p, &[job(1, &[layer()])]))
            .is_none()
    );
    assert_eq!(c.state(), State::Configuring);
    s.run(c.recover(&s, &mut p)).unwrap();
    assert_eq!(p.vote, Vote::IDLE);
    assert!(s.run_within(us(8), c.stop(&s, &mut p)).is_none());
    assert_eq!(c.state(), State::Stopping);
    s.run(c.stop(&s, &mut p)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn interrupted_wait_preserves_later_completion() {
    let (s, mut c, _) = ready();
    let t = c.submit(&s, &job(1, &[layer()])).unwrap();
    assert!(s.run_within(us(5), c.wait(&s)).is_none());
    assert!(c.active(t));
    assert!(s.run(c.wait(&s)).unwrap().contains(t));
}

#[test]
fn failed_vote_and_release_can_be_replayed() {
    let (s, mut c, mut p) = ready();
    let previous = c.vote();
    p.failure = Some(Kind::Timeout);
    assert_eq!(
        s.run(c.reserve(&s, &mut p, &[])),
        Err(Fault::Vote(Kind::Timeout).into())
    );
    assert_eq!(c.vote(), previous);
    s.run(c.recover(&s, &mut p)).unwrap();
    assert_eq!(p.vote, previous);
    p.failure = Some(Kind::Device);
    assert_eq!(
        s.run(c.stop(&s, &mut p)),
        Err(Fault::Vote(Kind::Device).into())
    );
    let before = s.trace().len();
    assert_eq!(c.status(), Err(Invalid::State.into()));
    s.run(c.stop(&s, &mut p)).unwrap();
    assert_eq!(s.trace().len(), before);
}

#[test]
fn decoder_rejects_corrupted_list_before_pixel_output() {
    let (s, mut c, mut p) = setup::<2, 1>(Family::Zuma, 128);
    let layers = [layer()];
    let request = job(1, &layers);
    s.run(c.reserve(&s, &mut p, &[request])).unwrap();
    let t = c.submit(&s, &request).unwrap();
    s.with_device(|m, cx| {
        let start = BusAddr(u64::from(m.reg(r::JOB_BASEADDR)));
        cx.write_u32_le(start.offset(24), 0x008c);
    });
    assert_eq!(s.run(c.wait(&s)), Err(Fault::Status(1 << 17).into()));
    s.with_device(|m, _| {
        assert_eq!(m.errors(), ["unknown register or reserved field"]);
        assert_eq!(m.frames().len(), 0);
    });
    assert!(c.active(t));
    s.run(c.recover(&s, &mut p)).unwrap();
}
