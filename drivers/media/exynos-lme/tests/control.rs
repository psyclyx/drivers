//! Engine and resource state transitions, interrupt delivery and reset.
mod common;
use blit::{Address, Engine};
use common::*;
use exynos_lme::{
    Bank, Controller, Error, Events, Fault, Invalid, Irq, State, Unsupported, Vote, Wait, regs as r,
};
use exynos_lme_model::{Fault as Inject, ModelConfig, Power};
use hw::{BusAddr, Kind, dma::HostDma, time::us};

#[test]
fn startup_domain_and_version() {
    let s = world();
    let mut c = host(&s, cfg());
    let mut p = Power::default();
    assert_eq!(c.config(), cfg());
    assert_eq!(c.submit(&s, basic()), Err(Invalid::State.into()));
    assert_eq!(s.run(c.recover(&s, &mut p)), Err(Invalid::State.into()));
    s.run(c.start(&s, &mut p)).unwrap();
    assert_eq!(p.requests, [Vote::Registers, Vote::Dma]);
    assert_eq!(c.state(), State::Running);
    assert_eq!(s.run(c.start(&s, &mut p)), Err(Invalid::State.into()));
    s.with_device(|m, _| {
        assert_eq!(m.word(r::COREX_ENABLE), 1);
        assert_eq!(m.word(r::MULTISET), 1);
        assert_eq!(m.word(r::UPDATE_TYPE), 1);
        assert_eq!(m.word(r::UPDATE_TYPE.at(1, 4)), 0);
        assert_eq!(m.word(r::PROCESSING), 1);
        assert_eq!(m.word(r::INT_ENABLE), 0xffff);
    });
    s.run(c.stop(&s, &mut p)).unwrap();
    s.run(c.stop(&s, &mut p)).unwrap();
    assert_eq!(p.requests, [Vote::Registers, Vote::Dma, Vote::Off]);
    let wrong = world_with(ModelConfig {
        version: 0x0200_0000,
        ..ModelConfig::default()
    });
    let mut other = host(&wrong, cfg());
    assert_eq!(
        wrong.run(other.start(&wrong, &mut p)),
        Err(Unsupported::Version(0x0200_0000).into())
    );
    assert_eq!(other.state(), State::Failed);
    wrong.run(other.stop(&wrong, &mut p)).unwrap();
    assert_eq!(p.vote, Vote::Off);
}

#[test]
fn failed_grant_release_and_retry() {
    let s = world();
    for vote in [Vote::Registers, Vote::Dma, Vote::Off] {
        let mut c = host(&s, cfg());
        let mut power = Power {
            fail: Some((vote, Kind::Device)),
            ..Power::default()
        };
        let expected = Err(Fault::Resource(Kind::Device).into());
        let start = s.run(c.start(&s, &mut power));
        if vote == Vote::Off {
            start.unwrap();
            assert_eq!(s.run(c.stop(&s, &mut power)), expected);
        } else {
            assert_eq!(start, expected);
            if vote == Vote::Dma {
                s.run(c.recover(&s, &mut power)).unwrap();
                assert_eq!(c.state(), State::Running);
            }
        }
        s.run(c.stop(&s, &mut power)).unwrap();
        assert_eq!(power.vote, Vote::Off);
    }
}
#[test]
fn cancelled_transitions_remain_owned() {
    let s = world();
    for bound in [1, 22, 27, 45] {
        let mut c = host(&s, cfg());
        let mut power = Power {
            delay: us(20),
            ..Power::default()
        };
        assert_eq!(s.run_within(us(bound), c.start(&s, &mut power)), None);
        assert!(matches!(c.state(), State::Starting | State::Resetting));
        s.run(c.stop(&s, &mut power)).unwrap();
        assert_eq!(power.vote, Vote::Off);
    }
    let (mut c, mut p) = bring_up(&s);
    p.delay = us(40);
    assert_eq!(s.run_within(us(10), c.stop(&s, &mut p)), None);
    assert_eq!(c.state(), State::Stopping);
    s.run(c.stop(&s, &mut p)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn bounded_handoff_copy_and_reset() {
    for (fault, reason) in [
        (Inject::Busy(true), Wait::Idle),
        (Inject::Corex(true), Wait::Corex),
        (Inject::Reset(true), Wait::Reset),
    ] {
        let s = world();
        let mut c = host(&s, cfg());
        let mut p = Power::default();
        s.with_device(|m, _| m.inject(fault));
        assert!(
            matches!(s.run(c.start(&s,&mut p)),Err(Error::Timeout{waiting_for,..}) if waiting_for==reason)
        );
        assert_eq!(c.state(), State::Failed);
        s.with_device(|m, _| m.inject(Inject::Clear));
        s.run(c.stop(&s, &mut p)).unwrap();
        s.run(c.start(&s, &mut p)).unwrap();
        s.run(c.stop(&s, &mut p)).unwrap();
    }
}
#[test]
fn cancelled_frame_timeout_and_abort_keep_all_leases() {
    let s = world();
    let (mut c, mut p) = bring_up(&s);
    s.with_device(|m, _| m.inject(Inject::Stall(true)));
    let t = c.submit(&s, basic()).unwrap();
    assert_eq!(s.run_within(us(20), c.wait(&s)), None);
    assert_eq!(
        c.submit(&s, basic()),
        Err(Invalid::Buffer(blit::Error::Busy).into())
    );
    assert!(matches!(
        s.run(c.wait(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame,
            ..
        })
    ));
    assert_eq!(c.buffers().busy(), 63);
    assert!(c.active(t));
    assert_eq!(s.run_within(us(1), c.stop(&s, &mut p)), None);
    assert_eq!(c.state(), State::Resetting);
    s.with_device(|m, _| m.inject(Inject::Reset(true)));
    assert!(s.run(c.recover(&s, &mut p)).is_err());
    assert_eq!(c.pending(), Some(t));
    s.with_device(|m, _| m.inject(Inject::Clear));
    s.run(c.recover(&s, &mut p)).unwrap();
    assert_eq!(c.buffers().busy(), 0);
    let next = c.submit(&s, basic()).unwrap();
    assert_ne!(next, t);
    s.run(c.stop(&s, &mut p)).unwrap();
    assert!(!c.active(next));
}
#[test]
fn split_irq_and_frame_counter_wrap() {
    let s = world_with(ModelConfig {
        counter: u32::MAX - 1,
        radius: 0,
        ..ModelConfig::default()
    });
    let (mut c, mut p) = bring_up(&s);
    let handle = c.irq_handle();
    for expected in [u32::MAX, 0, 1] {
        let ticket = c.submit(&s, basic()).unwrap();
        let first = handle.take_irq().unwrap().unwrap();
        assert_eq!(first.events, Events::START | Events::COPY0);
        assert_eq!(first.counter, expected);
        assert_eq!(c.on_irq(&s, first), Ok(None));
        assert_eq!(
            c.buffers().read(Address::base(4), &mut [0]),
            Err(blit::Error::Busy)
        );
        s.advance(us(61));
        let final_event = handle.take_irq().unwrap().unwrap();
        assert_eq!(handle.take_irq(), Ok(None));
        let done = c.on_irq(&s, final_event).unwrap().unwrap();
        assert_eq!(
            done.events,
            Events::START | Events::COPY0 | Events::MOTION | Events::END | Events::PRE_END
        );
        assert_eq!(done.counter, expected);
        assert_eq!(done.ticket, ticket);
        assert_eq!(c.poll(&s), Ok(None));
        assert_eq!(c.on_irq(&s, final_event), Err(Invalid::Event.into()));
    }
    s.run(c.stop(&s, &mut p)).unwrap();
}
#[test]
fn lost_connection_bad_set_or_counter_overrides_completion() {
    let s = world();
    let (mut c, mut p) = bring_up(&s);
    for inject in [
        Inject::Counter(8),
        Inject::Bank(1),
        Inject::Completion(Events::DMA),
        Inject::Completion(Events::LOST),
        Inject::Completion(Events::FLUSH0),
    ] {
        s.with_device(|m, _| m.inject(inject));
        let ticket = c.submit(&s, basic()).unwrap();
        let error = s.run(c.wait(&s)).unwrap_err();
        assert!(matches!(
            error,
            Error::Device(Fault::Identity(_) | Fault::Interrupt(_))
        ));
        assert_eq!(c.state(), State::Failed);
        assert!(c.active(ticket));
        s.run(c.recover(&s, &mut p)).unwrap();
        assert!(!c.active(ticket));
    }
    let bad = Irq {
        bank: Bank::A,
        counter: 0,
        events: Events::NONE,
    };
    assert_eq!(c.on_irq(&s, bad), Err(Invalid::Event.into()));
    s.run(c.stop(&s, &mut p)).unwrap();
}
#[test]
fn readback_and_model_mapping_checks() {
    let s = world();
    let (mut c, mut p) = bring_up(&s);
    s.with_device(|m, _| m.inject(Inject::Ignore(r::INPUT)));
    assert_eq!(
        c.submit(&s, basic()),
        Err(Fault::Readback(r::INPUT.offset).into())
    );
    assert_eq!(c.pending(), None);
    s.with_device(|m, _| m.inject(Inject::Clear));
    s.run(c.recover(&s, &mut p)).unwrap();
    s.with_device(|m, _| m.inject(Inject::Ignore(r::PITCH)));
    let ticket = c.submit(&s, basic()).unwrap();
    assert!(matches!(
        s.run(c.wait(&s)),
        Err(Error::Device(Fault::Interrupt(_)))
    ));
    assert_eq!(c.pending(), Some(ticket));
    s.with_device(|m, _| assert_eq!(m.error(), Some(exynos_lme_model::Error::Control)));
    s.run(c.stop(&s, &mut p)).unwrap();
}
#[test]
fn removal_requires_independent_quiescence() {
    let s = world();
    let (mut c, mut p) = bring_up(&s);
    assert_eq!(s.run(c.isolated(&s, &mut p)), Err(Invalid::State.into()));
    let ticket = c.submit(&s, basic()).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
    assert_eq!(s.run(c.stop(&s, &mut p)), Err(Error::Gone));
    assert_eq!(s.run(c.recover(&s, &mut p)), Err(Error::Gone));
    assert!(c.active(ticket));
    assert_eq!(p.vote, Vote::Dma);
    s.run(c.isolated(&s, &mut p)).unwrap();
    assert!(!c.active(ticket));
    assert_eq!(p.vote, Vote::Off);
    assert_eq!(c.state(), State::Gone);
}
#[test]
fn reject_alias_and_out_of_range_mapping_before_writes() {
    let s = world();
    let high = HostDma::new([0; 32], BusAddr(0xffff_fff0));
    assert!(matches!(
        Controller::new(s.mmio(), cfg(), [high]),
        Err(Error::Invalid(Invalid::Buffer(blit::Error::Mapping)))
    ));
    let mut invalid = cfg();
    invalid.timeouts.frame.poll = us(0);
    assert!(matches!(
        Controller::new(s.mmio(), invalid, buffers(&s)),
        Err(Error::Invalid(Invalid::Bound))
    ));
    let (mut c, mut p) = bring_up(&s);
    let mark = s.records().len();
    let mut work = basic();
    work.history[0] = work.current;
    assert_eq!(
        c.submit(&s, work),
        Err(Invalid::Buffer(blit::Error::Overlap).into())
    );
    work = basic();
    work.current.offset = 1;
    assert!(matches!(
        c.submit(&s, work),
        Err(Error::Invalid(Invalid::Buffer(_)))
    ));
    work = basic();
    work.height = 2048;
    assert_eq!(c.submit(&s, work), Err(Invalid::Size.into()));
    assert_eq!(s.records().len(), mark);
    s.run(c.stop(&s, &mut p)).unwrap();
}
