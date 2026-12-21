//! Reset, stalls, error reporting and DMA lease lifetime.
use qcom_ope::{Config, Frame};
use qcom_ope_model::{ModelConfig, OpeModel};
use sim::DMA_BASE;
mod common;
use common::{buffers, copy, world};

use hw::{
    Bound,
    time::{ms, us},
};
use qcom_ope::{Controller, Error, Fault, Invalid, State, Unsupported, Wait, Work, regs as r};
use qcom_ope_model::Fault as Injection;
use sim::Sim;

#[test]
fn both_versions_and_a_clean_shutdown() {
    for version in [r::V100, r::V110] {
        let s = Sim::new(
            OpeModel::new(ModelConfig {
                version,
                ..ModelConfig::default()
            }),
            DMA_BASE,
        );
        let (input, output) = buffers(&s);
        let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
        assert_eq!(c.state(), State::Attached);
        assert_eq!(c.poll(&s), Err(Invalid::State.into()));
        s.run(c.start(&s)).unwrap();
        let v = c.versions().unwrap();
        assert_eq!(
            (v.top, v.read, v.write),
            (version, 0x0005_0000, 0x2001_0000)
        );
        s.with_device(|m, _| {
            assert_eq!(m.word(r::TOP_DEBUG_CFG), 1);
            assert_eq!(m.word(r::TOP_MASK), 15);
            assert_eq!(m.word(r::RD_MASK), 0x0003_0001);
            assert_eq!(m.word(r::WR_MASK), 0xd000_0000);
            assert_eq!(m.resets(), 1);
        });
        assert!(!s.irq_asserted());
        s.run(c.stop(&s)).unwrap();
        s.run(c.stop(&s)).unwrap();
        assert_eq!(c.state(), State::Stopped);
        s.with_device(|m, _| {
            assert_eq!(m.word(r::TOP_MASK), 0);
            assert_eq!(m.word(r::RD_MASK), 0);
            assert_eq!(m.word(r::WR_MASK), 0);
            assert_eq!(m.resets(), 2);
        });
    }
}

#[test]
fn wrong_identity_bad_poll_and_ignored_mask_write() {
    let s = Sim::new(
        OpeModel::new(ModelConfig {
            version: 0x33,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let (input, output) = buffers(&s);
    let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
    assert_eq!(s.run(c.start(&s)), Err(Unsupported::Version(0x33).into()));
    assert_eq!(s.with_device(|m, _| m.resets()), 0);
    let s = world();
    let (input, output) = buffers(&s);
    let mut cfg = Config::default();
    cfg.timeouts.read = Bound::new(ms(1), ms(0));
    assert!(matches!(
        Controller::new(s.mmio(), input, output, cfg),
        Err(Error::Invalid(Invalid::Interval))
    ));
    let (input, output) = buffers(&s);
    let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
    s.with_device(|m, _| m.inject(Injection::Discard));
    assert_eq!(s.run(c.start(&s)), Err(Fault::Mask(0).into()));
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.state(), State::Running);
}

#[test]
fn stale_reset_cancellation_and_both_watchdogs() {
    for (fault, waiting, stage) in [
        (Injection::TopStuck, Wait::Top, State::TopReset),
        (Injection::ReadStuck, Wait::Read, State::ReadReset),
    ] {
        let s = world();
        let (input, output) = buffers(&s);
        let mut cfg = Config::default();
        cfg.timeouts.top = Bound::new(ms(3), us(100));
        cfg.timeouts.read = cfg.timeouts.top;
        let mut c = Controller::new(s.mmio(), input, output, cfg).unwrap();
        s.with_device(|m, _| {
            m.inject(Injection::Status([1, 1, 0, 0]));
            m.inject(fault);
        });
        assert!(s.run_within(us(800), c.start(&s)).is_none());
        assert_eq!(c.state(), stage);
        let err = s.run_within(ms(8), c.recover(&s)).unwrap().unwrap_err();
        assert!(matches!(err,Error::Timeout{waiting_for,..}if waiting_for==waiting));
        assert_eq!(c.state(), State::Failed);
        s.with_device(|m, _| m.inject(Injection::Recover));
        s.run(c.recover(&s)).unwrap();
        assert!(s.run_within(us(50), c.stop(&s)).is_none());
        s.run(c.stop(&s)).unwrap();
    }
}

#[test]
fn direct_transfer_needs_fetch_and_write_before_release() {
    let s = world();
    let (input, output) = buffers(&s);
    let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
    s.run(c.start(&s)).unwrap();
    c.write_input(0, &[41; 16]).unwrap();
    let h = c.irq_handle();
    let j = c.submit(&s, Frame::new(&[copy()])).unwrap();
    assert!(!j.dispatched());
    assert_eq!(
        c.submit(&s, Frame::new(&[copy()])),
        Err(Invalid::Busy.into())
    );
    assert_eq!(c.write_input(0, &[1]), Err(Invalid::Busy.into()));
    assert_eq!(
        c.read_output(&s, j, 0, &mut [0; 1]),
        Err(Invalid::Busy.into())
    );
    assert_eq!(c.release(j), Err(Invalid::Busy.into()));
    s.with_device(|m, _| m.inject(Injection::Status([4, 0, 0, 0])));
    assert!(s.irq_asserted());
    c.on_irq(&s, h.take_irq()).unwrap();
    assert!(!s.irq_asserted());
    assert!(!c.completed(j).unwrap());
    s.advance(ms(1));
    assert!(s.irq_asserted());
    c.on_irq(&s, h.take_irq()).unwrap();
    assert!(c.completed(j).unwrap());
    assert_eq!(c.output(&s, j).unwrap().len, 512);
    assert_eq!(
        c.read_output(&s, j, usize::MAX, &mut [0; 8]),
        Err(Invalid::Buffer.into())
    );
    let mut data = [0; 16];
    c.read_output(&s, j, 0, &mut data).unwrap();
    assert_eq!(data, [41; 16]);
    c.release(j).unwrap();
    assert_eq!(c.completed(j), Err(Invalid::Job.into()));
    assert_eq!(c.write_input(253, &[0; 4]), Err(Invalid::Buffer.into()));
    let j2 = c.submit(&s, Frame::new(&[copy()])).unwrap();
    assert!(j2.serial() > j.serial());
    assert_eq!(c.release(j), Err(Invalid::Job.into()));
}

#[test]
fn transfer_stall_preserves_lease_until_reset() {
    let s = world();
    let (input, output) = buffers(&s);
    let mut cfg = Config::default();
    cfg.timeouts.stripe = Bound::new(ms(2), us(200));
    let mut c = Controller::new(s.mmio(), input, output, cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Stall));
    let j = c.submit(&s, Frame::new(&[copy()])).unwrap();
    assert!(matches!(
        s.run_within(ms(3), c.wait(&s, j)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Stripe,
            ..
        }))
    ));
    assert_eq!(c.job(), Some(j));
    assert_eq!(c.release(j), Err(Invalid::Busy.into()));
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.job(), None);
    assert_eq!(c.release(j), Err(Invalid::Job.into()));
    let new = c.submit(&s, Frame::new(&[copy()])).unwrap();
    s.run(c.wait(&s, new)).unwrap();
    assert!(new.serial() > j.serial());
}

#[test]
fn violations_override_success_and_capture_diagnostics() {
    let s = world();
    let (input, output) = buffers(&s);
    let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
    s.run(c.start(&s)).unwrap();
    let j = c.submit(&s, Frame::new(&[copy()])).unwrap();
    s.advance(ms(1));
    s.with_device(|m, _| {
        m.inject(Injection::Processor(31, u32::MAX));
        m.inject(Injection::Size(0xc0));
        m.inject(Injection::Status([0, 0x1000, 0, 9]));
    });
    assert_eq!(c.poll(&s), Err(Fault::Top(1 << 31).into()));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.completed(j), Err(Invalid::State.into()));
    let irq = c.last_fault().unwrap();
    assert_eq!(irq.processors[31], u32::MAX);
    assert_eq!((irq.size_fault, irq.write1), (0xc0, 9));
    assert_eq!(irq.top.0 & 6, 6);
    assert!(!s.irq_asserted());
    s.run(c.recover(&s)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Size(4)));
    assert_eq!(c.poll(&s), Err(Fault::Write(1 << 31).into()));
    s.run(c.recover(&s)).unwrap();
    s.with_device(|m, _| m.unmap_all());
    let j = c.submit(&s, Frame::new(&[copy()])).unwrap();
    assert_eq!(s.run(c.wait(&s, j)), Err(Fault::Read(1 << 16).into()));
}

#[test]
fn rejected_publication_and_cdm_abort_do_not_release_live_dma() {
    let s = world();
    let (input, output) = buffers(&s);
    let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
    s.run(c.start(&s)).unwrap();
    let stripes = [copy()];
    let work = Frame::new(&stripes).group(1, 0);
    let mut words = [0; 256];
    let refusal = c
        .submit_cdm(&s, work, &mut words, |_| Err::<(), _>(31))
        .unwrap();
    assert_eq!(refusal, Err(31));
    assert_eq!(c.job(), None);
    let (job, ()) = c
        .submit_cdm(&s, work, &mut words, |_| Ok::<_, ()>(()))
        .unwrap()
        .unwrap();
    assert!(job.dispatched());
    assert_eq!(s.run(c.wait(&s, job)), Err(Invalid::Dispatch.into()));
    assert_eq!(s.run(c.stop(&s)), Err(Invalid::Dispatch.into()));
    assert_eq!(s.run(c.recover(&s)), Err(Invalid::Dispatch.into()));
    s.with_device(|m, _| m.inject(Injection::Status([6, 2, 0x101, 0])));
    c.poll(&s).unwrap();
    assert!(!c.completed(job).unwrap());
    c.abort_cdm(&s, job).unwrap();
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.finish_cdm(&s, job), Err(Invalid::Job.into()));
    s.run(c.recover(&s)).unwrap();
    let (new, ()) = c
        .submit_cdm(&s, Work::Batch(&[Frame::new(&stripes)]), &mut words, |_| {
            Ok::<_, ()>(())
        })
        .unwrap()
        .unwrap();
    assert_eq!(c.finish_cdm(&s, job), Err(Invalid::Job.into()));
    s.with_device(|m, _| m.inject(Injection::Status([0, 1 << 17, 0, 0])));
    assert_eq!(c.finish_cdm(&s, new), Err(Fault::Read(1 << 17).into()));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn removal_is_terminal() {
    let s = world();
    let (input, output) = buffers(&s);
    let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.submit(&s, Frame::new(&[copy()])), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
    assert_eq!(s.run(c.recover(&s)), Err(Error::Gone));
}

#[test]
fn registered_dma_still_requires_translation_in_each_direction() {
    for (blocked, fault) in [
        (sim::DmaAccess::Read, Fault::Read(1 << 16)),
        (sim::DmaAccess::Write, Fault::Write(1 << 30)),
    ] {
        let s = world();
        let (input, output) = buffers(&s);
        let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
        s.run(c.start(&s)).unwrap();
        s.with_bus(|b| b.set_dma_route(move |span, access| (access != blocked).then_some(span)));
        let j = c.submit(&s, Frame::new(&[copy()])).unwrap();
        assert_eq!(s.run(c.wait(&s, j)), Err(fault.into()));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.completed(j), Err(Invalid::State.into()));
        s.run(c.recover(&s)).unwrap();
        s.with_bus(sim::Bus::clear_dma_route);
        let j = c.submit(&s, Frame::new(&[copy()])).unwrap();
        s.run(c.wait(&s, j)).unwrap();
        c.release(j).unwrap();
        s.run(c.stop(&s)).unwrap();
    }
}
