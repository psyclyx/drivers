//! Irreversible IRQ and queue acknowledgement boundaries.
mod common;
use cirrus_dsp_model::{Fault as DropFault, PauseAfter};
use common::{Files, inject, reg};
use cs40l26::{Effect, Error, Event, Fault, Invalid, State, Wave, irq, regs};
use cs40l26_model::{
    Fault as Inject,
    image::{MBOX, x},
};
use hw::exec::step;
const EFFECT: Effect = Effect {
    wave: Wave::Rom(4),
    duration_ms: 50,
    inverted: false,
};

#[test]
fn every_partial_irq_acknowledgement_blocks_new_effects() {
    let mut f = Files::app();
    for at in 1..48 {
        let (s, mut io, mut c) = f.run();
        s.run(c.play(&mut io, &s, EFFECT)).unwrap();
        inject(&s, Inject::Irq(1 << 22, irq::VBST));
        inject(&s, Inject::Event(0x0100_0000));
        assert!(s.irq_asserted());
        let mut gate = PauseAfter::new(io, at);
        let result = step(core::pin::pin!(c.service_irq(&mut gate, &s)));
        if let core::task::Poll::Ready(done) = result {
            let report = done.unwrap().unwrap();
            assert_eq!(report.event, Some(Event::Triggered));
            assert!(report.more);
            assert_eq!(gate.transfers() + 1, at);
            assert!(!s.irq_asserted());
            assert_eq!(c.state(), State::Playing);
            println!("IRQ transfers {}", gate.transfers());
            let mut io = gate.into_inner();
            let report = s.run(c.service_irq(&mut io, &s)).unwrap().unwrap();
            assert_eq!(report.event, Some(Event::Complete));
            assert!(!report.more);
            assert_eq!(c.state(), State::Ready);
            return;
        }
        assert_eq!(gate.transfers(), at);
        if at <= 5 {
            assert_eq!(gate.writes(), 0);
            assert_eq!(c.state(), State::Playing);
            assert!(s.run(c.service_irq(&mut gate, &s)).unwrap().is_some());
        } else {
            assert_eq!(c.state(), State::Starting);
            assert_eq!(
                s.run(c.next_event(&mut gate, &s)),
                Err(Invalid::State.into())
            );
            assert_eq!(
                s.run(c.service_irq(&mut gate, &s)),
                Err(Invalid::State.into())
            );
            assert_eq!(gate.transfers(), at);
            c.after_reset(&s);
            assert_eq!(c.state(), State::Reset);
            assert!(c.firmware().is_none());
        }
    }
    panic!("release did not finish")
}

#[test]
fn read_pointer_must_be_verified_before_tracking_the_event() {
    let mut f = Files::app();
    for irq in [false, true] {
        let (s, mut io, mut c) = f.run();
        inject(&s, Inject::Event(0x0100_0000));
        let pointer = x(MBOX, 3);
        let previous = reg(&s, pointer);
        inject(&s, Inject::Drop(pointer));
        let err = if irq {
            s.run(c.service_irq(&mut io, &s)).unwrap_err()
        } else {
            s.run(c.next_event(&mut io, &s)).unwrap_err()
        };
        assert_eq!(err, Error::Device(Fault::Readback(pointer.offset)));
        assert_eq!(reg(&s, pointer), previous);
        assert_eq!(c.state(), State::Failed);
        assert_eq!(s.run(c.next_event(&mut io, &s)), Err(Invalid::State.into()));
    }
}

#[test]
fn polling_cannot_repeat_a_consumed_event_after_cancellation() {
    let mut f = Files::app();
    let (s, io, mut c) = f.run();
    inject(&s, Inject::Event(0x0100_0000));
    let previous = reg(&s, x(MBOX, 3));
    let mut gate = PauseAfter::write(io, 1);
    assert!(step(core::pin::pin!(c.next_event(&mut gate, &s))).is_pending());
    assert_ne!(reg(&s, x(MBOX, 3)), previous);
    assert_eq!(c.state(), State::Starting);
    assert_eq!(
        s.run(c.next_event(&mut gate, &s)),
        Err(Invalid::State.into())
    );
    assert_eq!(gate.writes(), 1);
}

#[test]
fn a_stuck_release_strobe_fails_the_controller() {
    let mut f = Files::app();
    let (s, mut io, mut c) = f.run();
    inject(&s, Inject::Irq(1 << 22, 0));
    let r = regs::ERROR_RELEASE;
    s.with_device(|m, _| m.device.mem.inject(DropFault::DropAfter(r, 2)));
    assert_eq!(
        s.run(c.service_irq(&mut io, &s)),
        Err(Error::Device(Fault::Readback(r.offset)))
    );
    assert_eq!(reg(&s, r) & 4, 4);
    assert_eq!(c.state(), State::Failed);
    assert_eq!(
        s.run(c.play(&mut io, &s, EFFECT)),
        Err(Invalid::State.into())
    );
}

#[test]
fn removal_while_releasing_protection_and_draining_the_queue() {
    use cirrus_dsp_model::mapped::{Mapped, sweep};
    let mut f = Files::app();
    let accesses = sweep(regs::CS40L26, |plan| {
        let (s, mut io, mut c) = f.run();
        s.run(c.play(&mut io, &s, EFFECT)).unwrap();
        inject(
            &s,
            Inject::Irq(irq::PROTECTION | irq::WAKE_ANY, irq::VP | irq::VBST),
        );
        inject(&s, Inject::Event(0x0100_0000));
        let mut bus = Mapped::<_, cs40l26::error::Vocab>::new(probe::Faulty::new(s.mmio(), plan));
        let result = s
            .run_within(hw::time::ms(10), async {
                let first = c.service_irq(&mut bus, &s).await?.unwrap();
                assert!(first.more);
                let second = c.service_irq(&mut bus, &s).await?.unwrap();
                assert_eq!(second.event, Some(Event::Complete));
                Ok::<(), Error>(())
            })
            .unwrap();
        (s, result)
    });
    println!("IRQ registers {accesses}");
    assert!(accesses > 36);
}

#[test]
fn stale_completions_and_notifications_never_settle_the_next_effect() {
    use hw::{
        Bound,
        time::{ms, us},
    };
    let mut f = Files::app();
    let (s, mut io, mut c) = f.run();
    let wait = Bound::new(ms(4), us(20));
    inject(&s, Inject::Event(0x0100_0000));
    assert_eq!(
        s.run(c.play(&mut io, &s, EFFECT)),
        Err(Invalid::Pending.into())
    );
    assert!(c.pending_events());
    assert_eq!(c.playing(), None);
    let mut events = Vec::new();
    s.run(c.wait(&mut io, &s, wait, |e| events.push(e)))
        .unwrap();
    assert_eq!(events, [Event::Complete]);
    assert!(!c.pending_events());

    // The old IRQ latch is still set but its queue is empty.
    s.run(c.play(&mut io, &s, EFFECT)).unwrap();
    inject(&s, Inject::Event(0x0100_0000));
    inject(&s, Inject::Event(0x0100_0000));
    inject(&s, Inject::Event(0x0d00_0003));
    for event in [Event::Triggered, Event::Complete] {
        let report = s.run(c.service_irq(&mut io, &s)).unwrap().unwrap();
        assert_eq!(report.event, Some(event));
        assert!(report.more);
    }
    assert_eq!(c.state(), State::Ready);
    assert!(!s.irq_asserted());
    assert!(c.pending_events());
    assert_eq!(
        s.run(c.play(&mut io, &s, EFFECT)),
        Err(Invalid::Pending.into())
    );
    events.clear();
    s.run(c.wait(&mut io, &s, wait, |e| events.push(e)))
        .unwrap();
    assert_eq!(events, [Event::Complete, Event::Watermark(3)]);
    s.run(c.play(&mut io, &s, EFFECT)).unwrap();
    assert_eq!(s.run(c.next_event(&mut io, &s)), Ok(Some(Event::Triggered)));
    assert_eq!(c.state(), State::Playing);
}

#[test]
fn prior_calibration_completion_requires_draining_first() {
    use cs40l26::Calibration;
    let mut f = Files::new(cirrus_dsp::Algorithm {
        id: cs40l26::wire::CALIBRATION,
        version: 0x0001_0123,
        ..cs40l26_model::image::ROOT
    });
    let (s, mut io, mut c) = f.run();
    let job = Calibration::Resistance;
    inject(&s, Inject::Event(0x0700_0022));
    assert_eq!(
        s.run(c.calibrate(&mut io, &s, job)),
        Err(Invalid::Pending.into())
    );
    assert_eq!(s.run(c.next_event(&mut io, &s)), Ok(Some(Event::Done(job))));
    s.run(c.calibrate(&mut io, &s, job)).unwrap();
    assert_eq!(
        s.run(c.next_event(&mut io, &s)),
        Ok(Some(Event::Started(job)))
    );
    assert_eq!(c.state(), State::Calibrating);
    assert_eq!(s.run(c.next_event(&mut io, &s)), Ok(Some(Event::Done(job))));
    assert_eq!(c.state(), State::Ready);
}

#[test]
fn dropped_latch_clear_reasserts_without_repeating_consumed_message() {
    let mut f = Files::app();
    let (s, mut io, mut c) = f.run();
    inject(&s, Inject::Event(0x0d00_0004));
    inject(&s, Inject::Drop(regs::IRQ1_EINT_1));
    let first = s.run(c.service_irq(&mut io, &s)).unwrap().unwrap();
    assert_eq!(first.event, Some(Event::Watermark(4)));
    assert!(s.irq_asserted());
    let second = s.run(c.service_irq(&mut io, &s)).unwrap().unwrap();
    assert_eq!(second.active[0], irq::MAILBOX);
    assert_eq!(second.event, None);
    assert!(!s.irq_asserted());
}

#[test]
fn pending_event_without_an_irq_blocks_power_loss() {
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    inject(&s, Inject::Event(0x0d00_0001));
    inject(&s, Inject::Event(0x0100_0011));
    let report = s.run(c.service_irq(&mut io, &s)).unwrap().unwrap();
    assert_eq!(report.event, Some(Event::Watermark(1)));
    assert!(report.more);
    assert!(!s.irq_asserted());
    assert_eq!(s.run(c.suspend(&mut io, &s)), Err(Invalid::Pending.into()));
    assert_eq!(s.run(c.shutdown(&mut io, &s)), Err(Invalid::Pending.into()));
    assert_eq!(c.state(), State::Ready);
    let next = s.run(c.service_irq(&mut io, &s)).unwrap().unwrap();
    assert_eq!(next.event, Some(Event::GpioTriggered));
    assert_eq!(s.run(c.suspend(&mut io, &s)), Err(Invalid::State.into()));
    inject(&s, Inject::Event(0x0100_0001));
    assert_eq!(
        s.run(c.service_irq(&mut io, &s)).unwrap().unwrap().event,
        Some(Event::GpioComplete)
    );
    s.run(c.suspend(&mut io, &s)).unwrap();
    s.run(c.shutdown(&mut io, &s)).unwrap();
}

#[test]
fn stale_asp_trigger_cannot_release_a_new_clock_handoff() {
    use cs40l26_model::STREAM;
    for irq in [true, false] {
        let mut files = Files::app();
        let (s, mut io, mut c) = files.run();
        let old = reg(&s, regs::REFCLK_INPUT);
        if !irq {
            inject(&s, Inject::Event(0x0d00_0002));
        }
        inject(&s, Inject::Event(0x0100_0012));
        if !irq {
            assert!(s.run(c.service_irq(&mut io, &s)).unwrap().unwrap().more);
        }
        assert_eq!(s.irq_asserted(), irq);
        inject(&s, Inject::NoStream);
        let mut observed = Vec::new();
        let result = s.run(c.start_stream(&mut io, &s, STREAM, |event| observed.push(event)));
        assert!(
            matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: cs40l26::Wait::Asp,
                    ..
                })
            ),
            "{result:?}"
        );
        assert_eq!(observed, [Event::AspTriggered]);
        assert_eq!(reg(&s, regs::REFCLK_INPUT), old);
        assert_eq!(reg(&s, regs::ASP_ENABLES1), 0);
        assert_eq!(c.state(), State::Failed);
    }
}

#[test]
fn stale_gpio_start_prevents_stream_programming() {
    use cs40l26_model::STREAM;
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    inject(&s, Inject::Event(0x0100_0011));
    let n = s.with_device(|d, _| d.device.commands.len());
    let mut events = Vec::new();
    assert_eq!(
        s.run(c.start_stream(&mut io, &s, STREAM, |e| events.push(e))),
        Err(Invalid::State.into())
    );
    assert_eq!(events, [Event::GpioTriggered]);
    assert!(c.gpio_playing());
    assert_eq!(s.with_device(|d, _| d.device.commands.len()), n);
    inject(&s, Inject::Event(0x0100_0001));
    assert_eq!(
        s.run(c.next_event(&mut io, &s)),
        Ok(Some(Event::GpioComplete))
    );
    s.run(c.start_stream(&mut io, &s, STREAM, |e| events.push(e)))
        .unwrap();
    assert_eq!(events, [Event::GpioTriggered, Event::AspTriggered]);
    s.run(c.stop_stream(&mut io, &s)).unwrap();
}
