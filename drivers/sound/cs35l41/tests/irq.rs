//! IRQ ownership, shared lines and interrupted protection recovery.
mod common;
use cirrus_dsp_model::{Fault as DropFault, PauseAfter};
use common::{bring_up, reg};
use cs35l41::{Error, Fault, Invalid, Output, State, irq, regs};
use cs35l41_model::{Fault as Inject, LEVEL};
use hw::exec::step;

#[test]
fn masked_unknown_sources_stay_latched_without_storming_the_parent() {
    let (s, mut io, mut c) = bring_up();
    assert_eq!(irq::trigger(2), Some(gpio::Trigger::Low));
    assert_eq!(irq::trigger(4), Some(gpio::Trigger::Low));
    assert_eq!(irq::trigger(5), Some(gpio::Trigger::High));
    assert_eq!(irq::trigger(3), None);
    let unknown = 1 << 16;
    assert_eq!(reg(&s, regs::IRQ1_MASK1) & unknown, 0);
    s.with_device(|m, _| {
        m.device.inject(Inject::Protection(unknown));
        m.device.inject(Inject::Event(0x0166));
    });
    let report = s.run(c.service_irq(&mut io, &s)).unwrap().unwrap();
    assert_eq!(report.unhandled(), [unknown, 0, 0, 0]);
    assert_eq!(report.event, Some(irq::Event::Speaker(1)));
    assert_eq!(reg(&s, regs::IRQ1_STATUS1) & unknown, unknown);
    assert_eq!(reg(&s, regs::IRQ1_MASK1) & unknown, unknown);
    assert!(!s.irq_asserted());
    assert_eq!(s.run(c.service_irq(&mut io, &s)), Ok(None));
    s.with_device(|m, _| m.device.inject(Inject::Protection(irq::TEMP_ERR)));
    let report = s.run(c.service_irq(&mut io, &s)).unwrap().unwrap();
    assert_eq!(report.unhandled(), [0; 4]);
    assert_eq!(report.protection(), irq::TEMP_ERR);
    assert!(!s.irq_asserted());
}

#[test]
fn every_ambiguous_release_boundary_excludes_playback_until_reset() {
    for at in 1..80 {
        let (s, mut io, mut c) = bring_up();
        s.run(c.play(&mut io, &s, Output::Direct, LEVEL)).unwrap();
        s.with_device(|m, _| {
            m.device
                .inject(Inject::Protection(irq::BST_OVP | irq::AMP_SHORT));
            m.device.inject(Inject::Event(0x0466));
        });
        let mut gate = PauseAfter::new(io, at);
        let result = step(core::pin::pin!(c.service_irq(&mut gate, &s)));
        if let core::task::Poll::Ready(done) = result {
            let report = done.unwrap().unwrap();
            assert_eq!(report.event, Some(irq::Event::Speaker(4)));
            assert_eq!(gate.transfers() + 1, at);
            assert!(!s.irq_asserted());
            assert!(!s.with_device(|m, _| m.device.audible()));
            assert_eq!(c.state(), State::Running);
            println!("IRQ transfers {}", gate.transfers());
            return;
        }
        assert_eq!(gate.transfers(), at);
        if at <= 8 {
            assert_eq!(gate.writes(), 0);
            assert_eq!(c.state(), State::Running);
            assert!(s.run(c.service_irq(&mut gate, &s)).unwrap().is_some());
        } else {
            assert_eq!(c.state(), State::Starting);
            assert_eq!(
                s.run(c.mute(&mut gate, &s, false)),
                Err(Invalid::State.into())
            );
            assert_eq!(
                s.run(c.service_irq(&mut gate, &s)),
                Err(Invalid::State.into())
            );
            assert_eq!(gate.transfers(), at);
            c.after_reset(&s);
            assert_eq!(c.state(), State::Reset);
            assert!(c.stream().is_none());
        }
    }
    panic!("release did not finish")
}

#[test]
fn lost_boost_mask_and_release_writes_require_cold_recovery() {
    for (source, target, skip) in [
        (irq::BST_SHORT, regs::PWR_CTRL2, 0),
        (irq::BST_SHORT, regs::PWR_CTRL2, 1),
        (irq::BST_SHORT, regs::PROTECT_REL_ERR_IGN, 2),
        (1 << 16, regs::IRQ1_MASK1, 0),
        ((1 << 16) | irq::BST_SHORT, regs::IRQ1_MASK1, 0),
    ] {
        let (s, mut io, mut c) = bring_up();
        s.run(c.play(&mut io, &s, Output::Direct, LEVEL)).unwrap();
        s.with_device(|m, _| {
            m.device.inject(Inject::Protection(source));
            m.device.mem.inject(DropFault::DropAfter(target, skip));
        });
        assert_eq!(
            s.run(c.service_irq(&mut io, &s)),
            Err(Error::Device(Fault::Readback(target.offset)))
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(
            s.run(c.mute(&mut io, &s, false)),
            Err(Invalid::State.into())
        );
        if source & irq::BST_SHORT != 0 {
            assert!(!s.with_device(|m, _| m.device.audible()));
        }
    }
}

#[test]
fn removal_while_releasing_protection() {
    use cirrus_dsp_model::mapped::{Mapped, sweep};
    let accesses = sweep(regs::CS35L41, |plan| {
        let (s, mut io, mut c) = bring_up();
        s.run(c.play(&mut io, &s, Output::Direct, LEVEL)).unwrap();
        s.with_device(|m, _| {
            m.device
                .inject(Inject::Protection(irq::PROTECTION | 1 << 16));
            m.device.inject(Inject::Event(0x0166));
        });
        let mut bus = Mapped::<_, cs35l41::error::Vocab>::new(probe::Faulty::new(s.mmio(), plan));
        let result = s
            .run_within(hw::time::ms(10), c.service_irq(&mut bus, &s))
            .unwrap();
        (s, result.map(|r| assert!(r.is_some())))
    });
    println!("IRQ registers {accesses}");
    assert!(accesses > 40);
}
