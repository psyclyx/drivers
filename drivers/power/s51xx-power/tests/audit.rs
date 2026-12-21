//! Exynos GPIO interrupts and surprise removal.
use exynos_pinctrl::{Controller as Bank, Group, Pin, regs};
use exynos_pinctrl_model::PinModel;
use gpio::Line;
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use s51xx_power::{
    Boot, Config, Controller, Error, Event, Flags, Operation, Pins, Reset, Result, Signal, Source,
    Warm, Work,
};
use s51xx_power_model::ModelConfig;
use sim::Sim;

const GROUP: Group = Group::Peric0;
fn line(p: Signal) -> Line<Pin> {
    let index = p as u8;
    Line {
        pin: GROUP.pin(index / 4, index % 4).unwrap(),
        active_low: ModelConfig::default().line(p).active_low,
    }
}
fn pins() -> Pins<Pin> {
    Pins {
        power: line(Signal::Power),
        reset: line(Signal::Reset),
        active: line(Signal::Active),
        dump: line(Signal::Dump),
        wake: line(Signal::Wake),
        hold: line(Signal::Hold),
        peer_wake: line(Signal::PeerWake),
        peer_active: line(Signal::PeerActive),
        partial: Some(line(Signal::Partial)),
        warm: Some(Warm {
            request: line(Signal::Warm),
            ack: line(Signal::WarmAck),
            pmic: line(Signal::Pmic),
        }),
    }
}
async fn exercise(s: &Sim<PinModel>, mmio: impl Mmio) -> Result<()> {
    let mut pads = Bank::new(mmio, GROUP);
    let mut c = Controller::new(Config {
        flags: Flags::PMIC | Flags::DCXO,
        ..Config::new(pins())
    })?;
    let mut provider = async |_| Ok(());
    c.configure(&mut pads)?;
    c.start(s, &mut pads, &mut provider).await?;
    s.with_device(|m, _| {
        m.input(line(Signal::PeerWake).pin, true);
        m.input(line(Signal::PeerActive).pin, true);
        m.input(line(Signal::WarmAck).pin, false);
    });
    c.apply(s, &mut pads, &mut provider, Operation::Boot(Boot::Normal))
        .await?;
    c.online(s, &pads)?;
    let route = c.irq_handle(Source::Wake).unwrap();
    assert_eq!(route.arm(&mut pads)?, None);
    s.with_device(|m, _| m.input(route.pin(), false));
    assert!(s.irq_asserted());
    let signal = route.mask(&mut pads)?;
    assert!(!s.irq_asserted());
    assert_eq!(signal, route.take_irq(&pads)?);
    assert_eq!(c.on_irq(s, signal)?, Event::Link(Work::Sleep));
    assert!(c.idle(s, &mut pads, &mut provider, || false).await?);
    assert!(c.request_wake(&mut pads)?);
    s.with_device(|m, _| m.input(route.pin(), true));
    let fresh = c.irq_handle(Source::Wake).unwrap();
    let signal = fresh.arm(&mut pads)?.unwrap();
    assert!(!s.irq_asserted());
    assert_eq!(c.on_irq(s, signal)?, Event::Link(Work::Wake));
    c.apply(s, &mut pads, &mut provider, Operation::Wake)
        .await?;
    let active = c.irq_handle(Source::Active).unwrap();
    assert_eq!(active.arm(&mut pads)?, None);
    s.with_device(|m, _| m.input(active.pin(), false));
    assert!(s.irq_asserted());
    s.with_device(|m, _| m.input(active.pin(), true));
    // The latch identifies the drop even with PHONE_ACTIVE high again.
    let restored = active.mask(&mut pads)?;
    assert_eq!(c.on_irq(s, restored)?, Event::Crash);
    c.apply(s, &mut pads, &mut provider, Operation::Reset(Reset::Warm))
        .await?;
    c.stop(s, &mut pads, &mut provider).await
}

#[test]
fn interrupt_registers_and_ordering() {
    let s = Sim::new(PinModel::new(GROUP), sim::DMA_BASE);
    s.run(exercise(&s, s.mmio())).unwrap();
    assert_eq!(audit::fences(&s.records(), regs::PINCTRL).next(), None);
    assert_eq!(audit::sync(&s.records(), regs::PINCTRL).next(), None);
}
#[test]
fn surprise_removal_at_every_access() {
    let run = |n| {
        let s = Sim::new(PinModel::new(GROUP), sim::DMA_BASE);
        let plan = Removal::after(n);
        let m = Faulty::new(s.mmio(), &plan);
        let result = s.run_within(ms(1500), exercise(&s, m)).expect("bounded");
        if plan.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "access {n}");
        } else {
            result.unwrap();
        }
        plan.accesses()
    };
    let accesses = run(u64::MAX);
    println!("{accesses} GPIO accesses");
    assert!(accesses > 100);
    for n in 0..=accesses {
        run(n);
    }
}
