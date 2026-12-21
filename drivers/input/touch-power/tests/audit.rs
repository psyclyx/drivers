//! Real TLMM and two-bank Exynos controller paths.
use exynos_pinctrl::{Controller as Exynos, Group, Mode as Pad};
use exynos_pinctrl_model::PinModel;
use gpio::{
    Bias, Interrupt, Line, Trigger,
    output::{Checked, Pair, Pin},
};
use hw::{
    Kind,
    error::BusError,
    time::{ms, us},
};
use probe::{Faulty, Removal, audit};
use qcom_tlmm::{Controller as Tlmm, Mode as QPad};
use qcom_tlmm_model::TlmmModel;
use regulator::FixedLevel;
use sim::{DMA_BASE, Sim};
use touch::power::{Mode, Platform};
use touch_power::{Config, Controller, Rail, Reset, Source};

fn kind(e: impl BusError) -> Kind {
    e.bus_kind()
}
fn run<G: Interrupt>(
    gpio: &mut G,
    irq: G::Pin,
    reset: G::Pin,
    mut read: impl FnMut(G::Pin) -> Result<bool, Kind>,
) -> Result<(), Kind>
where
    G::Pin: Eq,
    G::Error: BusError,
{
    let h = touch_power_model::clock();
    h.run_within(ms(1), async {
        let mut c = Controller::new(Config {
            irq: Line {
                pin: irq,
                active_low: true,
            },
            trigger: Trigger::Low,
            reset: Some(Reset {
                line: Line {
                    pin: reset,
                    active_low: true,
                },
                hold: us(3),
                settle: us(4),
            }),
            rails: [Rail {
                source: Source::Vote(1),
                on: us(2),
                off: us(1),
            }],
        })
        .map_err(kind)?;
        let mut power_bus = ();
        let mut levels = [FixedLevel(1)];
        let handle = c.irq_handle();
        let mut p = c
            .port(
                gpio,
                &mut levels,
                &mut power_bus,
                |_, _| Ok(()),
                async || Ok(()),
            )
            .map_err(kind)?;
        p.quiesce(&h).await.map_err(kind)?;
        p.supplies(&h, true).await.map_err(kind)?;
        p.select(Mode::Active).map_err(kind)?;
        p.reset(&h).await.map_err(kind)?;
        let active = p.enable().map_err(kind)?;
        assert_eq!(handle.sample(&mut read).map_err(kind)?, active);
        p.quiesce(&h).await.map_err(kind)?;
        p.select(Mode::Sleep).map_err(kind)?;
        p.select(Mode::Active).map_err(kind)?;
        p.enable().map_err(kind)?;
        p.quiesce(&h).await.map_err(kind)?;
        p.select(Mode::Released).map_err(kind)?;
        p.supplies(&h, false).await.map_err(kind)?;
        Ok(())
    })
    .unwrap()
}
fn exynos(plan: &Removal) -> Result<(), Kind> {
    let (attention_group, reset_group) = (Group::Alive, Group::Peric0);
    let p = attention_group.pin(0, 1).unwrap();
    let r = reset_group.pin(0, 0).unwrap();
    let irq = Sim::new(PinModel::new(attention_group), DMA_BASE);
    let reset = Sim::new(PinModel::new(reset_group), DMA_BASE);
    let m = Faulty::new(irq.mmio(), plan);
    let mut bank = Exynos::new(&m, attention_group);
    let mut out = Exynos::new(Faulty::new(reset.mmio(), plan), reset_group);
    bank.configure(p, Pad::Input, Bias::Up, 2).map_err(kind)?;
    out.configure(r, Pad::Output(true), Bias::None, 1)
        .map_err(kind)?;
    irq.with_device(|device, _| device.input(p, false));
    let sample = bank.irq_handle();
    let r = run(
        &mut Pair(&mut bank, &mut Checked(&mut out)),
        Pin::First(p),
        Pin::Second(r),
        |pin| {
            let Pin::First(p) = pin else { panic!() };
            sample.level(p).map_err(kind)
        },
    );
    for s in [&irq, &reset] {
        let records = s.records();
        assert_eq!(
            audit::fences(&records, exynos_pinctrl::regs::PINCTRL).next(),
            None
        );
        assert_eq!(
            audit::sync(&records, exynos_pinctrl::regs::PINCTRL).next(),
            None
        );
    }
    r
}
fn tlmm(plan: &Removal) -> Result<(), Kind> {
    let s = Sim::new(TlmmModel::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let mut bank = Tlmm::new(&m);
    let p = qcom_tlmm::Pin::new(1).unwrap();
    let r = qcom_tlmm::Pin::new(2).unwrap();
    bank.configure(p, QPad::Input, Bias::Up, 4).map_err(kind)?;
    bank.configure(r, QPad::Output(true), Bias::None, 2)
        .map_err(kind)?;
    s.with_device(|device, _| device.input(p, true));
    let sample = bank.irq_handle();
    let result = run(&mut Checked(&mut bank), p, r, |pin| {
        sample.level(pin).map_err(kind)
    });
    let records = s.records();
    assert_eq!(audit::fences(&records, qcom_tlmm::regs::TLMM).next(), None);
    assert_eq!(audit::sync(&records, qcom_tlmm::regs::TLMM).next(), None);
    result
}

#[test]
fn every_pin_access() {
    for (name, f) in [
        ("exynos", exynos as fn(&Removal) -> Result<(), Kind>),
        ("tlmm", tlmm),
    ] {
        let clean = Removal::after(u64::MAX);
        f(&clean).unwrap();
        let n = clean.accesses();
        println!("{name} {n} accesses");
        assert!(n > 24);
        for i in 0..=n {
            let removal = Removal::after(i);
            let result = f(&removal);
            assert_eq!(
                result,
                if removal.lost_reads() == 0 {
                    Ok(())
                } else {
                    Err(Kind::Gone)
                },
                "{name} i={i}"
            );
        }
    }
}

#[test]
fn dropped_mask_blocks_drain_and_supply_changes() {
    use probe::fault::DropWrites;
    use qcom_tlmm::regs::GPIO_INTR_CFG;
    use touch_power::{Delivery, State};
    let s = Sim::new(TlmmModel::default(), DMA_BASE);
    let pin = qcom_tlmm::Pin::new(0).unwrap();
    let mut c = Controller::new(Config {
        irq: Line {
            pin,
            active_low: true,
        },
        reset: None,
        rails: [],
        trigger: Trigger::Low,
    })
    .unwrap();
    let mut bank = Tlmm::new(s.mmio());
    bank.configure(pin, QPad::Input, Bias::Up, 4).unwrap();
    let mut bus = ();
    let mut votes = [FixedLevel(1); 0];
    {
        let mut port = c
            .port(
                &mut bank,
                &mut votes,
                &mut bus,
                |_, _| Ok(()),
                async || Ok(()),
            )
            .unwrap();
        s.run(port.quiesce(&s)).unwrap();
        s.run(port.supplies(&s, true)).unwrap();
        port.select(Mode::Active).unwrap();
        assert!(port.enable().unwrap());
    }
    assert!(s.irq_asserted());
    let mut drained = false;
    {
        let mut lost = Tlmm::new(Faulty::new(
            s.mmio(),
            DropWrites {
                offset: GPIO_INTR_CFG.offset,
            },
        ));
        let mut port = c
            .port(
                &mut lost,
                &mut votes,
                &mut bus,
                |_, _| Ok(()),
                async || {
                    drained = true;
                    Ok(())
                },
            )
            .unwrap();
        assert_eq!(s.run(port.quiesce(&s)).map_err(kind), Err(Kind::Device));
        assert!(port.select(Mode::Released).is_err());
        assert!(s.run(port.supplies(&s, false)).is_err());
    }
    assert!(s.irq_asserted());
    assert!(!drained);
    assert_eq!(c.delivery(), Delivery::Unknown);
    assert_eq!(c.state(), State::Powered);
    {
        let mut port = c
            .port(
                &mut bank,
                &mut votes,
                &mut bus,
                |_, _| Ok(()),
                async || {
                    drained = true;
                    Ok(())
                },
            )
            .unwrap();
        s.run(port.quiesce(&s)).unwrap();
        port.select(Mode::Released).unwrap();
        s.run(port.supplies(&s, false)).unwrap();
    }
    assert!(drained);
    assert!(!s.irq_asserted());
    assert_eq!(c.delivery(), Delivery::Masked);
    assert_eq!(c.state(), State::Off);
}

#[test]
fn checked_touch_lines_reject_lost_power_and_reset_writes() {
    use exynos_pinctrl::regs::DAT;
    use exynos_pinctrl_model::Injection;
    use touch::power::{Session, State};
    let group = Group::Peric0;
    let s = Sim::new(PinModel::new(group), DMA_BASE);
    let mut bank = Exynos::new(s.mmio(), group);
    let irq = group.pin(0, 0).unwrap();
    let gate = group.pin(0, 1).unwrap();
    let reset = group.pin(0, 2).unwrap();
    bank.configure(irq, Pad::Input, Bias::Up, 2).unwrap();
    bank.configure(gate, Pad::Output(false), Bias::None, 2)
        .unwrap();
    bank.configure(reset, Pad::Output(true), Bias::None, 2)
        .unwrap();
    let mut c = Controller::new(Config {
        irq: Line {
            pin: irq,
            active_low: true,
        },
        trigger: Trigger::Low,
        reset: Some(Reset {
            line: Line {
                pin: reset,
                active_low: true,
            },
            hold: us(3),
            settle: us(4),
        }),
        rails: [Rail {
            source: Source::Gate(Line {
                pin: gate,
                active_low: false,
            }),
            on: us(2),
            off: us(1),
        }],
    })
    .unwrap();
    let mut votes = [FixedLevel(1); 0];
    let mut bus = ();
    let mut checked = Checked(&mut bank);
    let mut port = c
        .port(
            &mut checked,
            &mut votes,
            &mut bus,
            |_, _| Ok(()),
            async || Ok(()),
        )
        .unwrap();
    let mut session = Session::new();
    let lose = || s.with_device(|d, _| d.inject(Injection::Ignore(DAT)));
    lose();
    assert_eq!(
        s.run(session.prepare(&s, &mut port)).map_err(kind),
        Err(Kind::Device)
    );
    assert_eq!(session.state(), State::Busy);
    s.run(session.stop(&s, &mut port)).unwrap();
    s.run(session.prepare(&s, &mut port)).unwrap();
    lose();
    assert_eq!(s.run(port.reset(&s)).map_err(kind), Err(Kind::Device));
    assert!(port.enable().is_err());
    assert!(port.select(Mode::Released).is_err());
    // Reassertion may repeat the same level immediately.
    // Interrupt the high-level reset pulse just before deassertion.
    assert!(s.run_within(us(1), port.reset(&s)).is_none());
    assert_eq!(s.with_device(|d, _| d.reg(DAT) & 4), 0);
    let t = s.now();
    s.run(port.reset(&s)).unwrap();
    assert_eq!(s.now().since(t), us(7));
    assert_eq!(s.with_device(|d, _| d.reg(DAT) & 6), 6);
    // Lose the release edge after a confirmed assertion. The failed
    // readback leaves the IRQ blocked even after the timed quiesce.
    {
        let mut pulse = core::pin::pin!(port.reset(&s));
        assert!(hw::exec::step(pulse.as_mut()).is_pending());
        lose();
        assert_eq!(s.run(pulse).map_err(kind), Err(Kind::Device));
    }
    assert_eq!(s.with_device(|d, _| d.reg(DAT) & 6), 2);
    let recovery = s.now();
    assert!(port.enable().is_err());
    assert!(s.run_within(us(3), port.quiesce(&s)).is_none());
    s.run(port.quiesce(&s)).unwrap();
    assert_eq!(s.now().since(recovery), us(4));
    assert!(port.enable().is_err());
    s.run(port.reset(&s)).unwrap();
    assert_eq!(s.with_device(|d, _| d.reg(DAT) & 6), 6);
    lose();
    assert_eq!(
        s.run(session.stop(&s, &mut port)).map_err(kind),
        Err(Kind::Device)
    );
    assert_eq!(session.state(), State::Busy);
    s.run(session.stop(&s, &mut port)).unwrap();
    assert_eq!(session.state(), State::Off);
    assert_eq!(s.with_device(|d, _| d.reg(DAT) & 6), 4);
}
