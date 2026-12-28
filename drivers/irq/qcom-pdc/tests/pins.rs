//! Triggers, routes, versions and deep sleep.
use hw::{Kind, Window, exec::step, time::s};
use proptest::prelude::*;
use qcom_pdc::{
    Config, Controller, Error, Invalid, Parent, Pin, State, Trigger,
    regs::{IRQ_CFG, VERSION_3_2},
};
use qcom_pdc_model::{Injection, Model, SPI, controller, pcie};
use sim::{DMA_BASE, Sim, SimMmio};
use std::pin::pin as pinned;

type Dut = Controller<Window<SimMmio<Model>>>;
const OLD: u32 = 0x3_0000;
const ALL: [Trigger; 5] = [
    Trigger::Low,
    Trigger::Falling,
    Trigger::High,
    Trigger::Rising,
    Trigger::Both,
];
fn world(version: u32) -> (Sim<Model>, Dut) {
    let sim = Sim::new(Model::new(version), DMA_BASE);
    let mut c = controller(sim.mmio());
    c.start(&sim).unwrap();
    (sim, c)
}
fn pin(i: u8) -> Pin {
    Config::SM8850.pin(i).unwrap()
}
fn pending(sim: &Sim<Model>) -> Vec<u32> {
    sim.with_device(|d, _| {
        assert_eq!(d.violations, [""; 0]);
        d.pending.iter().copied().collect()
    })
}
/// Set a pin up as the kernel would, with the parent masked.
fn setup(sim: &Sim<Model>, c: &mut Dut, pin: Pin, t: Trigger) {
    let change = c.configure(pin, t).unwrap();
    assert_eq!(change.parent, t.parent());
    if change.clear {
        sim.with_device(|d, _| d.pending.remove(&pin.intid()));
    }
    c.enable(pin, true).unwrap();
}

#[test]
fn routes() {
    for (i, intid) in [
        (0, 777),
        (37, 814),
        (40, 817),
        (61, 569),
        (129, 672),
        (142, 283),
        (162, 843),
        (179, 281),
    ] {
        assert_eq!(pin(i).intid(), intid, "pin {i}");
    }
    let without: Vec<u8> = (0..=u8::MAX)
        .filter(|i| Config::SM8850.pin(*i).is_none())
        .collect();
    let mut want = vec![38, 39, 55, 56, 57, 60, 81, 82, 83];
    want.extend(180..=255);
    assert_eq!(without, want);
}
#[test]
fn boot_turns_pins_off() {
    for v in [OLD, VERSION_3_2, 0x3_0300] {
        let (sim, c) = world(v);
        assert_eq!((c.version(), c.state()), (v, State::Ready));
        sim.with_device(|d, _| assert_eq!(d.forwarded(), [0; 0]));
    }
}
#[test]
fn every_trigger() {
    // Interrupts seen for: rise, fall. The level ones follow the signal.
    for v in [OLD, VERSION_3_2] {
        for t in ALL {
            let (sim, mut c) = world(v);
            let line = pin(61);
            // Start inactive.
            let idle = matches!(t, Trigger::Low | Trigger::Falling);
            sim.with_device(|d, _| d.drive(line, idle));
            setup(&sim, &mut c, line, t);
            assert_eq!(pending(&sim), [0; 0], "{t:?}");
            sim.with_device(|d, _| d.drive(line, !idle));
            assert_eq!(pending(&sim), [line.intid()], "{t:?}");
            if t.parent() == Parent::Edge {
                sim.with_device(|d, _| d.pending.clear());
            }
            sim.with_device(|d, _| d.drive(line, idle));
            let want: &[u32] = if t == Trigger::Both {
                &[line.intid()]
            } else {
                &[]
            };
            assert_eq!(pending(&sim), want, "{t:?} on its way back");
            c.enable(line, false).unwrap();
            sim.with_device(|d, _| {
                d.pending.clear();
                d.drive(line, !idle);
            });
            assert_eq!(pending(&sim), [0; 0], "{t:?} off");
        }
    }
}
#[test]
fn a_new_polarity_asks_for_a_clear() {
    let (sim, mut c) = world(VERSION_3_2);
    setup(&sim, &mut c, pin(5), Trigger::Rising);
    assert_eq!(pending(&sim), [0; 0]);
    let change = c.configure(pin(5), Trigger::Falling).unwrap();
    assert_eq!(pending(&sim), [pin(5).intid()], "the phantom");
    assert!(change.clear);
    assert!(!c.configure(pin(5), Trigger::Falling).unwrap().clear);
}
#[test]
fn neighbours_are_left_alone() {
    let (sim, mut c) = world(VERSION_3_2);
    let at = SPI + (pin(5).intid() as usize - 32) / 32 * 4;
    sim.with_device(|d, _| {
        d.poke(at, u32::MAX);
        d.poke(IRQ_CFG.offset + 20, 0x50);
    });
    setup(&sim, &mut c, pin(5), Trigger::Rising);
    sim.with_device(|d, _| {
        assert_eq!(d.register(at), !(1 << (pin(5).intid() % 32)));
        assert_eq!(d.register(IRQ_CFG.offset + 20), 0x5e);
    });
    setup(&sim, &mut c, pin(5), Trigger::High);
    sim.with_device(|d, _| assert_eq!(d.register(at), u32::MAX));
}
#[test]
fn deep_sleep() {
    for v in [OLD, VERSION_3_2] {
        let (sim, mut c) = world(v);
        setup(&sim, &mut c, pin(0), Trigger::Rising);
        setup(&sim, &mut c, pin(130), Trigger::Both);
        setup(&sim, &mut c, pin(131), Trigger::High);
        c.enable(pin(131), false).unwrap();
        sim.with_device(|d, _| d.forget());
        // The first attempt is dropped at once, the next one hangs.
        sim.with_device(|d, _| d.inject(Some(Injection::Stuck)));
        {
            let mut f = pinned!(c.restore(&sim));
            assert!(step(f.as_mut()).is_pending());
        }
        assert_eq!(
            c.enable(pin(0), true),
            Err(Error::Invalid(Invalid::State)),
            "half restored"
        );
        let r = sim.run_within(s(2), c.restore(&sim)).unwrap();
        assert_eq!(r.map_err(|e| e.kind()), Err(Kind::Timeout));
        sim.with_device(|d, _| d.inject(None));
        sim.run_within(s(2), c.restore(&sim)).unwrap().unwrap();
        sim.with_device(|d, _| {
            assert_eq!(d.forwarded(), [0, 130]);
            let types = [0, 130, 131].map(|i| d.register(IRQ_CFG.offset + 4 * i) & 7);
            assert_eq!(types, [6, 7, 4]);
        });
    }
}
#[test]
fn order_of_calls() {
    let sim = Sim::new(Model::new(VERSION_3_2), DMA_BASE);
    let mut c = controller(sim.mmio());
    let state = Err(Error::Invalid(Invalid::State));
    assert_eq!(c.enable(pin(0), true), state);
    assert_eq!(c.stop(&sim), state);
    c.start(&sim).unwrap();
    assert_eq!(c.start(&sim), state);
    assert_eq!(
        c.enable(pin(0), true),
        Err(Error::Invalid(Invalid::Trigger))
    );
    setup(&sim, &mut c, pin(0), Trigger::High);
    c.stop(&sim).unwrap();
    sim.with_device(|d, _| assert_eq!(d.forwarded(), [0; 0]));
    c.start(&sim).unwrap();
}
#[test]
fn pcie_wake() {
    let sim = Sim::new(Model::new(VERSION_3_2), DMA_BASE);
    let mut p = pcie(sim.mmio());
    p.configure(103, Trigger::Low, true).unwrap();
    sim.with_device(|d, _| assert_eq!(d.pcie(0, 10), (63, 8)));
    p.configure(103, Trigger::Falling, true).unwrap();
    sim.with_device(|d, _| assert_eq!(d.pcie(0, 10), (63, 0xa)));
    p.configure(103, Trigger::Falling, false).unwrap();
    sim.with_device(|d, _| assert_eq!(d.pcie(0, 10), (0, 2)));
    assert_eq!(
        p.configure(102, Trigger::Low, true),
        Err(Error::Invalid(Invalid::Gpio(102)))
    );
}
proptest! {
    /// The device always holds what was asked for last, also after a loss.
    #[test]
    fn any_sequence(
        old in any::<bool>(),
        steps in prop::collection::vec((0u8..180, 0usize..5, any::<bool>(), 0u8..10), 1..60),
    ) {
        let (sim, mut c) = world(if old { OLD } else { VERSION_3_2 });
        let mut want = std::collections::BTreeMap::new();
        for (i, t, on, lose) in steps {
            let Some(p) = Config::SM8850.pin(i) else { continue };
            let _ = c.configure(p, ALL[t]).unwrap();
            c.enable(p, on).unwrap();
            want.insert(i, (ALL[t], on));
            if lose == 0 {
                sim.with_device(|d, _| d.forget());
                sim.run_within(s(2), c.restore(&sim)).unwrap().unwrap();
            }
        }
        sim.with_device(|d, _| {
            for (i, (t, on)) in want {
                assert_eq!(d.enabled(i), on);
                let r = d.register(IRQ_CFG.offset + 4 * usize::from(i));
                assert_eq!(r & 7, t as u32);
                let spi = pin(i).intid() as usize - 32;
                let level = d.register(SPI + spi / 32 * 4) >> (spi % 32) & 1 != 0;
                assert_eq!(level, t.parent() == Parent::Level);
            }
            assert_eq!(d.violations, [""; 0]);
        });
    }
}
