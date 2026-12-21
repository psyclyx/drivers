//! Pin client semantics.
use gpio::{Gpio, Key, Line, Trigger};
use hw::{Instant, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
struct Latch(Vec<bool>);
impl Gpio for Latch {
    type Pin = ();
    type Error = hw::Kind;
    fn get(&self, (): ()) -> Result<bool, Self::Error> {
        Ok(*self.0.last().unwrap())
    }
    fn set(&mut self, (): (), high: bool) -> Result<(), Self::Error> {
        self.0.push(high);
        Ok(())
    }
}
impl gpio::Direction for Latch {
    fn set_direction(&mut self, (): (), level: Option<bool>) -> Result<(), Self::Error> {
        if let Some(high) = level {
            self.set((), high)?;
        } else {
            self.0.clear();
        }
        Ok(())
    }
}
#[test]
fn release_and_preload() {
    let mut port = Latch(vec![]);
    for active_low in [false, true] {
        let line = Line {
            pin: (),
            active_low,
        };
        for v in [false, true] {
            line.set_direction(&mut port, Some(v)).unwrap();
            assert_eq!(port.0.last(), Some(&(v ^ active_low)));
            assert_eq!(line.read(&port), Ok(v));
        }
        line.set_direction(&mut port, None).unwrap();
        assert_eq!(port.0, [] as [bool; 0]);
    }
}
#[test]
fn active_low_reset() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut port = Latch(vec![]);
    let reset = Line {
        pin: (),
        active_low: true,
    };
    s.run(reset.pulse(&mut port, &s, ms(2), ms(50))).unwrap();
    assert_eq!(port.0, [false, true]);
    assert!(!reset.read(&port).unwrap());
    assert_eq!(s.now().since(Instant::ZERO), ms(52));
    assert_eq!(Trigger::from_flags(0x2008), Some(Trigger::Low));
}
proptest! {
    #[test]
    fn physical_irq_for_logical_signal(active_low in any::<bool>(), old in any::<bool>(), new in any::<bool>()){
        let line=Line{pin:(),active_low};
        for t in [Trigger::Low,Trigger::High,Trigger::Rising,Trigger::Falling,Trigger::Both] {
            prop_assert_eq!(line.trigger(t).asserted(old,new),t.asserted(old^active_low,new^active_low));
        }
    }
    #[test]
    fn debounce(period in 1u64..500){
        let mut key=Key::new(ms(period));
        let start=Instant::from_nanos(42);
        prop_assert_eq!(key.sample(start,true),None);
        let deadline=key.deadline().unwrap();
        prop_assert_eq!(key.sample(start,false),None);
        prop_assert_eq!(key.sample(deadline,true),None);
        prop_assert_eq!(key.sample(key.deadline().unwrap(),true),Some(true));
        prop_assert!(key.pressed());
        prop_assert_eq!(key.deadline(),None);
    }
}

#[test]
fn bus_outputs() {
    use gpio::output::{Local, Pair, Pin};
    use hw::{NopHal, hal::block_on};
    let mut a = Latch(vec![]);
    let mut other = Latch(vec![]);
    let line = Line {
        pin: (),
        active_low: true,
    };
    block_on(
        line.drive(&mut Local(&mut a), &mut (), &NopHal, true),
        || panic!("wait"),
    )
    .unwrap();
    assert_eq!(a.0, [false]);
    let bus = &mut ();
    let mut first = Local(&mut a);
    let mut second = Local(&mut other);
    let mut both = Pair(&mut first, &mut second);
    for pin in [Pin::First(()), Pin::Second(())] {
        let line = Line {
            pin,
            active_low: false,
        };
        block_on(line.drive(&mut both, bus, &NopHal, true), || panic!("wait")).unwrap();
    }
    assert_eq!(a.0, [false, true]);
    assert_eq!(other.0, [true]);
}

#[test]
fn selectors() {
    use gpio::{
        mux::{
            Mux,
            Source::{Constant, Signal},
        },
        output::{Local, Pair, Pin},
    };
    let mut a = Latch(vec![]);
    let mut b = Latch(vec![]);
    let line = Line {
        pin: Pin::First(()),
        active_low: false,
    };
    let other = Line {
        pin: Pin::Second(()),
        active_low: true,
    };
    let mut outputs = Pair(&mut Local(&mut a), &mut Local(&mut b));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    assert!(Mux::new([(line, Signal(0)), (line, Constant(false))], [true]).is_none());
    let mut m = Mux::new([(line, Constant(false)), (other, Signal(0))], [true, false]).unwrap();
    assert!(m.pending());
    s.run(m.sync(&mut outputs, &mut (), &s)).unwrap();
    assert!(!m.pending());
    m.set(1, true).unwrap();
    assert!(!m.pending());
    m.select(0, Signal(0)).unwrap();
    assert_eq!(m.select(0, Signal(2)), None);
    assert_eq!(m.route(0), Some((line, Signal(0))));
    s.run(m.sync(&mut outputs, &mut (), &s)).unwrap();
    m.set(0, false).unwrap();
    s.run(m.sync(&mut outputs, &mut (), &s)).unwrap();
    m.refresh();
    s.run(m.sync(&mut outputs, &mut (), &s)).unwrap();
    assert_eq!(a.0, [false, true, false, false]);
    assert_eq!(b.0, [false, true, true]);
}
proptest! {
    #[test]
    fn mux_levels(i in 0usize..9,signals in any::<[bool;8]>()){
        prop_assert_eq!(gpio::mux::Source::Signal(i).level(&signals),signals.get(i).copied());
    }
}

#[test]
fn bus_inputs() {
    use gpio::input::{Local, Pair, Pin};
    let mut a = Latch(vec![true]);
    let mut b = Latch(vec![false]);
    let mut pair = Pair(&mut Local(&mut a), &mut Local(&mut b));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    for (pin, expected) in [(Pin::First(()), false), (Pin::Second(()), true)] {
        let line = Line {
            pin,
            active_low: true,
        };
        assert_eq!(s.run(line.sense(&mut pair, &mut (), &s)), Ok(expected));
    }
}
#[test]
fn reschedule() {
    let start = Instant::ZERO;
    let mut key = Key::new(ms(5));
    key.edge(start);
    key.edge(start.saturating_add(ms(2)));
    assert_eq!(key.sample(start.saturating_add(ms(5)), true), None);
    assert_eq!(key.sample(start.saturating_add(ms(7)), true), Some(true));
    key.edge(start.saturating_add(ms(8)));
    assert_eq!(key.commit(true), None);
    assert_eq!(key.deadline(), None);
}

#[test]
fn switched_levels() {
    use gpio_model::{Injection, Model, ModelConfig};
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut pins = Model::new(ModelConfig {
        levels: [false],
        delay: ms(2),
    });
    let line = Line {
        pin: 0,
        active_low: true,
    };
    assert_eq!(s.run(line.sense(&mut pins, &mut (), &s)), Ok(true));
    pins.inject(Injection::Failure(0, hw::Kind::Timeout));
    assert_eq!(
        s.run(line.drive(&mut pins, &mut (), &s, false)),
        Err(hw::Kind::Timeout)
    );
    assert_eq!(pins.levels(), &[false]);
    s.run(line.drive(&mut pins, &mut (), &s, false)).unwrap();
    assert_eq!(pins.levels(), &[true]);
    assert_eq!(s.now().since(Instant::ZERO), ms(6));
    pins.vanish();
    assert_eq!(
        s.run(line.sense(&mut pins, &mut (), &s)),
        Err(hw::Kind::Gone)
    );
}
#[test]
fn synchronous_pair() {
    use gpio::output::{Pair, Pin};
    let mut reset = Latch(vec![]);
    let mut interrupt = Latch(vec![]);
    let mut pins = Pair(&mut reset, &mut interrupt);
    let rst = Line {
        pin: Pin::First(()),
        active_low: true,
    };
    let irq = Line {
        pin: Pin::Second(()),
        active_low: false,
    };
    rst.set_direction(&mut pins, Some(true)).unwrap();
    irq.set_direction(&mut pins, Some(true)).unwrap();
    assert!(rst.read(&pins).unwrap());
    assert!(irq.read(&pins).unwrap());
    rst.write(&mut pins, false).unwrap();
    irq.write(&mut pins, false).unwrap();
    assert_eq!(pins.0.0, [false, true]);
    assert_eq!(pins.1.0, [true, false]);
    irq.set_direction(&mut pins, None).unwrap();
    assert_eq!(interrupt.0, [] as [bool; 0]);
    assert_eq!(reset.0, [false, true]);
}
impl gpio::Interrupt for Latch {
    fn interrupt(&mut self, (): (), trigger: Trigger) -> Result<(), hw::Kind> {
        if trigger != Trigger::Low {
            return Err(hw::Kind::Unsupported);
        }
        self.set((), true)
    }
    fn mask(&mut self, (): ()) -> Result<(), hw::Kind> {
        self.set((), false)
    }
    fn take_irq(&mut self, (): ()) -> Result<bool, hw::Kind> {
        self.0.pop().ok_or(hw::Kind::Gone)
    }
}
#[test]
fn interrupt_banks() {
    use gpio::{
        Interrupt,
        output::{Pair, Pin},
    };

    let mut first = Latch(vec![]);
    let mut second = Latch(vec![]);
    let mut checked = gpio::output::Checked(&mut first);
    let mut both = Pair(&mut checked, &mut second);
    for (p, q) in [
        (Pin::First(()), Pin::Second(())),
        (Pin::Second(()), Pin::First(())),
    ] {
        assert_eq!(both.interrupt(q, Trigger::High), Err(hw::Kind::Unsupported));
        both.interrupt(p, Trigger::Low).unwrap();
        both.mask(q).unwrap();
        assert_eq!(both.take_irq(q), Ok(false));
        assert_eq!(both.take_irq(p), Ok(true));
        assert_eq!(both.take_irq(q), Err(hw::Kind::Gone));
    }
}

#[test]
fn checked_output_samples_the_requested_polarity() {
    let mut g = Latch(Vec::new());
    for active_low in [false, true] {
        let line = Line {
            pin: (),
            active_low,
        };
        for on in [false, true] {
            line.write_checked(&mut g, on).unwrap();
            let mut output = Latch(Vec::new());
            line.output_checked(&mut output, on).unwrap();
            assert_eq!(output.0, [active_low ^ on]);
        }
    }
    assert_eq!(g.0, [false, true, true, false]);
}

#[test]
fn checked_output_keeps_write_and_read_failures_distinct() {
    use hw::Kind;
    struct Bank {
        write: Result<(), Kind>,
        read: Result<bool, Kind>,
    }
    impl Gpio for Bank {
        type Pin = ();
        type Error = Kind;
        fn get(&self, (): ()) -> Result<bool, Kind> {
            self.write.unwrap();
            self.read
        }
        fn set(&mut self, (): (), _: bool) -> Result<(), Kind> {
            self.write
        }
    }
    impl gpio::Direction for Bank {
        fn set_direction(&mut self, (): (), level: Option<bool>) -> Result<(), Kind> {
            assert_eq!(level, Some(true));
            self.write
        }
    }
    let line = Line {
        pin: (),
        active_low: true,
    };
    let mut bank = Bank {
        write: Err(Kind::Invalid),
        read: Err(Kind::Gone),
    };
    assert_eq!(line.write_checked(&mut bank, false), Err(Kind::Invalid));
    assert_eq!(line.output_checked(&mut bank, false), Err(Kind::Invalid));
    bank.write = Ok(());
    assert_eq!(line.write_checked(&mut bank, false), Err(Kind::Gone));
    assert_eq!(line.output_checked(&mut bank, false), Err(Kind::Gone));
    bank.read = Ok(false);
    assert_eq!(line.write_checked(&mut bank, false), Err(Kind::Device));
    assert_eq!(line.output_checked(&mut bank, false), Err(Kind::Device));
    bank.read = Ok(true);
    line.write_checked(&mut bank, false).unwrap();
    line.output_checked(&mut bank, false).unwrap();
}

#[test]
fn checked_pulses_wait_after_each_confirmed_level() {
    use hw::Kind;
    struct Readback {
        drives: Vec<bool>,
        fail: usize,
    }
    impl Gpio for Readback {
        type Pin = ();
        type Error = Kind;
        fn get(&self, (): ()) -> Result<bool, Kind> {
            let level = *self.drives.last().unwrap();
            Ok(level ^ (self.fail == self.drives.len()))
        }
        fn set(&mut self, (): (), value: bool) -> Result<(), Kind> {
            self.drives.push(value);
            Ok(())
        }
    }
    for active_low in [true, false] {
        let line = Line {
            pin: (),
            active_low,
        };
        for fail in 0..=2 {
            let s = Sim::new(FlatRegs::new(0), DMA_BASE);
            let mut g = Readback {
                drives: vec![],
                fail,
            };
            let res = s.run(line.pulse_checked(&mut g, &s, ms(3), ms(7)));
            assert_eq!(res, if fail == 0 { Ok(()) } else { Err(Kind::Device) });
            let expected = match fail {
                1 => 0,
                2 => 3,
                _ => 10,
            };
            assert_eq!(s.now().since(Instant::ZERO), ms(expected));
            let levels = [!active_low, active_low];
            assert_eq!(g.drives, &levels[..if fail == 1 { 1 } else { 2 }]);
        }
    }
}
#[test]
fn cancelled_checked_pulse_is_restarted() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut latch = Latch(vec![]);
    let line = Line {
        pin: (),
        active_low: true,
    };
    assert!(
        s.run_within(ms(2), line.pulse_checked(&mut latch, &s, ms(4), ms(2)))
            .is_none()
    );
    assert_eq!(latch.0, [false]);
    let start = s.now();
    s.run(line.pulse_checked(&mut latch, &s, ms(4), ms(2)))
        .unwrap();
    assert_eq!(latch.0, [false, false, true]);
    assert_eq!(s.now().since(start), ms(6));
    let f = line.pulse_checked(&mut latch, &hw::NopHal, ms(4), ms(2));
    hw::testing::assert_send(&f);
    println!("pulse_checked {}", size_of_val(&f));
}

#[test]
fn checked_borrow_is_local_to_one_side() {
    use gpio::{
        Direction,
        output::{Checked, Pair, Pin},
    };
    use hw::Kind;
    struct Pad {
        output: Option<bool>,
        read: Result<bool, Kind>,
    }
    impl Gpio for Pad {
        type Pin = ();
        type Error = Kind;
        fn get(&self, (): ()) -> Result<bool, Kind> {
            self.read
        }
        fn set(&mut self, (): (), high: bool) -> Result<(), Kind> {
            self.output = Some(high);
            Ok(())
        }
    }
    impl Direction for Pad {
        fn set_direction(&mut self, (): (), level: Option<bool>) -> Result<(), Kind> {
            self.output = level;
            Ok(())
        }
    }
    let mut pad = Pad {
        output: None,
        read: Ok(false),
    };
    let mut plain = Pad {
        output: None,
        read: Err(Kind::Gone),
    };
    let line = Line {
        pin: Pin::First(()),
        active_low: true,
    };
    let raw = Line {
        pin: Pin::Second(()),
        active_low: false,
    };
    let mut checked = Checked(&mut pad);
    let mut pair = Pair(&mut checked, &mut plain);
    line.set_direction(&mut pair, Some(true)).unwrap();
    assert_eq!(line.read(&pair), Ok(true));
    assert_eq!(line.write(&mut pair, false), Err(Kind::Device));
    assert_eq!(
        line.set_direction(&mut pair, Some(false)),
        Err(Kind::Device)
    );
    raw.set_direction(&mut pair, Some(false)).unwrap();
    raw.write(&mut pair, true).unwrap();
    assert_eq!(raw.read(&pair), Err(Kind::Gone));
    assert_eq!(plain.output, Some(true));
    assert_eq!(pad.output, Some(true));
    pad.read = Err(Kind::Gone);
    let mut checked = Checked(&mut pad);
    assert_eq!(checked.set((), false), Err(Kind::Gone));
    assert_eq!(checked.set_direction((), Some(true)), Err(Kind::Gone));
    checked.set_direction((), None).unwrap();
    assert_eq!(pad.output, None);
}
