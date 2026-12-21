use crate::{Line, Trigger};
#[kani::proof]
fn polarity() {
    let x: bool = kani::any();
    let line = Line {
        pin: (),
        active_low: kani::any(),
    };
    assert_eq!(line.invert_if_needed(line.invert_if_needed(x)), x);
}
#[kani::proof]
fn edge() {
    let a: bool = kani::any();
    let b: bool = kani::any();
    assert_eq!(
        Trigger::Rising.asserted(a, b) || Trigger::Falling.asserted(a, b),
        Trigger::Both.asserted(a, b)
    );
}

#[kani::proof]
fn logical_irq() {
    let line = Line {
        pin: (),
        active_low: kani::any(),
    };
    let logical = match kani::any::<u8>() {
        0 => Trigger::Rising,
        1 => Trigger::Falling,
        2 => Trigger::Both,
        3 => Trigger::High,
        _ => Trigger::Low,
    };
    let a = kani::any();
    let b = kani::any();
    let physical = line.trigger(logical);
    assert_eq!(line.trigger(physical), logical);
    assert_eq!(
        physical.asserted(a, b),
        logical.asserted(line.invert_if_needed(a), line.invert_if_needed(b))
    );
}

#[kani::proof]
fn source() {
    use crate::mux::Source;
    let values = [kani::any(), kani::any(), kani::any()];
    let i: usize = kani::any();
    assert_eq!(Source::Signal(i).level(&values), values.get(i).copied());
    let fixed: bool = kani::any();
    assert_eq!(Source::Constant(fixed).level(&values), Some(fixed));
}

#[kani::proof]
fn edge_timer() {
    let mut key = crate::Key::new(hw::time::ms(kani::any::<u16>().into()));
    let now = hw::Instant::from_nanos(kani::any());
    let level: bool = kani::any();
    key.edge(now);
    let until = key.deadline().unwrap();
    assert!(until >= now);
    assert_eq!(key.sample(until, level), level.then_some(true));
    assert_eq!(key.pressed(), level);
    assert!(key.deadline().is_none());
}

/// A level already present during arm always returns with the pin
/// masked, including inverted lines and negative targets.
#[kani::proof]
fn held_level() {
    struct Bank {
        high: bool,
        armed: bool,
        sense: Trigger,
        cleared: bool,
    }
    impl crate::Gpio for Bank {
        type Pin = ();
        type Error = ();
        fn set(&mut self, (): (), _: bool) -> Result<(), ()> {
            Err(())
        }
        fn get(&self, (): ()) -> Result<bool, ()> {
            Ok(self.high)
        }
    }
    impl crate::Interrupt for Bank {
        fn interrupt(&mut self, (): (), trigger: Trigger) -> Result<(), ()> {
            self.sense = trigger;
            self.armed = true;
            Ok(())
        }
        fn mask(&mut self, (): ()) -> Result<(), ()> {
            self.armed = false;
            Ok(())
        }
        fn take_irq(&mut self, (): ()) -> Result<bool, ()> {
            assert!(!self.armed);
            self.cleared = true;
            Ok(kani::any())
        }
    }
    let mut bank = Bank {
        high: kani::any(),
        armed: false,
        sense: Trigger::Both,
        cleared: false,
    };
    let l = Line {
        pin: (),
        active_low: kani::any(),
    };
    let target = kani::any();
    let result = l.arm_level(&mut bank, target).unwrap();
    let expected = l.invert_if_needed(bank.high) == target;
    assert_eq!(bank.sense.asserted(bank.high, bank.high), expected);
    assert_eq!(result == crate::Level::Pending, expected);
    assert_eq!(bank.armed, !expected);
    assert_eq!(bank.cleared, expected);
    bank.high = kani::any();
    let live = l.mask_level(&mut bank).unwrap();
    assert_eq!(live, l.invert_if_needed(bank.high));
    assert!(!bank.armed && bank.cleared);
}

#[kani::proof]
fn checked_output() {
    struct Pin {
        sample: bool,
        latch: Option<bool>,
    }
    impl crate::Gpio for Pin {
        type Pin = ();
        type Error = hw::Kind;
        fn set(&mut self, (): (), level: bool) -> Result<(), hw::Kind> {
            assert!(self.latch.is_none());
            self.latch = Some(level);
            Ok(())
        }
        fn get(&self, (): ()) -> Result<bool, hw::Kind> {
            assert!(self.latch.is_some());
            Ok(self.sample)
        }
    }
    let active_low: bool = kani::any();
    let on: bool = kani::any();
    let mut p = Pin {
        sample: kani::any(),
        latch: None,
    };
    let result = Line {
        pin: (),
        active_low,
    }
    .write_checked(&mut p, on);
    assert_eq!(p.latch, Some(on ^ active_low));
    assert_eq!(result.is_ok(), p.latch == Some(p.sample));
}
