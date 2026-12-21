//! Check duplicate pin rejection and trigger polarity.
use crate::{Config, Rail, Reset, Source};
use core::time::Duration;
use gpio::{Line, Trigger};

fn line() -> Line<u8> {
    Line {
        pin: kani::any(),
        active_low: kani::any(),
    }
}
fn rail(source: Source<u8>) -> Rail<u8> {
    Rail {
        source,
        on: Duration::ZERO,
        off: Duration::ZERO,
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn connections() {
    let irq = line();
    let trigger = if irq.active_low {
        Trigger::Low
    } else {
        Trigger::High
    };
    let (rst, a, b) = (line(), line(), line());
    let reset = Some(Reset {
        line: rst,
        hold: Duration::ZERO,
        settle: Duration::ZERO,
    });
    let rails = [rail(Source::Gate(a)), rail(Source::Gate(b))];
    let result = Config {
        irq,
        trigger,
        reset,
        rails,
    }
    .providers();
    let (w, x, y, z) = (irq.pin, rst.pin, a.pin, b.pin);
    assert_eq!(
        result.is_ok(),
        w != x && w != y && w != z && x != y && x != z && y != z
    );
    if let Ok(n) = result {
        assert_eq!(n, 0);
    }
}
#[kani::proof]
#[kani::unwind(4)]
fn active_edge() {
    let irq = line();
    let tag: u8 = kani::any();
    kani::assume(tag <= 4);
    let trigger = [
        Trigger::High,
        Trigger::Rising,
        Trigger::Both,
        Trigger::Falling,
        Trigger::Low,
    ][usize::from(tag)];
    let v: u16 = kani::any();
    let result = Config {
        irq,
        trigger,
        reset: None,
        rails: [rail(Source::Vote(v))],
    }
    .providers();
    assert_eq!(
        result.is_ok(),
        v != 0 && if irq.active_low { tag >= 2 } else { tag <= 2 }
    );
    if let Ok(n) = result {
        assert_eq!(n, 1);
    }
}
