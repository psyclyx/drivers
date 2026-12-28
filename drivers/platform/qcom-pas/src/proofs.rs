//! Sideband decoding and containment invariants.
use crate::{Lines, Signals, image::contains};
use scm::memory::Region;
#[kani::proof]
fn valid_region_containment() {
    let outer = Region {
        base: kani::any(),
        size: kani::any(),
    };
    let inner = Region {
        base: kani::any(),
        size: kani::any(),
    };
    if contains(outer, inner) {
        assert!(inner.size > 0 && inner.size <= outer.size);
        assert!(inner.base >= outer.base);
        assert!(inner.end().unwrap() <= outer.end().unwrap());
    }
}
#[kani::proof]
fn malformed_windows_rejected() {
    let full = Region {
        base: 0,
        size: u64::MAX,
    };
    let empty = Region {
        base: kani::any(),
        size: 0,
    };
    assert!(!contains(full, empty));
    let wrapping = Region {
        base: kani::any(),
        size: kani::any(),
    };
    if wrapping.base.checked_add(wrapping.size).is_none() {
        assert!(!contains(full, wrapping));
    }
}
#[kani::proof]
#[kani::unwind(10)]
fn decode_rising_irqs() {
    let lines = Lines {
        ready: kani::any(),
        handover: kani::any(),
        fatal: kani::any(),
        watchdog: kani::any(),
        stop_ack: kani::any(),
        shutdown_ack: kani::any(),
        dump_disabled: kani::any(),
        pong: kani::any(),
    };
    let pins: u32 = kani::any();
    let signals = lines.decode(pins);
    assert_eq!(signals.is_empty(), pins & lines.mask() == 0);
    assert_eq!(signals.contains(Signals::READY), pins & lines.ready != 0);
    assert_eq!(
        signals.contains(Signals::HANDOVER),
        pins & lines.handover != 0
    );
    assert_eq!(signals.contains(Signals::FATAL), pins & lines.fatal != 0);
    assert_eq!(
        signals.contains(Signals::WATCHDOG),
        pins & lines.watchdog != 0
    );
    assert_eq!(
        signals.contains(Signals::STOP_ACK),
        pins & lines.stop_ack != 0
    );
    assert_eq!(
        signals.contains(Signals::SHUTDOWN_ACK),
        pins & lines.shutdown_ack != 0
    );
    assert_eq!(
        signals.contains(Signals::DUMP_DISABLED),
        pins & lines.dump_disabled != 0
    );
    assert_eq!(signals.contains(Signals::PONG), pins & lines.pong != 0);
}
