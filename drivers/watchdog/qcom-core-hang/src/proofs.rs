//! Control ownership and topology.
use crate::{Config, Registers, Settings, regs::Control};

#[kani::proof]
fn fields() {
    let word: u32 = kani::any();
    let t: u32 = kani::any();
    let v = Settings {
        threshold: t,
        event: kani::any(),
        enabled: kani::any(),
    };
    if let Ok(out) = v.encode(Control(word)) {
        assert!(v.event <= 15);
        assert_eq!(Settings::decode(out, t), v);
        assert_eq!((out.0 ^ word) & !0xf2, 0);
    } else {
        assert!(v.event > 15);
    }
}

#[kani::proof]
fn threshold() {
    let old = Settings::decode(Control(kani::any()), kani::any());
    let c = crate::Change {
        threshold: kani::any(),
        event: kani::any(),
        enabled: kani::any(),
    };
    if let Ok(s) = old.changed(c) {
        assert!(s.event <= 15);
        assert!(!s.enabled || s.threshold != 0);
        assert!(c.threshold != Some(0));
        assert_eq!(s.threshold, c.threshold.unwrap_or(old.threshold));
        assert_eq!(s.event, c.event.unwrap_or(old.event));
        assert_eq!(s.enabled, c.enabled.unwrap_or(old.enabled));
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn topology() {
    let pair = || Registers {
        threshold: kani::any(),
        config: kani::any(),
    };
    let a = pair();
    let b = pair();
    let cfg = Config {
        cpus: [Some(a), Some(b)],
    };
    assert_eq!(
        cfg.validate().is_ok(),
        a.valid() && b.valid() && !a.overlaps(b)
    );
    assert_eq!(a.overlaps(b), b.overlaps(a));
}
