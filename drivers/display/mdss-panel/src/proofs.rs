//! Length and health-check invariants.
#[kani::proof]
fn length() {
    let hi: u8 = kani::any();
    let lo: u8 = kani::any();
    let n = crate::command::count(hi, lo);
    assert_eq!(n, usize::from(hi) * 256 + usize::from(lo));
    assert!(n + 7 <= 65542);
}
#[kani::proof]
fn mask() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    let m: u8 = kani::any();
    assert_eq!(crate::ctrl::matches(a, b, m), a & m == b & m);
}

#[kani::proof]
fn scale_never_increases_a_level() {
    use crate::backlight::Scale;
    let n: u16 = kani::any();
    let scale = Scale {
        thermal: u16::MAX,
        gain: kani::any(),
        sv: kani::any(),
    };
    assert!(scale.apply(n) <= n);
    assert_eq!(Scale::FULL.apply(n), n);
    if scale.gain == 0 || scale.sv == 0 {
        assert_eq!(scale.apply(n), 0);
    }
}

/// The revisions disagree on batches but never accept unknown flags.
#[kani::proof]
fn batches() {
    use crate::{Dialect, Set};
    let [second, flags]: [u8; 2] = kani::any();
    let bytes = [0x15, second, 0, flags, 0, 0, 1, 0x35];
    for dialect in [Dialect::Last, Dialect::Batch] {
        let set = Set {
            bytes: &bytes,
            lp: false,
            dialect,
        };
        let Ok(Some((cmd, _))) = set.split() else {
            continue;
        };
        assert_eq!(cmd.message.flags.lp, flags & 2 != 0);
        assert_eq!(cmd.message.flags.ack, flags & 1 != 0);
        match dialect {
            Dialect::Last => {
                assert!(second <= 1 && flags & 0xf4 == 0);
                assert_eq!(cmd.message.flags.last, second == 1 || flags & 8 != 0);
            }
            Dialect::Batch => {
                assert!(second == 0 && flags & 0x9c == 0);
                assert_eq!(cmd.message.flags.last, flags & 0x40 == 0);
            }
        }
    }
}
