//! Cable samples and configuration boundaries.
use crate::{Cable, Change, Config, Input};

#[kani::proof]
fn every_enabled_cause() {
    let status: u32 = kani::any();
    let enabled: u32 = kani::any();
    let ctl: u32 = kani::any();
    let live = status & enabled;
    let c = Change::decode(status, enabled, ctl);
    assert_eq!(c.pending(), live & 0x1c != 0);
    assert_eq!(c.recovery, live & 16 != 0);
    let old = Cable {
        attached: kani::any(),
        input: if kani::any() {
            Input::Suspend
        } else {
            Input::Release
        },
    };
    let new = old.apply(c);
    assert_eq!(
        new.attached,
        if live & 4 == 0 {
            old.attached
        } else {
            ctl & 16 != 0
        }
    );
    assert_eq!(
        new.input == Input::Suspend,
        if live & 8 == 0 {
            old.input == Input::Suspend
        } else {
            ctl & 64 == 0
        }
    );
}
#[kani::proof]
fn local_mask_location() {
    let mut cfg = Config::DIRECT;
    cfg.mask = kani::any();
    let ok = cfg.mask >= 0x24 && cfg.mask <= 0x40 && cfg.mask.is_multiple_of(4);
    assert_eq!(cfg.valid(), ok);
}
#[kani::proof]
fn utmi_delay_has_a_floor() {
    let delay: u16 = kani::any();
    let cfg = Config {
        utmi_delay: Some(delay),
        ..Config::SM8850
    };
    assert_eq!(cfg.valid(), delay > 27);
}
#[kani::proof]
fn protected_word_alignment() {
    let manager: u64 = kani::any();
    let check: u64 = kani::any();
    let cfg = Config {
        manager: Some(manager),
        check: Some(check),
        ..Config::DIRECT
    };
    assert_eq!(
        cfg.valid(),
        manager != check && manager.is_multiple_of(4) && check.is_multiple_of(4)
    );
}
