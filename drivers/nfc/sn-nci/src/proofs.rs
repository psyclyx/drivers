//! Version decoding and protection rules.
use crate::{
    Chip, Firmware, Origin, Version,
    chip::{self, SESSION_REPLY, VERSION_REPLY},
    element::permits,
};

#[kani::proof]
#[kani::unwind(14)]
fn reset_report_never_reads_outside() {
    let bytes: [u8; 12] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= bytes.len());
    let payload = &bytes[..n];
    match Version::from_reset(payload) {
        Some(v) => {
            assert!(n >= 9 && usize::from(payload[4]) == n - 5);
            assert_eq!(
                [v.kind, v.rom, v.major, v.minor],
                [
                    payload[n - 4],
                    payload[n - 3],
                    payload[n - 2],
                    payload[n - 1]
                ]
            );
        }
        None => assert!(n < 9 || usize::from(payload[4]) != n - 5),
    }
}

#[kani::proof]
fn download_replies() {
    let r: [u8; VERSION_REPLY] = kani::any();
    assert_eq!(Version::from_download(&r).is_some(), r[0] == 0);
    let s: [u8; SESSION_REPLY] = kani::any();
    let state = chip::session(&s);
    assert_eq!(state.is_none(), s[0] != 0);
    assert_eq!(state == Some(Firmware::Download), s[0] == 0 && s[3] == 0);
}

#[kani::proof]
fn only_one_family_needs_the_line() {
    if let Some(chip) = Chip::from_version(kani::any(), kani::any()) {
        assert_eq!(chip.download_line(), chip == Chip::Sn1xx);
    }
}

#[kani::proof]
fn protection_binds_the_other_origins() {
    let any = || match kani::any::<u8>() % 3 {
        0 => Origin::Element,
        1 => Origin::Nfc,
        _ => Origin::Other,
    };
    let (owner, origin) = (any(), any());
    assert!(permits(None, origin));
    assert_eq!(permits(Some(owner), origin), owner == origin);
}
