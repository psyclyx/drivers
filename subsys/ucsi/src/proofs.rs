//! Command encoding and response decoding for every input.
use crate::wire::{Cci, Command, ConnectorStatus, Version, bits, notify};
use crate::{Capability, PowerRole};

#[kani::proof]
fn indication_fields_are_bounded() {
    let cci = Cci(kani::any());
    assert!(cci.connector() < 128);
    assert!(cci.length() < 256);
    // The change bitmap holds every connector number.
    assert!(1u128.checked_shl(u32::from(cci.connector())).is_some());
}
#[kani::proof]
fn power_object_window_stays_inside_seven() {
    let (n, partner, offset, count) = (kani::any(), kani::any(), kani::any(), kani::any());
    let role = if kani::any() {
        PowerRole::Source
    } else {
        PowerRole::Sink
    };
    match Command::pdos(n, partner, role, offset, count) {
        Some(c) => {
            assert!(count >= 1 && count <= 4 && offset + count <= 7);
            assert_eq!(c.opcode(), 0x10);
            assert_eq!(c.raw() >> 16 & 0x7f, u64::from(n & 0x7f));
            assert_eq!(c.raw() >> 24 & 0xff, u64::from(offset));
            assert_eq!(c.raw() >> 32 & 3, u64::from(count - 1));
            assert_eq!(c.raw() >> 35, 0);
        }
        None => assert!(count == 0 || count > 4 || u16::from(offset) + u16::from(count) > 7),
    }
}
#[kani::proof]
fn notification_mask_never_changes_the_opcode() {
    assert_eq!(Command::notifications(kani::any()).opcode(), 5);
    let cap = Capability {
        features: kani::any(),
        ..Capability::default()
    };
    let v = Version(kani::any());
    let mask = cap.notifications(v);
    assert_eq!(mask & !notify::MASK, 0);
    assert_eq!(mask & notify::BASIC, notify::BASIC);
    assert_ne!(mask & notify::CONNECTOR, 0);
    if v <= Version::V1_2 {
        assert_eq!(mask & !notify::ALL, 0);
    }
}
#[kani::proof]
#[kani::unwind(34)]
fn bit_fields_match_a_wide_shift() {
    let raw: [u8; 8] = kani::any();
    let offset: usize = kani::any();
    let size: usize = kani::any();
    kani::assume(offset < 72 && size <= 16);
    let word = u128::from(u64::from_le_bytes(raw));
    let expected = (word >> offset) & ((1 << size) - 1);
    assert_eq!(u128::from(bits(&raw, offset, size)), expected);
}
#[kani::proof]
#[kani::unwind(34)]
fn status_hides_fields_of_newer_versions() {
    let v = Version(kani::any());
    let s = ConnectorStatus::new(v, kani::any());
    assert_eq!(s.reversed().is_some(), v >= Version::V2_0);
    if let Some((ma, mv)) = s.measured() {
        assert!(v >= Version::V2_1);
        assert!(ma <= 5 * 7 * 65535 && mv <= 5 * 15 * 65535);
    }
}
