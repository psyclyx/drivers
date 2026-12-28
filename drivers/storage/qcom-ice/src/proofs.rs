use super::*;

#[kani::proof]
fn version() {
    let raw: u32 = kani::any();
    match Version::decode(raw) {
        Ok(v) => {
            assert!(v.major >= 3);
            assert_eq!(v.has_fuses(), !(0x0302_0000..0x0400_0000).contains(&raw));
            assert_eq!(
                raw.to_be_bytes(),
                [v.major, v.minor, (v.step >> 8) as u8, v.step as u8]
            );
        }
        Err(_) => assert!(raw < 0x0300_0000),
    }
}

#[kani::proof]
fn sizes() {
    let n: u32 = kani::any();
    let mask = size_mask(n);
    assert_eq!(
        mask.is_some(),
        (9..=16).contains(&n.trailing_zeros()) && n.count_ones() == 1
    );
    if let Some(b) = mask {
        assert!(b.is_power_of_two());
        assert_eq!(u32::from(b) * 512, n);
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn aes_binding() {
    let raw: u32 = kani::any();
    let mut profile = Profile::new(raw);
    assert_eq!(profile.slots(), 1 + u16::from(raw.to_le_bytes()[1]));
    assert_eq!(
        profile.table_offset(),
        u16::from(raw.to_le_bytes()[3]) * 256
    );
    let index: u8 = kani::any();
    kani::assume(index < 255);
    let cap: u32 = kani::any();
    profile.include(index, cap);
    let shift: u8 = kani::any();
    kani::assume(shift < 8);
    let slot: u8 = kani::any();
    let found = profile.binding(slot, 512u32 << shift);
    let [alg, mask, key, _] = cap.to_le_bytes();
    assert_eq!(
        found.is_ok(),
        u16::from(slot) < profile.slots() && alg == 0 && key == 3 && mask & (1 << shift) != 0
    );
    if let Ok(binding) = found {
        assert_eq!(binding.slot, slot);
        assert_eq!(binding.capability, index);
        assert_eq!(binding.size_mask, 1 << shift);
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn dun_end() {
    let mut profile = Profile::new(0);
    profile.include(0, 0x3ff00);
    let length: u32 = kani::any();
    let dun: u64 = kani::any();
    let max_dun: u64 = kani::any();
    let context = Context {
        slot: 0,
        data_unit: 4096,
        dun,
    };
    let units = u64::from(length / 4096);
    let ok = length != 0 && length % 4096 == 0 && dun <= max_dun && units - 1 <= max_dun - dun;
    assert_eq!(profile.check_io(context, length, max_dun).is_ok(), ok);
}

/// Pairs never overlap, and firmware is never handed a wrapped number.
#[kani::proof]
fn hwkm_slots() {
    use crate::hwkm::{Generation, translate};
    let v2: bool = kani::any();
    let g = if v2 { Generation::V2 } else { Generation::V1 };
    let ipcat: u32 = kani::any();
    let (a, b): (u8, u8) = (kani::any(), kani::any());
    kani::assume(a < b);
    if let (Some(x), Some(y)) = (translate(g, ipcat, a), translate(g, ipcat, b)) {
        assert!(y - x >= if v2 { 2 } else { 1 });
    }
    if v2 && a < 32 {
        let base = if (0x0200_0000..0x0201_0000).contains(&ipcat) {
            10
        } else {
            0
        };
        assert_eq!(translate(g, ipcat, a), Some(a * 2 + base));
    }
}

#[kani::proof]
fn hwkm_generation() {
    use crate::hwkm::{Generation, armed};
    let raw: u32 = kani::any();
    if let Ok(v) = Version::decode(raw) {
        assert_eq!(
            Generation::of(v),
            match raw {
                0x0302_0000 => Some(Generation::V1),
                0x0302_0001..=0x0302_ffff => Some(Generation::V2),
                0x0400_0000.. => Some(Generation::V2),
                _ => None,
            }
        );
    }
    let mask: u8 = kani::any();
    assert_eq!(armed(mask), 0x8000_0300 | u32::from(mask));
}
