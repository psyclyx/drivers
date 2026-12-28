//! Signed register fields and handoff masks.
use crate::{
    Trips,
    wire::{decode, encode, pair},
};
#[kani::proof]
fn deci_field() {
    let raw: u32 = kani::any();
    let milli = decode(raw);
    assert!((-204_800..=204_700).contains(&milli));
    assert_eq!(encode(milli), Ok(raw & 0xfff));
}
#[kani::proof]
fn one_trip_preserves_others() {
    let raw: u32 = kani::any();
    let temp = decode(kani::any());
    let t = Trips {
        low: None,
        high: Some(temp),
    };
    let packed = t.pack(raw).unwrap();
    assert_eq!(packed & !0x00ff_f000, raw & !0x00ff_f000);
    assert_eq!(decode(packed >> 12), temp);
}
#[kani::proof]
fn paired_mask() {
    let sensors: u16 = kani::any();
    let p = pair(sensors);
    assert_eq!(p as u16, sensors);
    assert_eq!((p >> 16) as u16, sensors);
}

#[kani::proof]
#[kani::unwind(4)]
fn quality() {
    use crate::{Quality, Sample, regs::TSENS_TM_SN_STATUS_VALID_BIT};
    let words: [u32; 3] = kani::any();
    let mut consumed = 0;
    let sample = Sample::read(|| {
        let w = words[consumed];
        consumed += 1;
        Ok(w)
    })
    .unwrap();
    let valid = |i: usize| words[i] & TSENS_TM_SN_STATUS_VALID_BIT != 0;
    if valid(0) || valid(1) || valid(2) {
        let first = if valid(0) {
            0
        } else if valid(1) {
            1
        } else {
            2
        };
        assert_eq!(consumed, first + 1);
        assert_eq!(sample.quality, Quality::Valid);
        assert_eq!(sample.milli, decode(words[first]));
    } else {
        assert_eq!(consumed, 3);
        let pair = |i: usize| (words[i] ^ words[i + 1]) & 0xfff == 0;
        let same = pair(0) || pair(1);
        assert_eq!(sample.quality == Quality::Repeated, same);
        assert_eq!(sample.quality == Quality::Unstable, !same);
        assert_eq!(sample.milli, decode(words[usize::from(same)]));
    }
}
#[kani::proof]
fn peaks() {
    let v: u32 = kani::any();
    match crate::Peak::from_bits(v) {
        Some(p) => {
            assert!(p.sensor < 16 && v & 1 << 20 != 0);
            assert!(p.milli >= -3_276_800 && p.milli <= 3_276_700);
        }
        None => assert_eq!(v & 1 << 20, 0),
    }
}
