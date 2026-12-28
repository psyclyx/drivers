//! Carrier fit and image bounds.
use crate::{Modulator, modulate::light};

/// Every accepted setting has a dark and a lit part in each period, and
/// the period is the nearest whole number of bits.
#[kani::proof]
fn carrier_fit() {
    let clock =
        [1_000_000, 4_800_000, 5_000_000, 10_000_000][kani::any_where::<usize, _>(|i| *i < 4)];
    let hz: u32 = kani::any();
    let duty: u32 = kani::any();
    if let Ok(m) = Modulator::new(clock, hz, duty) {
        let (period, lit) = m.carrier();
        assert!((17..=500).contains(&period));
        assert!(lit >= 1 && lit < period);
    }
}
/// The run sets exactly the requested bits.
#[kani::proof]
#[kani::unwind(5)]
fn lit_run() {
    let before: [u8; 3] = kani::any();
    let mut image = before;
    let at: usize = kani::any_where(|v| *v < 24);
    let count: usize = kani::any_where(|v| *v <= 24);
    light(&mut image, at, count);
    let bit: usize = kani::any_where(|v| *v < 24);
    let mask = 0x80 >> (bit % 8);
    let old = before[bit / 8] & mask != 0;
    let new = image[bit / 8] & mask != 0;
    assert_eq!(new, old || (bit >= at && bit < at + count));
}
/// Two entries never pass the computed size and the image ends dark.
#[kani::proof]
#[kani::unwind(12)]
fn image_bounds() {
    let m = Modulator::new(1_000_000, 60_000, 2).unwrap();
    let pattern: [u32; 2] = kani::any();
    kani::assume(pattern[0] <= 40 && pattern[1] <= 24);
    let mut buffer = [0xff; 16];
    let size = m.size(&pattern).unwrap();
    assert!(size <= 16);
    let image = m.encode(&pattern, &mut buffer).unwrap().bytes();
    assert_eq!(image.len(), size);
    assert_eq!(image[size - 1], 0);
}
