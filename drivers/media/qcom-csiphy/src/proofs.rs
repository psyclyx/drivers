//! Receiver masks and counter encoding.
use crate::{Band, Config, Input, Irq};
use csi2::{Lanes, Phy};

#[kani::proof]
fn complete_tuning_bands() {
    let rate: u64 = kani::any();
    let band = Band::for_rate(rate);
    assert_eq!(band.is_ok(), rate > 0 && rate <= 10_260_000_000);
    if let Ok(b) = band {
        assert!((1..=3).contains(&b.divider()));
        assert_eq!(b.divider() == 3, rate <= 5_700_000_000);
        assert_eq!(b.divider() == 1, rate > 7_980_000_000);
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn ordinary_lane_masks_have_no_overlap() {
    let phy = if kani::any() { Phy::Dphy } else { Phy::Cphy };
    let order: [u8; 4] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 4);
    if let Some(lanes) = Lanes::new(phy, &order[..n]) {
        let input = Input {
            lanes,
            data_rate: 1,
            settle: 5,
        };
        let bits = input.enable(false).unwrap();
        match phy {
            Phy::Dphy => {
                assert_eq!(bits & 0xaa, 0x80);
                assert_eq!(bits.count_ones(), n as u32 + 1);
            }
            Phy::Cphy => {
                assert_eq!(bits & 0xd5, 0);
                assert_eq!(bits.count_ones(), n as u32);
            }
        }
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn split_inputs_drive_independent_clocks() {
    let first = Input {
        lanes: Lanes::new(Phy::Dphy, &[0, 1]).unwrap(),
        data_rate: 1,
        settle: kani::any::<u8>().into(),
    };
    let other = Input {
        lanes: Lanes::new(Phy::Dphy, &[2]).unwrap(),
        data_rate: 1,
        settle: kani::any::<u8>().into(),
    };
    let cfg = Config {
        additional: [Some(other), None],
        ..Config::new(first)
    };
    let p = cfg.plan().unwrap();
    assert_eq!(p.lanes(1).unwrap(), 0x85);
    assert_eq!(p.lanes(2).unwrap(), 0x50);
    assert_eq!(p.lanes(3).unwrap(), 0xd5);
    assert_eq!(p.settle()[6], other.settle);
    assert_eq!(p.settle()[7], first.settle);
}

#[kani::proof]
#[kani::unwind(3)]
fn settle_conversion_never_truncates() {
    let lanes = Lanes::new(if kani::any() { Phy::Dphy } else { Phy::Cphy }, &[0]).unwrap();
    let raw: u64 = kani::any();
    if let Ok(input) = Input::from_techpack(lanes, 1, raw) {
        assert_eq!(u64::from(input.settle), raw / 200_000_000);
        if lanes.phy() == Phy::Dphy {
            assert!(input.settle < 256);
        }
    }
}

#[kani::proof]
#[kani::unwind(13)]
fn pending_diagnostics_accumulate() {
    let a: [u8; 11] = kani::any();
    let b: [u8; 11] = kani::any();
    let mut irq = Irq { status: a };
    irq.merge(Irq { status: b });
    let index: usize = kani::any();
    kani::assume(index < 11);
    assert_eq!(irq.status[index], a[index] | b[index]);
}

#[kani::proof]
#[kani::unwind(6)]
fn secure_mask_fits_its_own_phy_byte() {
    let index: u8 = kani::any();
    let phy = if kani::any() { Phy::Cphy } else { Phy::Dphy };
    let order: [u8; 4] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 4);
    if let Some(lanes) = Lanes::new(phy, &order[..n]) {
        let mask = crate::secure::lane_mask(index, lanes);
        assert_eq!(mask.is_some(), index < 6);
        if let Some(mask) = mask {
            let bits = match phy {
                Phy::Cphy => 0x07u64,
                Phy::Dphy => 0x78u64,
            };
            assert_eq!(mask & !(bits << (index * 8)), 0);
            assert_eq!(mask.count_ones(), lanes.count() as u32);
            let n: u8 = kani::any();
            kani::assume(n < lanes.count());
            let n = lanes.physical(n).unwrap();
            assert_ne!(
                mask & (1u64 << (index * 8 + n + if phy == Phy::Dphy { 3 } else { 0 })),
                0
            );
        }
    }
}
