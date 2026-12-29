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

/// The settle count is the time in whole steps of `SETTLE`, or an error where it
/// does not fit. Equal divisions are slow to compare, the more so the larger
/// the count: one proof for each range, the last one without an end.
#[kani::proof]
#[kani::unwind(3)]
#[kani::solver(kissat)]
fn settle_conversion_never_truncates() {
    settle_conversion(0, 16_384);
}
#[kani::proof]
#[kani::unwind(3)]
#[kani::solver(kissat)]
fn long_settle_conversion_never_truncates() {
    settle_conversion(16_384, 32_768);
}
#[kani::proof]
#[kani::unwind(3)]
#[kani::solver(kissat)]
fn longest_settle_conversion_never_truncates() {
    settle_conversion(32_768, 65_536);
}
#[kani::proof]
#[kani::unwind(3)]
fn settle_conversion_refuses_the_rest() {
    let raw = kani::any();
    kani::assume(raw >= 65_536 * SETTLE);
    let lanes = Lanes::new(if kani::any() { Phy::Dphy } else { Phy::Cphy }, &[0]).unwrap();
    assert!(Input::from_techpack(lanes, 1, raw).is_err());
}
const SETTLE: u64 = 200_000_000;
fn settle_conversion(least: u64, end: u64) {
    let lanes = Lanes::new(if kani::any() { Phy::Dphy } else { Phy::Cphy }, &[0]).unwrap();
    let raw: u64 = kani::any();
    kani::assume(raw >= least * SETTLE && raw < end * SETTLE);
    if let Ok(input) = Input::from_techpack(lanes, 1, raw) {
        assert_eq!(u64::from(input.settle), raw / SETTLE);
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

/// Every rate lands in the first covering row, for every board.
#[kani::proof]
#[kani::unwind(15)]
fn v24_rate_rows_are_total_and_ordered() {
    use crate::v24::{Board, Tuning, wire::MAX_TRIO_RATE};
    let rate: u64 = kani::any();
    let board = match kani::any::<u8>() {
        0 => Board::Reference,
        1 => Board::InfinitiMain,
        _ => Board::InfinitiTele,
    };
    let row = Tuning::for_rate(board, rate);
    assert_eq!(row.is_ok(), rate > 0 && rate <= MAX_TRIO_RATE);
    if let Ok(t) = row {
        assert_eq!(t.pulse == 0, rate > 3_876_000_000);
        assert_eq!(t.boost != 0, rate > 7_980_000_000);
    }
}

/// Two D-PHY sensors never share a bank, and every word stays in its bank.
#[kani::proof]
#[kani::unwind(6)]
fn v24_split_lanes_are_disjoint() {
    use crate::v24::{Board, Config, Source, regs};
    let source = |order: &[u8]| Source {
        input: Input {
            lanes: Lanes::new(Phy::Dphy, order).unwrap(),
            data_rate: 1,
            settle: kani::any::<u8>().into(),
        },
        skew: kani::any(),
    };
    let cfg = Config {
        second: Some(source(&[2])),
        ..Config::new(Board::Reference, source(&[0, 1]))
    };
    let p = cfg.plan().unwrap();
    assert_eq!(p.lanes(1).unwrap() & p.lanes(2).unwrap(), 0);
    assert_eq!(p.lanes(3).unwrap(), 0xd5);
    assert_eq!(p.release(), 0);
    let bank: usize = kani::any();
    let offset: usize = kani::any();
    kani::assume(bank < 8 && offset < regs::BANK && offset % 4 == 0);
    let word = regs::lane(bank, offset).offset;
    assert!(word < 0x1000 && word / regs::BANK == bank);
}
