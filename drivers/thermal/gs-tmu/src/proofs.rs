//! Wire representation invariants.
use crate::{
    governor::Point,
    wire::{Op, Request},
};
#[kani::proof]
fn lut_round_trip() {
    let point = Point {
        temperature: kani::any(),
        state: kani::any(),
    };
    assert_eq!(Point::from_bits(point.bits()), point);
}
#[kani::proof]
fn fields() {
    let r = Request {
        op: Op::Stats,
        zone: kani::any(),
        sub: kani::any(),
        index: kani::any(),
        data: kani::any(),
    };
    let words = r.words();
    assert_eq!(words[0], 0);
    assert_eq!(words[1].to_le_bytes(), [0x35, r.index, r.zone, r.sub]);
    assert_eq!(u64::from(words[2]) | (u64::from(words[3]) << 32), r.data);
}

#[kani::proof]
fn thresholds() {
    let on: u8 = kani::any();
    let off: u8 = kani::any();
    let temperature: u8 = kani::any();
    let band = crate::calibration::Threshold::new(u32::from(on), u32::from(off));
    assert_eq!(band.is_ok(), on != 0 && off <= on);
    if let Ok(b) = band {
        assert!(!b.active(false, temperature) || b.active(true, temperature));
        if temperature >= on {
            assert!(b.active(false, temperature));
        }
        if temperature < off {
            assert!(!b.active(true, temperature));
        }
    }
}
#[kani::proof]
fn budget() {
    let gains = crate::pi::Gains {
        over: 80,
        under: 12,
        integral: 4,
        max_q10: 2048,
        cutoff: 6,
        sustainable: 1000,
    };
    let mut pi = crate::pi::Pi::new(gains).unwrap();
    let ceiling: u32 = kani::any();
    let temp = u32::from(kani::any::<u8>()) * 1000;
    let active = pi.update(true, temp.cast_signed(), Some(40_000), 70_000, ceiling);
    assert_eq!(active.active, temp >= 40_000);
    assert!(active.mw <= ceiling);
    assert_eq!(pi.update(false, kani::any(), None, 0, ceiling).mw, ceiling);
}
#[kani::proof]
fn selection() {
    let gains = crate::pi::Gains {
        over: 32,
        under: 10,
        integral: 8,
        max_q10: 1024,
        cutoff: 10,
        sustainable: 750,
    };
    let step = kani::any();
    let pi = kani::any();
    let lut = kani::any();
    let hard = kani::any();
    let early = kani::any();
    let s = crate::pi::Selection {
        stepwise: step,
        temperature_table: lut,
        hard_limit: hard,
        pi: if pi {
            Some((
                gains,
                if early {
                    Some(crate::pi::Early {
                        offset: 2,
                        gain: 33,
                    })
                } else {
                    None
                },
            ))
        } else {
            None
        },
    };
    let v = s.bits().unwrap();
    assert_eq!(v & 1 != 0, step);
    assert_eq!(v & 2 != 0, pi);
    assert_eq!(v & 4 != 0, lut);
    assert_eq!(v & 8 != 0, hard);
    assert_eq!(v & 16 != 0, pi && early);
    assert!(v < 32);
}

#[kani::proof]
fn mpmm() {
    use crate::mpmm::{Bank, Cluster};
    let cpus: u32 = kani::any();
    let selected: u32 = kani::any();
    let cluster = Cluster::new(Bank::Middle, cpus);
    if cpus == 0 {
        assert!(cluster.is_err());
        return;
    }
    let shift = cpus.trailing_zeros();
    if cpus.leading_zeros() + shift < 24 {
        assert!(cluster.is_err());
        return;
    }
    let cluster = cluster.unwrap();
    let local = cluster.local(selected);
    if selected & !cpus != 0 {
        assert!(local.is_err());
    } else {
        assert_eq!(u32::from(local.unwrap()) << shift, selected);
    }
}

#[kani::proof]
fn offset() {
    let celsius: u8 = kani::any();
    let change: i32 = kani::any();
    let mc = i64::from(celsius) * 1000 + i64::from(change);
    let result = crate::calibration::adjusted(celsius, change);
    if let Ok(c) = result {
        let first = i64::from(c) * 1000;
        assert!(mc >= first && mc < first + 1000);
    } else {
        assert!(!(0..256_000).contains(&mc));
    }
}
