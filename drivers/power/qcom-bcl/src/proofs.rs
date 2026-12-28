//! Bounds for all raw current readings and comparator codes.
use crate::{Range, Scale, wire::voltage};
#[kani::proof]
fn signed_samples() {
    let raw: u8 = kani::any();
    let range = match kani::any::<u8>() {
        0 => Range::Nominal,
        1 => Range::Double,
        _ => Range::Extended,
    };
    let scale = Scale {
        range,
        qg: kani::any(),
        unshifted: kani::any(),
        ccm: kani::any(),
    };
    let ma = scale.current(raw);
    assert_eq!(ma < 0, raw >= 128);
    assert_eq!(ma == 0, raw == 0);
}
#[kani::proof]
fn voltage_order() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    if a < b {
        assert!(voltage(a) < voltage(b));
    }
    let t = Scale::PMIC5.voltage_trips([0, a, b]);
    assert!(t.low <= 3600 && t.severe <= 3600);
}

#[kani::proof]
fn capacity_range() {
    let p: u8 = kani::any();
    if let Ok(d) = crate::soc::depletion(p) {
        assert!(p <= 100 && d <= 100 && d + p == 100);
    } else {
        assert!(p > 100);
    }
}

#[kani::proof]
fn independent_limit() {
    use crate::CurrentTrip::{High, Severe};
    let live: [u8; 2] = kani::any();
    let boot: [u8; 2] = kani::any();
    let value: Option<u32> = kani::any();
    let which = if kani::any() { High } else { Severe };
    if let Ok(pair) = Scale::PMIC5.replace(live, boot, which, value) {
        let index = which.index();
        assert_eq!(pair[1 - index], live[1 - index]);
        if let Some(ma) = value {
            assert_eq!(Ok(pair[index]), Scale::PMIC5.encode(which, ma));
        } else {
            assert_eq!(pair[index], boot[index]);
        }
        if pair != boot || value.is_some() {
            assert!(
                Scale::PMIC5.threshold(High, pair[0]) < Scale::PMIC5.threshold(Severe, pair[1])
            );
        }
    }
}
#[kani::proof]
fn level_selector() {
    let id: u32 = kani::any();
    let flags: u8 = kani::any();
    let input = crate::Input::from_id(id);
    assert_eq!(input.is_some(), id < 8);
    if let Some(crate::Input::Alarm(level)) = input {
        assert_eq!(id, 5 + u32::from(level.bit()));
        assert_eq!(level.status(flags), flags & (1 << (id - 5)));
    } else {
        assert!(!(5..8).contains(&id));
    }
}

/// Revision 5 takes a voltage trip exactly inside its range, and a lower
/// voltage never gets a higher code. linux: bcl_set_adc_value.
#[kani::proof]
fn v5_voltage_trips() {
    use crate::v5::Chip;
    let (chip, low, high) = if kani::any() {
        (Chip::PMIH010X, 2250, 3600)
    } else {
        (Chip::PMH0101, 1500, 4000)
    };
    let mv: u32 = kani::any();
    let trip: usize = kani::any();
    let code = chip.encode(trip, mv);
    assert_eq!(code.is_ok(), trip < 3 && mv >= low && mv <= high);
    if let (Ok(code), true) = (code, trip != 0) {
        let back = low + 25 * u32::from(code);
        assert!(back <= mv && mv - back < 25);
    }
}
