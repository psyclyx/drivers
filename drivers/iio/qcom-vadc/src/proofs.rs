use crate::{Generation, Window, wire::Fields};
#[kani::proof]
fn request() {
    let mut data: [u8; 6] = kani::any();
    let old = data;
    let fields = Fields {
        sid: 0,
        mux: kani::any(),
        digital: kani::any::<u8>() & 0x7c,
        average: kani::any::<u8>() & 7,
        delay: kani::any::<u8>() & 15,
    };
    fields.apply(&mut data, Generation::Adc5);
    assert_eq!(data[0] & 0x83, old[0] & 0x83);
    assert_eq!(data[1] & 7, fields.average);
    assert_eq!(data[2], fields.mux);
    assert_eq!(data[3] & 15, fields.delay);
    assert!(data[4] & data[5] & 128 != 0);
}
#[kani::proof]
fn threshold() {
    let w = Window {
        low: kani::any(),
        high: kani::any(),
        interval: kani::any(),
    };
    if let Ok(buf) = w.encode() {
        assert!(w.interval < 4);
        assert!(buf[4] & 3 != 0 && buf[4] & 128 != 0);
        assert_eq!(buf[4] & 1 != 0, w.low.is_some());
        assert_eq!(buf[4] & 2 != 0, w.high.is_some());
        assert!(u16::from_le_bytes([buf[0], buf[1]]) <= u16::from_le_bytes([buf[2], buf[3]]));
    }
}

/// The highest input a code can stand for, in microvolts.
const MAX_PIN_UV: i64 = 2_125_886;

/// A code stands for zero to 2.13 V, rounded down, and a negative one for
/// zero. The full scale is a variable with one value: that makes the solver
/// multiply the way it divides.
#[kani::proof]
fn pin_voltage() {
    use crate::scale::{Divider, FULL_SCALE, REFERENCE};
    let raw = kani::any::<u16>() & 0x7fff;
    assert_eq!(Divider::pin_uv(raw + 0x8000), 0);
    let uv = Divider::pin_uv(raw);
    assert!((0..=MAX_PIN_UV).contains(&uv));
    let scale: u64 = kani::any();
    kani::assume(scale == u64::from(FULL_SCALE));
    let exact = u64::from(raw) * u64::from(REFERENCE);
    let whole = uv.cast_unsigned() * scale;
    assert!(whole <= exact && exact - whole < scale);
}

/// That voltage is what an input without a prescale reads, and what the
/// thermometer starts from.
#[kani::proof]
#[kani::stub(crate::scale::Divider::pin_uv, unscaled)]
#[kani::stub(crate::scale::smb1398, pin_only)]
fn pin_voltage_is_used() {
    use crate::scale::{Divider, Temperature};
    let code: u16 = kani::any();
    let uv = Ok(i32::from(code));
    assert_eq!(Divider::UNITY.voltage(code), uv);
    assert_eq!(Temperature::Smb1398.convert(code, Divider::UNITY), uv);
}

fn unscaled(code: u16) -> i64 {
    i64::from(code)
}

fn pin_only(pin_uv: i64, divider: crate::scale::Divider) -> crate::Result<i32> {
    assert_eq!(divider, crate::scale::Divider::UNITY);
    Ok(pin_uv as i32)
}

/// From any such voltage comes a temperature in range, one unit of it for
/// every 3.4 uV, rounded down.
#[kani::proof]
fn cp_thermometer() {
    use crate::scale::{Divider, smb1398};
    let uv = i64::from(kani::any::<u32>());
    kani::assume(uv <= MAX_PIN_UV);
    let t = smb1398(uv, Divider::UNITY).unwrap();
    assert!((-268_235..=360_000).contains(&t));
    let low = (i64::from(t) + 268_235) * 340;
    assert!(low <= uv * 100 && uv * 100 - low < 340);
}

#[kani::proof]
#[kani::unwind(4)]
fn ladder() {
    use crate::scale::Ladder;
    let a = u32::from(kani::any::<u16>());
    let b = u32::from(kani::any::<u16>());
    let c = u32::from(kani::any::<u16>());
    let d = u32::from(kani::any::<u16>());
    let bands = [(a, b), (c, d)];
    let ladder = Ladder::new(&bands);
    assert_eq!(ladder.is_ok(), a <= b && b <= c && c <= d);
    if let Ok(ladder) = ladder {
        let uv: u32 = kani::any();
        let mv = uv / 1000;
        let expected = if a <= mv && mv <= b {
            Some(0)
        } else if c <= mv && mv <= d {
            Some(1)
        } else {
            None
        };
        assert_eq!(ladder.select(uv), expected);
    }
}

#[kani::proof]
fn calibrated_voltage() {
    use crate::{Calibration, Channel, Fault, Sampling, channel::Voltage, scale::Divider};
    let input = Voltage {
        channel: Channel {
            id: 0,
            calibration: Calibration::Absolute,
            fresh: true,
            settle_us: 0,
            sampling: Sampling {
                decimation: 250,
                average: 1,
            },
        },
        divider: Divider::new(1, 4).unwrap(),
    };
    let raw: u16 = kani::any();
    let result = input.scale(raw);
    if raw == 0x8000 {
        assert_eq!(result, Err(Fault::Data.into()));
    } else if raw > 0x8000 {
        assert_eq!(result, Ok(0));
    } else {
        let uv = result.unwrap();
        assert!(uv < 9_000_000);
        assert!(uv % 4 == 0);
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn trip_flags() {
    use crate::{Invalid, Irq, ntc::Scale};
    let irq = Irq {
        low: kani::any(),
        high: kani::any(),
        codes: [Some(8192); 8],
    };
    let slot: u8 = kani::any();
    let event = Scale::Tm7.event(&irq, slot);
    if slot >= 8 {
        assert_eq!(event, Err(Invalid::Window.into()));
        return;
    }
    let hot = (irq.low >> slot) & 1 == 1;
    let cold = (irq.high >> slot) & 1 == 1;
    let resolved = event.unwrap();
    assert_eq!(resolved.is_some(), hot || cold);
    if let Some(e) = resolved {
        assert_eq!((e.cold, e.hot, e.temperature), (cold, hot, 25_000));
    }
}

/// A hot trip is a low code and a cold trip a high one, each there exactly
/// when it was asked for. Every pair is taken by itself, so that the solver
/// sees constants.
#[kani::proof]
#[kani::unwind(9)]
fn thermal_polarity() {
    trip_pairs(crate::ntc::Scale::Tm5, 24_908, 5240);
}

/// The same on the ratiometric scale.
#[kani::proof]
#[kani::unwind(9)]
fn thermal_polarity_tm7() {
    trip_pairs(crate::ntc::Scale::Tm7Linux, 14_096, 3115);
}

fn trip_pairs(scale: crate::ntc::Scale, high: u16, low: u16) {
    let interval: u8 = kani::any();
    for cold in 0..2 {
        for hot in 0..2 {
            let (cold, hot) = (cold == 1, hot == 1);
            let trips = crate::ntc::Trips {
                cold: if cold { Some(-10_000) } else { None },
                hot: if hot { Some(60_000) } else { None },
                interval,
                scale,
            };
            let result = trips.window();
            assert_eq!(result.is_ok(), interval < 4 && (cold || hot));
            if let Ok(window) = result {
                assert_eq!(window.interval, interval);
                assert_eq!(window.low, hot.then_some(low));
                assert_eq!(window.high, cold.then_some(high));
            }
        }
    }
}

/// A mailbox request names the slave, bus and slot asked for and keeps the
/// reserved bits. linux: adc5_gen3_configure.
#[kani::proof]
fn mailbox_request() {
    use crate::{
        Calibration, Channel, Sampling,
        mailbox::{Model, Request},
    };
    let id: u16 = kani::any();
    let model = if kani::any() {
        Model::Gen3
    } else {
        Model::Gen4
    };
    let channel = Channel {
        id,
        calibration: Calibration::Ratiometric,
        fresh: false,
        settle_us: 200,
        sampling: Sampling {
            decimation: 1360,
            average: 16,
        },
    };
    let limit = if model == Model::Gen3 { 0x1000 } else { 0x8000 };
    match Request::new(channel, model) {
        Err(_) => assert!(id >= limit),
        Ok(r) => {
            assert!(id < limit);
            let old: [u8; 7] = kani::any();
            let mut data = old;
            let slot = kani::any::<u8>() & 7;
            let timer = kani::any();
            r.apply(slot, timer, &mut data);
            assert_eq!(u16::from(data[0] & 31), id >> 8 & 31);
            assert_eq!(u16::from(data[0] >> 5), id >> 13);
            assert_eq!((data[1], data[2]), (0x80 | slot, timer));
            assert_eq!(data[3], old[3] & 0xc3 | 0x18);
            assert_eq!(data[4], old[4] & 0x78 | 0x84);
            assert_eq!(u16::from(data[5]), id & 0xff);
            assert_eq!(data[6], old[6] & 0xf0 | 2);
        }
    }
}
/// Every accepted mailbox window can be told apart from an idle slot.
#[kani::proof]
fn mailbox_limits() {
    use crate::mailbox::Model;
    let w = Window {
        low: kani::any(),
        high: kani::any(),
        interval: kani::any(),
    };
    let model = if kani::any() {
        Model::Gen3
    } else {
        Model::Gen4
    };
    if let Ok([en, l0, l1, h0, h1]) = w.limits(model) {
        let (low, high) = (u16::from_le_bytes([l0, l1]), u16::from_le_bytes([h0, h1]));
        assert!(matches!(w.interval, 2..=4) && matches!(en, 1..=3) && low < high);
        assert_eq!(en & 1 != 0, w.low.is_some());
        assert_eq!(en & 2 != 0, w.high.is_some());
        assert!(model == Model::Gen4 || high <= 0x7fff);
    }
}
