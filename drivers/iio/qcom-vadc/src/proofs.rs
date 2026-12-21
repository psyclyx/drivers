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

#[kani::proof]
fn cp_thermometer() {
    use crate::scale::{Divider, Temperature};
    let code: u16 = kani::any();
    let t = Temperature::Smb1398.convert(code, Divider::UNITY).unwrap();
    assert!((-268_235..=360_000).contains(&t));
    let uv = Divider::UNITY.voltage(code).unwrap();
    let low = (t + 268_235) * 340;
    assert!(low <= uv * 100 && low + 340 > uv * 100);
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

#[kani::proof]
#[kani::unwind(10)]
fn thermal_polarity() {
    use crate::ntc::{Scale, Trips};
    let cold: bool = kani::any();
    let hot: bool = kani::any();
    let timer: u8 = kani::any();
    for (scale, lo, hi) in [(Scale::Tm5, 5240, 24_908), (Scale::Tm7Linux, 3115, 14_096)] {
        let trips = Trips {
            cold: cold.then_some(-10_000),
            hot: hot.then_some(60_000),
            interval: timer,
            scale,
        };
        let result = trips.window();
        assert_eq!(result.is_ok(), timer < 4 && (cold || hot));
        if let Ok(window) = result {
            assert_eq!(window.interval, timer);
            assert_eq!(window.low, hot.then_some(lo));
            assert_eq!(window.high, cold.then_some(hi));
        }
    }
}
