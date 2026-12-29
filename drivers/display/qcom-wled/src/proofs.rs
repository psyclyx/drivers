//! Brightness and timing bounds.
use crate::{Width, wire};
#[kani::proof]
fn levels() {
    let n: u16 = kani::any();
    let w = if kani::any() {
        Width::Bits12
    } else {
        Width::Bits15
    };
    if let Some(level) = w.level(n) {
        assert!(level >= n && level <= w.max_level());
        assert_eq!(n == 0, level == 0);
        assert_eq!(w.level(level), Some(level));
    } else {
        assert!(n > w.max_level());
    }
}
#[kani::proof]
fn alarm_timer() {
    let timer: u8 = kani::any();
    let ms = wire::debounce(timer);
    assert!(ms >= 1 && ms <= 24);
    assert_eq!(ms, wire::debounce(timer & 7));
}

#[kani::proof]
fn pulse_timers() {
    let profile = |timer_ms| crate::Profile {
        ma: 5,
        step_us: 50,
        timer_ms,
    };
    let f = crate::Flash {
        leds: 1,
        torch: profile(kani::any()),
        flash: profile(kani::any()),
    };
    if let Ok(bits) = f.timers() {
        assert_eq!(bits & 0x88, 0);
        assert_eq!(Some(bits >> 4), f.torch.timer());
        assert_eq!(Some(bits & 7), f.flash.timer());
    } else {
        assert!(f.torch.timer().is_none() || f.flash.timer().is_none());
    }
}

#[kani::proof]
#[kani::stub(u32::div_ceil, hw::stubs::div_ceil_u32)]
fn conservative_gauge_rounding() {
    let b = charger::Battery {
        ocv_uv: kani::any(),
        resistance_uohm: kani::any(),
        load_ua: kani::any(),
    };
    let converted = crate::Battery::try_from(b);
    assert_eq!(
        converted.is_ok(),
        b.ocv_uv >= 1000
            && b.ocv_uv < 65_536_000
            && b.resistance_uohm != 0
            && b.resistance_uohm <= 65_535_000
            && b.load_ua <= 65_535_000
    );
    if let Ok(v) = converted {
        let voltage = u32::from(v.ocv_mv) * 1000;
        let resistance = u32::from(v.resistance_mohm) * 1000;
        let current = i32::from(v.load_ma) * 1000;
        assert!(voltage <= b.ocv_uv && b.ocv_uv - voltage < 1000);
        assert!(resistance >= b.resistance_uohm && resistance - b.resistance_uohm < 1000);
        assert!(current >= b.load_ua && current - b.load_ua.max(0) < 1000);
    }
}
