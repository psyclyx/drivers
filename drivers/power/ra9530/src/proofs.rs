use crate::{
    channel::{CAPACITY, Kind, header},
    wire,
};
#[kani::proof]
fn cc_header() {
    let len: usize = kani::any();
    let kind = if kani::any() {
        Kind::Authentication
    } else {
        Kind::Data
    };
    if let Some([a, b]) = header(kind, len) {
        assert!(len >= 1 && len <= CAPACITY);
        assert_eq!((usize::from(a & 7) << 8) | usize::from(b), len);
        assert_eq!(a >> 3, kind as u8);
    } else {
        assert!(len == 0 || len > CAPACITY)
    }
}
#[kani::proof]
fn wpc() {
    let h: u8 = kani::any();
    let n = wire::message_len(h);
    assert!((1..=27).contains(&n));
    assert_eq!(wire::power_code(wire::power_mw(h)), (h != 0).then_some(h));
    if h < 255 {
        assert!(wire::message_len(h + 1) >= n);
    }
}
#[kani::proof]
fn period() {
    let khz: u16 = kani::any();
    if let Some(v) = wire::period(khz) {
        let k = u32::from(khz);
        assert!((u32::from(v) + 1) * k <= 60_000);
        assert!((u32::from(v) + 2) * k > 60_000);
    } else {
        assert!(khz == 0 || khz > 60_000)
    }
}
#[kani::proof]
fn supported_pin() {
    use crate::outputs::Pin;
    let index: u8 = kani::any();
    if let Ok(pin) = Pin::decode(index) {
        assert_eq!(pin as u8, index);
        assert!(matches!(index, 1 | 3..=7 | 15));
    } else {
        assert!(!matches!(index, 1 | 3..=7 | 15));
    }
}
#[kani::proof]
fn rail_interlock() {
    use crate::outputs::{Rail, signal};
    let before = match kani::any::<u8>() {
        0 => Rail::Unavailable,
        1 => Rail::Waiting,
        2 => Rail::Ready,
        _ => Rail::Retry,
    };
    let ready = kani::any();
    let high = kani::any();
    let active = kani::any();
    if let Ok(after) = signal(before, ready, high, active) {
        if after == Rail::Ready {
            assert!(matches!(before, Rail::Waiting | Rail::Ready) && high);
        }
        if before == Rail::Ready && ready && !high && active {
            assert_eq!(after, Rail::Retry);
        }
        if !ready && !high {
            assert_eq!(after, Rail::Unavailable);
        }
    } else {
        assert!(ready && high && matches!(before, Rail::Retry | Rail::Unavailable));
    }
}
#[kani::proof]
fn hysteresis_window() {
    let uv: u32 = kani::any();
    let index = usize::from(kani::any::<u8>());
    let current = Some(index);
    assert!(crate::supply::threshold(uv, index, current) >= uv);
    assert!(crate::supply::threshold(uv, index, Some(index + 1)) <= uv);
    assert_eq!(crate::supply::threshold(uv, index, None), uv);
}
