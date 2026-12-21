use crate::{Limits, Rail, Retries, Timeouts, wire};

#[kani::proof]
fn ldo_voltage() {
    let i: usize = kani::any();
    kani::assume(i < 7);
    let r = Rail::ALL[i];
    let min: u32 = kani::any();
    let max: u32 = kani::any();
    let cfg = Limits::linux(r);
    let low = cfg.min_uv.max(min);
    let high = cfg.max_uv.min(max);
    if let Some(s) = cfg.select(r, min, max) {
        assert!(s.uv >= low && s.uv <= high && s.uv % 8000 == 0);
        assert_eq!(r.range().list(s.selector), Some(s.uv));
        assert!(s.uv - 8000 < low);
        assert_eq!(cfg.input_uv(s.uv), Some(s.uv + cfg.dropout_uv));
    } else {
        assert!(low > high || low.div_ceil(8000) > high / 8000);
    }
}
#[kani::proof]
fn slew_and_startup() {
    let uv: u32 = kani::any();
    kani::assume(uv <= 3_400_000);
    let step: u8 = kani::any();
    let rate = wire::slew(step);
    assert_eq!(rate << u32::from(step & 3), 38_400);
    let timing = Timeouts::LINUX.ready_bound(Retries::LINUX, uv, step);
    let period = timing.poll.as_micros() as u32;
    assert!(period >= 20 && period <= 729);
    assert_eq!(timing.limit.as_micros(), u128::from(10 * period));
    assert!((period - 20) * rate >= uv);
    if uv != 0 {
        assert!((period - 21) * rate < uv);
    }
}
#[kani::proof]
fn fields() {
    let i: usize = kani::any();
    kani::assume(i < 7);
    let rail = Rail::ALL[i];
    assert_eq!(usize::from(rail.page()), 0x40 + i);
    assert_eq!(rail.bit(), 1 << i);
    assert_eq!(usize::from(rail.number()), i + 1);
    let limits = Limits::linux(rail);
    let load: u32 = kani::any();
    assert_eq!(limits.drive(load).code() == 7, load >= limits.hpm_min_ua);
    let flags: u8 = kani::any();
    let enable: bool = kani::any();
    let reading = wire::Reading::decode(enable, flags);
    assert_eq!(
        reading.faults.contains(regulator::Faults::OVER_CURRENT),
        flags & 32 != 0
    );
    assert_eq!(
        reading.status == regulator::Status::Error,
        enable && flags & 0xa0 != 0x80
    );
}
