use crate::{
    Demand, Trip,
    timing::{deadline, sample},
};
use hw::Instant;
#[kani::proof]
fn hysteresis() {
    let high: i32 = kani::any();
    let low: i32 = kani::any();
    let reading: i32 = kani::any();
    if let Ok(t) = Trip::new(high, low) {
        assert!(high > low);
        assert_eq!(t.classify(None, Demand::Cool), Demand::Unavailable);
        assert_eq!(
            t.classify(Some(reading), Demand::Cool).blocked(),
            reading >= high
        );
        assert_eq!(
            t.classify(Some(reading), Demand::Hot).blocked(),
            reading > low
        );
    } else {
        assert!(high <= low);
    }
}
#[kani::proof]
fn held_unplug() {
    let first: u64 = kani::any();
    let last: u64 = kani::any();
    let interval: u64 = kani::any();
    let mut unplug = None;
    assert!(!sample(
        &mut unplug,
        Instant::from_nanos(first),
        false,
        interval
    ));
    let present = kani::any();
    let release = sample(&mut unplug, Instant::from_nanos(last), present, interval);
    assert_eq!(release, !present && last.saturating_sub(first) > interval);
    assert_eq!(unplug.is_none(), present);
}
#[kani::proof]
fn no_early_alarm() {
    let start: u64 = kani::any();
    let delay: u64 = kani::any();
    let result = deadline(Instant::from_nanos(start), delay);
    match result {
        Ok(end) => {
            assert!(end.as_nanos() >= start);
            assert_eq!(end.as_nanos() - start, delay);
        }
        Err(_) => assert!(start > u64::MAX - delay),
    }
}
