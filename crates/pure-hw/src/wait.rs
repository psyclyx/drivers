//! Bounded polling with a timeout.

use core::time::Duration;

use crate::error::Timeout;
use crate::hal::Hal;

/// Poll `probe` until it returns `Some`, sleeping `interval` between
/// attempts, for at most `timeout`.
///
/// `probe` is called once before the first sleep and once more after the
/// deadline passes, so a condition that becomes true at the last moment is
/// still observed. `timeout` and `interval` of zero are allowed.
///
/// The deadline is measured on [`Hal::now`], never on the number of sleeps,
/// so a caller whose sleep is imprecise still gets the requested bound.
pub async fn wait_for<H: Hal + ?Sized, T>(
    hal: &H,
    timeout: Duration,
    interval: Duration,
    mut probe: impl FnMut() -> Option<T>,
) -> Result<T, Timeout> {
    let deadline = hal.now() + timeout;
    loop {
        if let Some(v) = probe() {
            return Ok(v);
        }
        if hal.now() >= deadline {
            return probe().ok_or(Timeout { after: timeout });
        }
        hal.sleep(interval).await;
    }
}
