//! Device time services. Linux `ufs_init_rtc`, `ufshcd_update_rtc`
//! and `ufshcd_set_timestamp_attr`. Wall time is an explicit caller
//! input. Query pacing still uses the HAL's monotonic clock.

use super::{Maintenance, attr};
use crate::{
    DevQuirks, DeviceInfo, Fault, Invalid, Queue, Result, Unsupported, ctrl::Idn,
    wire::desc::flag_idn,
};
use hw::{DmaBuffer, Hal, Mmio};

/// 2010-01-01 UTC in seconds since the Unix epoch.
pub const ABSOLUTE_BASE: u64 = 1_262_304_000;

/// Caller-owned baseline for `dSecondsPassed`. Relative intervals
/// advance the device's clock, so cancellation during a write leaves
/// delivery uncertain until the caller establishes a new baseline.
#[derive(Debug)]
pub struct Rtc {
    absolute: bool,
    baseline: u64,
    uncertain: bool,
}

impl Rtc {
    /// Absolute RTCs start in 2010. Linux initializes the relative
    /// reference to Unix time zero. Use [`Self::relative_since`] if
    /// the last successful relative update is already known.
    #[must_use]
    pub const fn new(info: &DeviceInfo) -> Self {
        let absolute = info.device.periodic_rtc_update & (1 << 9) != 0;
        Self {
            absolute,
            baseline: if absolute { ABSOLUTE_BASE } else { 0 },
            uncertain: false,
        }
    }

    /// Re-establish a relative time base after a reset or recovery.
    /// The caller must resolve any uncertain update first.
    #[must_use]
    pub const fn relative_since(baseline: u64) -> Self {
        Self {
            absolute: false,
            baseline,
            uncertain: false,
        }
    }

    /// Last definite reference in Unix seconds. `None` means that a
    /// write may have completed after loss of its acknowledgement.
    #[must_use]
    pub const fn baseline(&self) -> Option<u64> {
        if self.uncertain {
            None
        } else {
            Some(self.baseline)
        }
    }

    /// Compute a representable interval without modifying state.
    pub fn interval(&self, unix_seconds: u64) -> Result<u32> {
        let base = self.baseline().ok_or(Fault::RtcAmbiguous)?;
        let n = unix_seconds.checked_sub(base).ok_or(Invalid::Rtc)?;
        u32::try_from(n).map_err(|_| Invalid::Rtc.into())
    }
}
impl<M: Mmio, P, H: Hal + ?Sized, Q: Queue, D: DmaBuffer> Maintenance<'_, M, P, H, Q, D> {
    /// Update the RTC while the device is idle. Absolute times are
    /// measured from 2010. Relative intervals advance the baseline on
    /// acknowledgement. A timeout or cancellation is never replayed.
    pub async fn update_rtc(&mut self, rtc: &mut Rtc, unix_seconds: u64) -> Result<u32> {
        self.idle()?;
        if Rtc::new(self.info).absolute != rtc.absolute {
            return Err(Invalid::Rtc.into());
        }
        let n = rtc.interval(unix_seconds)?;
        if self.flag(flag_idn::BUSY_RTC, 0).await? {
            return Err(Fault::Busy.into());
        }
        rtc.uncertain = !rtc.absolute;
        self.write_once(attr::SECONDS_PASSED, 0, n).await?;
        if !rtc.absolute {
            rtc.baseline = unix_seconds;
        }
        rtc.uncertain = false;
        Ok(n)
    }

    /// Write the UFS 4.0 timestamp in nanoseconds since the Unix epoch.
    /// Respect both the device version and the no-timestamp quirk.
    pub async fn set_timestamp(&mut self, unix_nanoseconds: u64) -> Result<()> {
        if !self.info.device.timestamp_supported()
            || self.info.quirks.contains(DevQuirks::NO_TIMESTAMP_SUPPORT)
        {
            return Err(Unsupported::Timestamp.into());
        }
        self.c
            .query_attr_qword(
                self.h,
                self.dev,
                self.q,
                Idn::new(attr::TIMESTAMP),
                Some(unix_nanoseconds),
            )
            .await?;
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn rtc_intervals_do_not_wrap() {
    let base: u64 = kani::any();
    let now: u64 = kani::any();
    let n = Rtc::relative_since(base).interval(now);
    assert_eq!(n.is_ok(), now >= base && now - base <= u64::from(u32::MAX));
    if let Ok(dt) = n {
        assert_eq!(base + u64::from(dt), now);
    }
}
