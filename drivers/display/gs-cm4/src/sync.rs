//! Scheduling on production variable refresh modes.
//!
//! Linux `gs_dsi_cmd_align` uses the expected presentation time for an
//! asynchronous brightness change. `gs_panel_wait_for_cmd_tx_window`
//! uses a recent TE rising edge for synchronized commands. CM4 sends
//! those commands during TE low. Supply timestamps from the same
//! monotonic clock as the host, including after the display wakes.

use crate::{Error, Invalid, Result, Scan, Settings, Te};
use core::time::Duration;
use hw::{Instant, time::us};

impl Settings {
    /// Tearing-effect period in whole microseconds. Variable refresh
    /// supports both a single and a double TE for the same raster timing.
    #[must_use]
    pub const fn te_period_us(self) -> u32 {
        let hz = match self.mode.scan {
            Scan::Variable(Te::Hz240) => 240,
            _ => self.mode.rate() as u32,
        };
        1_000_000 / hz
    }
    /// Obtain the low-pulse command window for the current scan.
    /// Linux `gs_panel_vsync_start_time_us` leaves 5 percent after
    /// TE falls and a fixed guard before the next rising edge.
    pub fn command_window(self, margin: Duration) -> Result<Window> {
        self.validate()?;
        let period = us(u64::from(self.te_period_us()));
        let opens = us(u64::from(self.mode.te_us(self.features.operation)) * 105 / 100);
        let closes = period.saturating_sub(margin);
        if closes <= opens {
            return Err(Error::Invalid(Invalid::Timing));
        }
        Ok(Window { opens, closes })
    }
}

/// Usable command interval relative to a measured TE rising edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Window {
    /// Time from TE to the beginning of the command window.
    pub opens: Duration,
    /// Latest safe command start relative to TE.
    pub closes: Duration,
}

impl Window {
    /// A stale edge cannot open a later frame. Refresh the timestamp
    /// from the display IRQ source each time this is evaluated.
    #[must_use]
    pub fn contains(self, edge: Instant, now: Instant) -> bool {
        let since = now.since(edge);
        since >= self.opens && since <= self.closes && now >= edge
    }
}

/// Alignment parameters for an asynchronous brightness change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Presentation {
    /// Later of connector and compositor expected presentation times.
    pub expected: Instant,
    /// Actual frame interval in microseconds. Zero selects the current
    /// mode's nominal refresh period.
    pub interval_us: u32,
}

impl Presentation {
    /// Delay before sending a brightness command. Uses the Linux
    /// double-TE alignment rule. On a single-TE scan no delay is needed.
    pub fn delay(self, s: Settings, now: Instant, overhead: Duration) -> Result<Duration> {
        s.validate()?;
        let te = s.te_period_us();
        let frame = 1_000_000 / u32::from(s.mode.rate() as u8);
        let interval = if self.interval_us == 0 {
            frame
        } else {
            self.interval_us
        };
        if frame == te || interval < te {
            return Ok(Duration::ZERO);
        }
        if overhead >= us(u64::from(te)) {
            return Err(Error::Invalid(Invalid::Timing));
        }
        let base = self
            .expected
            .saturating_add(us(u64::from(s.mode.te_us(s.features.operation))));
        if base == now {
            return Ok(Duration::ZERO);
        }
        let delta = base.as_nanos().abs_diff(now.as_nanos()) / 1000;
        let phase = (delta % u64::from(interval)) as u32;
        Ok(us(u64::from(phase_delay(
            phase,
            interval,
            frame,
            te,
            overhead.as_micros() as u32,
            base > now,
        ))))
    }
}

// Linux gs_dsi_cmd_align. When the interval is long, defer only
// in the frame immediately before the expected gated TE.
pub(crate) const fn phase_delay(
    phase: u32,
    interval: u32,
    frame: u32,
    te: u32,
    overhead: u32,
    future: bool,
) -> u32 {
    let near = frame.saturating_add(overhead);
    if future {
        if phase < near && phase > te {
            return phase - te;
        }
        if phase < overhead {
            return phase;
        }
    } else {
        let remaining = interval.saturating_sub(phase);
        if remaining > te && remaining <= near {
            return remaining - te;
        }
        if remaining < overhead {
            return remaining;
        }
    }
    0
}
