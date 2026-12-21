//! Low-power touch wake notifications and wake contact suppression.
//!
//! linux: goog_touch_interface.c goog_notify_lptw_triggered,
//! goog_save_tracking_slot, goog_track_lptw_slot, goog_report_lptw_cancel.
//!
//! Deliver [`Watcher::gesture`] immediately while draining or acquiring.
//! After the panel resumes, [`Watcher::arm`] and schedule a timer for
//! [`Watcher::deadline`]. Submit only complete, ordered [`Frame`] values
//! through [`Watcher::frame`] before updating the host tracker. Serialize
//! frame and timeout callbacks. Reset before the next suspend or on loss.
//! The host maps notices to its fingerprint sideband in native coordinates
//! and owns any input cancellation suggested by [`Fallback`].

use crate::{Gesture, Invalid, Owner, Result, panel::Active};
use core::time::Duration;
use hw::{Instant, time::ms};
use touch::{Contact, Frame, SLOTS};

/// Tracking rectangle in native panel units. A new contact must be
/// strictly inside. A tracked contact can stay on the boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Area {
    /// Left boundary.
    pub min_x: u16,
    /// Right boundary.
    pub max_x: u16,
    /// Top boundary.
    pub min_y: u16,
    /// Bottom boundary.
    pub max_y: u16,
}
impl Area {
    fn candidate(self, c: &Contact) -> bool {
        self.min_x < c.x && c.x < self.max_x && self.min_y < c.y && c.y < self.max_y
    }
    fn outside(self, c: Contact) -> bool {
        c.x < self.min_x || c.x > self.max_x || c.y < self.min_y || c.y > self.max_y
    }
}

/// Host timer policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Wait for a frame after the panel is ready.
    pub first_frame: Duration,
    /// Allow fallback cancellation within this time of the bus grant.
    pub fallback: Duration,
}
impl Timing {
    /// linux: goog_pm_resume, goog_report_lptw_cancel.
    pub const LINUX: Self = Self {
        first_frame: ms(40),
        fallback: ms(500),
    };
}

/// Fingerprint sideband update. Coordinates follow the tracked slot
/// until it lifts or leaves the region. Axis lengths and signed angle
/// come from the original hub packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Notice {
    /// Hub event adjusted with the most recent tracked coordinates.
    pub contact: Gesture,
    /// True on initial contact, false on release.
    pub down: bool,
}

/// Advisory cancellation when the host's release notifier fails.
/// Linux uses the middle of the configured region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fallback {
    /// Slot to cancel.
    pub slot: u8,
    /// Horizontal midpoint.
    pub x: u16,
    /// Vertical midpoint.
    pub y: u16,
}

/// One active low-power contact per touch controller.
#[must_use]
pub struct Watcher {
    area: Area,
    timing: Timing,
    down: Option<Gesture>,
    slot: Option<u8>,
    first: Option<Instant>,
    until: Instant,
}
impl Watcher {
    /// Check for a nonempty strict interior and positive first-frame window.
    pub fn new(area: Area, timing: Timing) -> Result<Self> {
        if area.max_x.saturating_sub(area.min_x) < 2
            || area.max_y.saturating_sub(area.min_y) < 2
            || timing.first_frame.is_zero()
        {
            return Err(Invalid::Tracking.into());
        }
        Ok(Self {
            area,
            timing,
            down: None,
            slot: None,
            first: None,
            until: Instant::from_nanos(0),
        })
    }
    /// First verified hub event for this wake. Ignore duplicate reports,
    /// negative statuses and contacts during tracking.
    pub fn gesture(&mut self, g: Gesture) -> Option<Notice> {
        if g.status != 0 || self.down.is_some() || self.slot.is_some() {
            return None;
        }
        self.down = Some(g);
        Some(Notice {
            contact: g,
            down: true,
        })
    }
    /// Set the first-frame timer if this acquisition reported a wake.
    /// An unconfirmed event is balanced immediately with an up notice.
    pub fn arm(&mut self, active: Active, now: Instant) -> Option<Notice> {
        if active.grant.owner != Owner::Host || !active.grant.woke {
            return self.reset();
        }
        self.slot = None;
        self.until = active.claimed_at.saturating_add(self.timing.fallback);
        self.first = Some(now.saturating_add(self.timing.first_frame));
        None
    }
    /// Host timer deadline. Cancel the timer when this becomes empty.
    pub const fn deadline(&self) -> Option<Instant> {
        self.first
    }
    /// Slot suppressed until lift, including after leaving the rectangle.
    pub const fn tracked(&self) -> Option<u8> {
        self.slot
    }
    fn release(&mut self) -> Option<Notice> {
        self.down.take().map(|contact| Notice {
            contact,
            down: false,
        })
    }
    /// Release any remaining contact and clear all filtering.
    pub fn reset(&mut self) -> Option<Notice> {
        self.slot = None;
        self.first = None;
        self.release()
    }
    fn cancel(
        &mut self,
        now: Instant,
        slot: Option<u8>,
        notify: impl FnOnce(Notice) -> bool,
    ) -> Option<Fallback> {
        let release = self.reset()?;
        if notify(release) || now > self.until {
            return None;
        }
        Some(Fallback {
            slot: slot?,
            x: self.area.min_x.midpoint(self.area.max_x),
            y: self.area.min_y.midpoint(self.area.max_y),
        })
    }
    /// Check a scheduled timeout. The notifier returns true on delivery.
    /// A delayed timeout callback after the first frame is harmless.
    pub fn tick(&mut self, now: Instant, notify: impl FnOnce(Notice) -> bool) -> Option<Fallback> {
        if now < self.first? {
            return None;
        }
        self.cancel(now, Some(0), notify)
    }
    /// Suppress only the first eligible slot from the first resumed report.
    /// A contact outside the region gets one release and stays hidden until
    /// lift. The notifier returns true on delivery.
    pub fn frame(
        &mut self,
        frame: &mut Frame,
        now: Instant,
        notify: impl FnOnce(Notice) -> bool,
    ) -> Option<Fallback> {
        if let Some(deadline) = self.first.take() {
            if now >= deadline {
                return self.cancel(now, Some(0), notify);
            }
            self.slot =
                (0..SLOTS as u8).find(|i| frame.get(*i).is_some_and(|c| self.area.candidate(c)));
            if self.slot.is_none() {
                return self.cancel(now, None, notify);
            }
        }
        let slot = self.slot?;
        let Some(c) = frame.remove(slot) else {
            return self.cancel(now, Some(slot), notify);
        };
        let down = self.down.as_mut()?;
        down.x = c.x;
        down.y = c.y;
        if self.area.outside(c) {
            // linux: goog_track_lptw_slot sends a single up here.
            // Fallback is restricted to lift or timeout.
            notify(self.release()?);
        }
        None
    }
}
