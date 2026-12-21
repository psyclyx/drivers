//! Isochronous Frame IDs and scheduling bounds (xHCI 4.11.2.5).

/// One MFINDEX sample and the host's Isochronous Scheduling Threshold.
/// Discard stale samples before queuing more work. The frame counter wraps
/// every 2048 ms, long after the legal scheduling window closes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsochWindow {
    microframe: u16,
    threshold: u16,
}

impl IsochWindow {
    /// Sample MFINDEX and HCSPARAMS2. Only the low four bits of
    /// HCSPARAMS2 encode IST, in microframes or 1 ms frames.
    #[must_use]
    pub const fn new(mfindex: u16, hcsparams2: u32) -> Self {
        let value = (hcsparams2 & 7) as u16;
        Self {
            microframe: mfindex & 0x3fff,
            threshold: if hcsparams2 & 8 == 0 {
                value
            } else {
                value * 8
            },
        }
    }

    /// IST in 125 µs microframes.
    #[must_use]
    pub const fn threshold(self) -> u16 {
        self.threshold
    }

    /// Current 1 ms frame.
    #[must_use]
    pub const fn current(self) -> u16 {
        self.microframe >> 3
    }

    /// First schedulable Frame ID, inclusive.
    #[must_use]
    pub const fn first(self) -> u16 {
        (self.current() + self.threshold.div_ceil(8) + 1) & 0x7ff
    }

    /// Last schedulable Frame ID, inclusive.
    #[must_use]
    pub const fn last(self) -> u16 {
        (self.current() + 895) & 0x7ff
    }

    /// Can the controller still schedule this Frame ID?
    #[must_use]
    pub const fn contains(self, frame: u16) -> bool {
        self.contains_batch(frame, 0, 1)
    }

    /// Check every Frame ID in a nonempty series, including over wrap.
    /// `interval` is the endpoint context's ESIT exponent in microframes.
    /// A sub-frame series starts at the first interval of `frame`.
    #[must_use]
    pub const fn contains_batch(self, frame: u16, interval: u8, count: usize) -> bool {
        let distance = frame.wrapping_sub(self.current()) & 0x7ff;
        if count == 0 || interval > 15 || distance <= self.threshold.div_ceil(8) || distance > 895 {
            return false;
        }
        // Divide the remaining window first, so even usize::MAX cannot
        // wrap back into range when multiplied by an ESIT.
        count - 1 <= (((895 - distance) as usize * 8 + 7) >> interval)
    }

    /// Start on a service boundary, allowing an extra ten microframes for
    /// software latency (Linux `xhci_get_isoc_start_frame`). Returns `None`
    /// when the aligned boundary falls beyond this window.
    #[must_use]
    pub fn recommended(self, interval: u8) -> Option<u16> {
        if interval > 15 {
            return None;
        }
        let target = u32::from(self.microframe + self.threshold + 10);
        let aligned = target.next_multiple_of(1 << interval.max(3)) >> 3;
        (aligned <= u32::from(self.current()) + 895).then_some((aligned & 0x7ff) as u16)
    }
}

#[cfg(test)]
mod tests {
    use super::IsochWindow;
    use proptest::prelude::*;

    #[test]
    fn service_window_wraps_before_and_after_the_threshold() {
        let w = IsochWindow::new(0x7ff7, 0xffff_fff2);
        assert_eq!(
            (w.current(), w.threshold(), w.first(), w.last()),
            (2046, 2, 0, 893)
        );
        assert_eq!(w.recommended(0), Some(1));
        assert_eq!(w.recommended(5), Some(4));
        assert_eq!(w.recommended(15), None);
        assert!(!w.contains(2047));
        assert!(w.contains(2048));
        assert!(!w.contains_batch(0, 0, usize::MAX));
        assert!(w.contains_batch(893, 0, 8));
        assert!(!w.contains_batch(893, 0, 9));
        assert!(!w.contains_batch(893, 0, 0));
        let w = IsochWindow::new(2047 * 8, 15);
        assert_eq!((w.threshold(), w.first(), w.last()), (56, 7, 894));
        assert_eq!(w.recommended(3), Some(8));
    }

    proptest! {
        #[test]
        fn scheduling_bounds_match_absolute_time(
            mfindex: u16, raw: u32, frame: u16, interval in 0..=17u8, count in 0..=300u16
        ) {
            let w = IsochWindow::new(mfindex, raw);
            let distance = u32::from(frame.wrapping_sub(w.current()) & 2047);
            let end = distance * 8 + (u32::from(count.saturating_sub(1)) << interval);
            let valid = count != 0 && interval <= 15
                && distance * 8 >= u32::from(w.threshold()) + 8 && end < 896 * 8;
            prop_assert_eq!(w.contains_batch(frame, interval, usize::from(count)), valid);
            if let Some(f) = w.recommended(interval) {
                prop_assert!(w.contains(f));
                prop_assert_eq!((u32::from(f) << 3) % (1 << interval), 0);
            }
        }
    }
}
