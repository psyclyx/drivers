//! Frames of a block-ack session in their order. The firmware of this
//! family acknowledges aggregates but hands the frames up as they came;
//! putting them in order is the host's (`net/mac80211/rx.c`,
//! `ieee80211_sta_manage_reorder_buf()`,
//! `ieee80211_sta_reorder_release()`, `ieee80211_rx_h_ctrl()`).
//!
//! [`Reorder`] holds whatever the caller keeps a frame in.

use core::time::Duration;

use hw::Instant;

/// `HT_RX_REORDER_BUF_TIMEOUT`: how long a frame waits for a missing one.
pub const TIMEOUT: Duration = Duration::from_millis(100);
/// The largest window (`IEEE80211_MAX_AMPDU_BUF_HT`).
pub const WINDOW: u16 = 64;

/// Sequence numbers have twelve bits.
const SN: u16 = 0xfff;

/// `ieee80211_sn_less()`.
const fn less(a: u16, b: u16) -> bool {
    a.wrapping_sub(b) & SN > 2048
}

/// The reorder buffer of one TID.
#[derive(Debug)]
pub struct Reorder<T> {
    slots: [Option<(T, Instant)>; WINDOW as usize],
    head: u16,
    window: u16,
    stored: u16,
    started: bool,
}

impl<T> Reorder<T> {
    /// A session whose first frame is `ssn`, with `window` frames
    /// (1 to [`WINDOW`]).
    #[must_use]
    pub fn new(ssn: u16, window: u16) -> Self {
        Self {
            slots: [const { None }; WINDOW as usize],
            head: ssn & SN,
            window: window.clamp(1, WINDOW),
            stored: 0,
            started: false,
        }
    }

    /// Frame `sn` came. `out` gets every frame whose turn it is. Answers
    /// `false` for one that is old or came twice, which is dropped.
    pub fn feed(&mut self, sn: u16, frame: T, now: Instant, mut out: impl FnMut(T)) -> bool {
        let sn = sn & SN;
        // "frame with out of date sequence number", before and after the
        // session's first frame.
        if less(sn, self.head) {
            if !self.started {
                out(frame);
                return true;
            }
            return false;
        }
        self.started = true;
        if !less(sn, (self.head + self.window) & SN) {
            // "If frame the sequence number exceeds our buffering window
            // size release some previous frames to make room".
            let to = sn.wrapping_sub(self.window).wrapping_add(1) & SN;
            self.advance(to, &mut out);
        }
        let i = self.index(sn);
        if self.slots[i].is_some() {
            return false;
        }
        if sn == self.head && self.stored == 0 {
            self.head = (self.head + 1) & SN;
            out(frame);
            return true;
        }
        self.slots[i] = Some((frame, now));
        self.stored += 1;
        self.release(now, out);
        true
    }

    /// The sender gave up on everything before `ssn` (a block ack
    /// request).
    pub fn bar(&mut self, ssn: u16, now: Instant, mut out: impl FnMut(T)) {
        if !less(ssn & SN, self.head) {
            self.advance(ssn & SN, &mut out);
            self.release(now, out);
        }
    }

    /// Release what is in order, and what waited longer than [`TIMEOUT`]
    /// for a missing frame.
    pub fn release(&mut self, now: Instant, mut out: impl FnMut(T)) {
        let mut skipped = 0;
        let mut at = self.head;
        while self.stored != 0 && skipped < self.window {
            let i = self.index(at);
            at = (at + 1) & SN;
            let late = |s: &Option<(T, Instant)>| s.as_ref().map(|(_, t)| now.since(*t) >= TIMEOUT);
            match late(&self.slots[i]) {
                None => {
                    skipped += 1;
                    continue;
                }
                Some(false) if skipped != 0 => return,
                Some(_) => {}
            }
            if let Some((f, _)) = self.slots[i].take() {
                self.stored -= 1;
                out(f);
            }
            self.head = at;
            skipped = 0;
        }
    }

    /// When [`release`](Self::release) has to be called next, if a frame
    /// waits.
    #[must_use]
    pub fn due(&self) -> Option<Instant> {
        self.slots.iter().flatten().map(|(_, t)| *t + TIMEOUT).min()
    }

    /// Frames waiting.
    #[must_use]
    pub const fn stored(&self) -> u16 {
        self.stored
    }

    const fn index(&self, sn: u16) -> usize {
        (sn % self.window) as usize
    }

    /// Move the window to `to`, releasing what falls out of it.
    fn advance(&mut self, to: u16, out: &mut impl FnMut(T)) {
        let steps = to.wrapping_sub(self.head) & SN;
        // A whole window further everything in it is out.
        for k in 0..steps.min(self.window) {
            let i = self.index((self.head + k) & SN);
            if let Some((f, _)) = self.slots[i].take() {
                self.stored -= 1;
                out(f);
            }
        }
        self.head = to;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    fn at(ms: u64) -> Instant {
        Instant::ZERO + Duration::from_millis(ms)
    }

    #[test]
    fn a_hole_is_waited_for_and_then_skipped() {
        let mut r = Reorder::new(4094, 64);
        let mut v = vec![];
        for sn in [4094, 4095, 1, 2] {
            assert!(r.feed(sn, sn, at(0), |f| v.push(f)));
        }
        assert_eq!(v, [4094, 4095]);
        assert_eq!(r.due(), Some(at(100)));
        r.release(at(99), |f| v.push(f));
        assert_eq!(v.len(), 2);
        r.release(at(100), |f| v.push(f));
        assert_eq!(v, [4094, 4095, 1, 2]);
        assert!(!r.feed(0, 0, at(101), |f| v.push(f)));
        assert_eq!(r.stored(), 0);
        assert_eq!(r.due(), None);
    }

    #[test]
    fn a_request_and_a_jump_move_the_window() {
        let mut r = Reorder::new(0, 8);
        let mut v = vec![];
        r.feed(2, 2, at(0), |f| v.push(f));
        r.bar(2, at(0), |f| v.push(f));
        assert_eq!(v, [2]);
        r.feed(4, 4, at(0), |f| v.push(f));
        r.feed(300, 300, at(0), |f| v.push(f));
        assert_eq!(v, [2, 4]);
        r.feed(300, 300, at(0), |f| v.push(f));
        r.bar(300, at(0), |f| v.push(f));
        assert_eq!(v, [2, 4, 300]);
    }

    proptest! {
        /// Frames sent in order and received shuffled within the window
        /// come out in order, each once.
        #[test]
        fn shuffled_frames_come_out_in_order(
            start in 0u16..4096, keys in prop::collection::vec((0usize..40, any::<bool>()), 1..300),
        ) {
            let mut order: Vec<(usize, u16)> = keys
                .iter()
                .enumerate()
                .map(|(i, (k, _))| (i + k, (start + i as u16) & SN))
                .collect();
            order.sort_unstable();
            let mut r = Reorder::new(start, 64);
            let mut v = vec![];
            for (k, (_, sn)) in order.iter().enumerate() {
                r.feed(*sn, *sn, at(0), |f| v.push(f));
                if keys[k].1 {
                    r.feed(*sn, *sn, at(0), |f| v.push(f));
                }
            }
            let want: Vec<u16> = (0..keys.len() as u16).map(|i| (start + i) & SN).collect();
            prop_assert_eq!(v, want);
            prop_assert_eq!(r.stored(), 0);
        }

        #[test]
        fn nothing_is_lost_or_kept_twice(
            ops in prop::collection::vec((any::<u16>(), any::<bool>(), 0u64..300), 0..200), window in 0u16..80,
        ) {
            let mut r = Reorder::new(0, window);
            let (mut fed, mut out, mut now) = (0usize, 0usize, 0);
            for (sn, bar, ms) in ops {
                now += ms;
                if bar {
                    r.bar(sn, at(now), |()| out += 1);
                } else {
                    fed += usize::from(r.feed(sn, (), at(now), |()| out += 1));
                }
                prop_assert_eq!(fed, out + usize::from(r.stored()));
                prop_assert_eq!(r.slots.iter().flatten().count(), usize::from(r.stored()));
            }
        }
    }
}
