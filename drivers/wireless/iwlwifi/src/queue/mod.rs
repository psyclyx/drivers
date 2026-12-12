//! The rings shared with the device: the host command queue ([`cmdq`]),
//! TX queues ([`txq`]) and the RX queue ([`rxq`]).
//!
//! The gen2 TFD queues are not a [`hw::DescRing`]: their read and write
//! pointers wrap at the family's `max_tfd_queue_size` (256 on 22000, 65536
//! from AX210) while the ring itself has only `n_window` slots, indexed by
//! the pointer modulo the window (`iwl_txq_get_cmd_index()`), and the
//! doorbell takes the full pointer. [`TfdPointers`] is that arithmetic.

pub mod cmdq;
pub mod rxq;
pub mod txq;

use crate::wire::tfd::txq_space;

/// The read and write pointers of a gen2 TFD queue (`struct iwl_txq`'s
/// `read_ptr`, `write_ptr`, `n_window`, and the family's
/// `max_tfd_queue_size`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TfdPointers {
    read: u32,
    write: u32,
    window: u32,
    max: u32,
}

impl TfdPointers {
    /// Pointers at `start` (both), for a ring of `window` slots whose
    /// pointers wrap at `max`. Both must be powers of two with `window <=
    /// max`; `None` otherwise.
    #[must_use]
    pub const fn new(window: u32, max: u32, start: u32) -> Option<Self> {
        if !window.is_power_of_two() || !max.is_power_of_two() || window > max || window < 2 {
            return None;
        }
        let s = start & (max - 1);
        Some(Self {
            read: s,
            write: s,
            window,
            max,
        })
    }
    /// `read_ptr`.
    #[must_use]
    pub const fn read(&self) -> u32 {
        self.read
    }
    /// `write_ptr`: the value the doorbell takes.
    #[must_use]
    pub const fn write(&self) -> u32 {
        self.write
    }
    /// `n_window`.
    #[must_use]
    pub const fn window(&self) -> u32 {
        self.window
    }
    /// `max_tfd_queue_size`.
    #[must_use]
    pub const fn max(&self) -> u32 {
        self.max
    }
    /// `iwl_txq_get_cmd_index()`: the ring slot of pointer `p`.
    #[must_use]
    pub const fn index(&self, p: u32) -> u32 {
        p & (self.window - 1)
    }
    /// Entries submitted and not yet reclaimed.
    #[must_use]
    pub const fn used(&self) -> u32 {
        self.write.wrapping_sub(self.read) & (self.max - 1)
    }
    /// `iwl_txq_space()`.
    #[must_use]
    pub const fn space(&self) -> u32 {
        txq_space(self.write, self.read, self.window, self.max)
    }
    /// Nothing in flight?
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.read == self.write
    }
    /// `iwl_txq_inc_wrap()` on the write pointer; returns the slot that was
    /// filled. `None` (unchanged) when there is no space.
    pub const fn push(&mut self) -> Option<u32> {
        if self.space() == 0 {
            return None;
        }
        let slot = self.index(self.write);
        self.write = (self.write + 1) & (self.max - 1);
        Some(slot)
    }
    /// Release every entry up to and including ring slot `slot`, which
    /// must hold an entry in flight (`iwl_pcie_cmdq_reclaim()`: the
    /// response names its own slot). Returns how many were released, or
    /// `None` (unchanged) if `slot` holds no entry in flight.
    pub const fn release_through(&mut self, slot: u32) -> Option<u32> {
        let d = (slot & (self.window - 1)).wrapping_sub(self.index(self.read)) & (self.window - 1);
        if d >= self.used() {
            return None;
        }
        self.read = (self.read + d + 1) & (self.max - 1);
        Some(d + 1)
    }
    /// Release every entry before ring slot `upto` (exclusive): the
    /// `iwl_pcie_reclaim()` / `iwl_pcie_cmdq_reclaim()` walk. Returns how
    /// many were released, or `None` (unchanged) if `upto` does not lie
    /// within the in-flight entries (Linux's "out of range").
    pub const fn reclaim_to(&mut self, upto: u32) -> Option<u32> {
        let upto = upto & (self.window - 1);
        let n = upto.wrapping_sub(self.index(self.read)) & (self.window - 1);
        if n > self.used() {
            return None;
        }
        self.read = (self.read + n) & (self.max - 1);
        Some(n)
    }
    /// Put the pointers back as [`read`](Self::read)/[`write`](Self::write)
    /// reported them; `false` (unchanged) if they are out of range or more
    /// entries than the window would be in flight.
    pub const fn restore(&mut self, read: u32, write: u32) -> bool {
        if read >= self.max || write >= self.max {
            return false;
        }
        let used = write.wrapping_sub(read) & (self.max - 1);
        let cap = if self.window < self.max {
            self.window
        } else {
            self.max - 1
        };
        if used > cap {
            return false;
        }
        self.read = read;
        self.write = write;
        true
    }
    /// Back to empty at `start`.
    pub const fn reset(&mut self, start: u32) {
        self.read = start & (self.max - 1);
        self.write = self.read;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        /// Against a FIFO model: pushes and reclaims keep `used` equal to
        /// the model's length, never exceed the capacity, and slots come
        /// back in the order they went out.
        #[test]
        fn matches_fifo(wshift in 1u32..7, mshift in 1u32..9, start in any::<u32>(),
                        ops in prop::collection::vec((any::<bool>(), 0u32..64), 0..200)) {
            let max = 1u32 << mshift;
            let window = 1u32 << wshift.min(mshift);
            let mut p = TfdPointers::new(window, max, start).unwrap();
            let mut model: std::collections::VecDeque<u32> = std::collections::VecDeque::new();
            let cap = if window < max { window } else { max - 1 };
            for (push, k) in ops {
                if push {
                    if let Some(slot) = p.push() {
                        model.push_back(slot);
                    } else {
                        prop_assert_eq!(model.len() as u32, cap);
                    }
                } else {
                    // A full window cannot be released in one step: the
                    // target slot would equal the read slot (as in Linux).
                    let k = k % (model.len().min(window as usize - 1) as u32 + 1);
                    let target = (p.index(p.read()) + k) & (window - 1);
                    prop_assert_eq!(p.reclaim_to(target), Some(k));
                    for _ in 0..k { model.pop_front(); }
                }
                prop_assert_eq!(p.used(), model.len() as u32);
                prop_assert!(p.used() <= cap);
                prop_assert_eq!(p.space(), cap - p.used());
                if let Some(f) = model.front() { prop_assert_eq!(*f, p.index(p.read())); }
            }
        }

        #[test]
        fn restore_round_trips(wshift in 1u32..7, mshift in 1u32..9, r in any::<u32>(), w in any::<u32>()) {
            let max = 1u32 << mshift;
            let window = 1u32 << wshift.min(mshift);
            let mut p = TfdPointers::new(window, max, 0).unwrap();
            let ok = p.restore(r, w);
            if ok {
                prop_assert_eq!((p.read(), p.write()), (r, w));
            } else {
                prop_assert_eq!((p.read(), p.write()), (0, 0));
            }
        }
    }
}
