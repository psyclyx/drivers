//! Firmware pages (Linux `pagealloc.c`).
//!
//! The device keeps its own state in host memory: before it is
//! initialised (boot pages), before INIT_HCA (init pages), and whenever
//! it asks at run time through a page-request event. The memory is the
//! caller's: a [`PagePool`] hands out 4 KiB pages and takes them back;
//! the driver only counts how many the device holds and moves addresses
//! between the pool and MANAGE_PAGES commands. [`PageWork`] is the
//! outstanding request as plain data.

use hw::BusAddr;

/// Where firmware pages come from and go back to.
///
/// Every page is 4 KiB (`MLX5_ADAPTER_PAGE_SIZE`), 4 KiB aligned and
/// device-reachable, and belongs to the device from the moment it is
/// handed out until it comes back through [`give_back`](Self::give_back).
/// Linux carves them from system pages (`alloc_system_page()`); a
/// caller may do the same or keep a fixed reserve.
pub trait PagePool {
    /// A free page, or `None` when the pool is empty.
    fn take(&mut self) -> Option<BusAddr>;
    /// A page the device returned.
    fn give_back(&mut self, page: BusAddr);
    /// The device released every page it held without listing them
    /// (`release_all_pages()`): take all outstanding pages back.
    fn release_all(&mut self);
}

impl<P: PagePool + ?Sized> PagePool for &mut P {
    fn take(&mut self) -> Option<BusAddr> {
        (**self).take()
    }
    fn give_back(&mut self, page: BusAddr) {
        (**self).give_back(page);
    }
    fn release_all(&mut self) {
        (**self).release_all();
    }
}

/// The most pages one request may ask back: "the firmware ... cannot
/// release more than 50000 back to the host in one go"
/// (`MAX_RECLAIM_NPAGES`).
pub const MAX_RECLAIM_NPAGES: i32 = -50_000;

/// Pages Linux reclaims per MANAGE_PAGES at teardown: what fits the
/// output inline bytes and 12 mailbox blocks (`optimal_reclaimed_pages()`).
pub const OPTIMAL_RECLAIM: u32 = ((16 + 12 * 512 - 16) / 8) as u32;

/// Page requests not yet satisfied.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PageWork {
    /// Pages still to give.
    pub give: u32,
    /// Pages still to ask back.
    pub take: u32,
    /// The device released every page (`RELEASE_ALL_PAGES_MASK`): the
    /// driver hands them all back with [`PagePool::release_all`].
    pub release_all: bool,
    /// The last request's `function_id`.
    pub function_id: u16,
    /// The last request's `ec_function`.
    pub ec_function: bool,
}

impl PageWork {
    /// Add a page-request event (`req_pages_handler()`): positive asks for
    /// pages, negative offers them back, at most [`MAX_RECLAIM_NPAGES`] at
    /// once. Opposite requests cancel.
    pub fn request(&mut self, function_id: u16, npages: i32, ec_function: bool, release_all: bool) {
        self.function_id = function_id;
        self.ec_function = ec_function;
        if release_all {
            self.release_all = true;
            self.give = 0;
            self.take = 0;
            return;
        }
        let n = npages.max(MAX_RECLAIM_NPAGES);
        if n > 0 {
            let n = n.unsigned_abs();
            let cancel = n.min(self.take);
            self.take -= cancel;
            self.give = self.give.saturating_add(n - cancel);
        } else {
            let n = n.unsigned_abs();
            let cancel = n.min(self.give);
            self.give -= cancel;
            self.take = self.take.saturating_add(n - cancel);
        }
    }

    /// Nothing left to do.
    #[must_use]
    pub const fn is_idle(&self) -> bool {
        self.give == 0 && self.take == 0 && !self.release_all
    }
}

/// Pages for the next MANAGE_PAGES of a request of `remaining`, when a
/// command carries at most `capacity`.
#[inline]
#[must_use]
pub const fn chunk(remaining: u32, capacity: u32) -> u32 {
    if remaining < capacity {
        remaining
    } else {
        capacity
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn reclaim_is_clamped() {
        let mut w = PageWork::default();
        w.request(0, -100_000, false, false);
        assert_eq!(w.take, 50_000);
        assert_eq!(OPTIMAL_RECLAIM, 768);
    }

    proptest! {
        #[test]
        fn requests_net_out(reqs in proptest::collection::vec(-60_000i32..60_000, 0..20)) {
            let mut w = PageWork::default();
            let mut net: i64 = 0;
            for r in &reqs {
                w.request(0, *r, false, false);
                net += i64::from((*r).max(MAX_RECLAIM_NPAGES));
            }
            prop_assert_eq!(i64::from(w.give) - i64::from(w.take), net);
            prop_assert!(w.give == 0 || w.take == 0);
        }
    }
}
