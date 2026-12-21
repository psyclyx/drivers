//! PMK8350 seconds and alarm pages share one 32-bit counter.
use crate::{ALARM, Page, RTC};
use core::cell::Cell;
use hw::{Instant, time::s};
use std::rc::Rc;

#[derive(Clone, Copy, PartialEq, Eq)]
struct Counter {
    base: u32,
    epoch: Instant,
    running: bool,
}
impl Counter {
    fn at(self, now: Instant) -> u32 {
        if self.running {
            self.base
                .wrapping_add(now.since(self.epoch).as_secs() as u32)
        } else {
            self.base
        }
    }

    fn deadline(self, now: Instant, compare: u32) -> Instant {
        let wait = compare.wrapping_sub(self.at(now));
        let ticks = if wait == 0 {
            1u64 << 32
        } else {
            u64::from(wait)
        };
        self.epoch + s(now.since(self.epoch).as_secs() + ticks)
    }
}

/// Link the seconds page to its separate alarm comparator. Attach both
/// targets to the same bus. The alarm raises raw interrupt line one.
#[must_use]
pub fn clock_pair() -> (Page, Page) {
    let mut time = Page::new(RTC);
    let mut alarm = Page::new(ALARM);
    let timer = Timer::new();
    let comparator = timer.clone();
    time.timer = Some(timer);
    alarm.timer = Some(comparator);
    (time, alarm)
}

#[derive(Clone)]
pub(super) struct Timer {
    counter: Rc<Cell<Counter>>,
    due: Option<(Counter, Instant)>,
    now: Instant,
}
impl Timer {
    pub(super) fn new() -> Self {
        Self {
            counter: Rc::new(Cell::new(Counter {
                base: 0,
                epoch: Instant::ZERO,
                running: false,
            })),
            due: None,
            now: Instant::ZERO,
        }
    }

    pub(super) fn set(&mut self, base: u32, running: bool) {
        self.counter.set(Counter {
            base,
            epoch: self.now,
            running,
        });
    }
}

impl Page {
    pub(super) fn advance(&mut self, now: Instant) -> Option<Instant> {
        let timer = self.timer.as_mut()?;
        timer.now = now;
        let counter = timer.counter.get();
        if self.cfg.addr == RTC {
            for (off, v) in (0x48..0x4c).zip(counter.at(now).to_le_bytes()) {
                self.ram[off] = v;
            }
            return None;
        }
        if !counter.running || self.ram[0x46] & 0x80 == 0 || self.ram[0x10] & 2 != 0 {
            timer.due = None;
            return None;
        }
        let compare = u32::from_le_bytes(core::array::from_fn(|i| self.ram[0x40 + i as u8]));
        let at = match timer.due {
            Some((old, at)) if old == counter => at,
            _ => counter.deadline(now, compare),
        };
        if at <= now {
            self.ram[0x10] |= 2;
            timer.due = None;
            None
        } else {
            timer.due = Some((counter, at));
            Some(at)
        }
    }
    pub(super) fn timer_write(&mut self, off: u8) {
        let Some(timer) = &mut self.timer else {
            return;
        };
        if self.cfg.addr == RTC {
            let c = timer.counter.get();
            let running = self.ram[0x46] & 0x80 != 0;
            if off == 0x40 && !running {
                let value = u32::from_le_bytes(core::array::from_fn(|i| self.ram[0x40 + i as u8]));
                timer.set(value, false);
            } else if off == 0x46 && running != c.running {
                timer.set(c.at(timer.now), running);
            }
        } else if (0x40..=0x43).contains(&off) || off == 0x46 {
            timer.due = None;
        }
        let now = timer.now;
        self.advance(now);
    }
}
