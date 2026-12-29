//! The firmware's part in hardware fences: contexts that wait for some, and
//! fences it signals when work has ended.
//!
//! That it looks at a fence when it hears of it and whenever anything
//! moves, asks the host after a while and gives up some time later, is a
//! choice. How it reads the fence driver's memory is not known, so the
//! fences themselves are only a set of numbers here.
use crate::{Event, Injection, Model, Violation};
use adreno_gen8::hfi::{Bad, id};
use hw::time::{Instant, ms, us};
use sim::Ctx;

/// A wait at the head of a context's queue.
#[derive(Debug, Clone)]
pub(crate) struct Wait {
    pub(crate) number: u32,
    /// Handle, context, number and flags of each.
    pub(crate) fences: Vec<[u64; 4]>,
    since: Option<Instant>,
}

impl Wait {
    pub(crate) const fn new(number: u32, fences: Vec<[u64; 4]>) -> Self {
        Self {
            number,
            fences,
            since: None,
        }
    }
}

/// A fence that the firmware is to signal.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Order {
    ts: u32,
    handle: u32,
}

/// One that it has signalled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fired {
    /// Its number in the table.
    pub handle: u32,
    /// The number of the work it was for.
    pub ts: u32,
}

/// How long before it asks, and before it gives up.
const DOUBT: core::time::Duration = us(100);
const LIMIT: core::time::Duration = ms(60);

impl Model {
    /// Somebody else signals this fence of the table.
    pub fn signal_fence(&mut self, now: Instant, handle: u32) {
        self.signalled.insert(handle);
        self.later(now, us(2), Event::Look);
    }
    /// Its number is free for another one.
    pub fn forget_fence(&mut self, handle: u32) {
        self.signalled.remove(&handle);
    }
    /// The same as [`signal_fence`](Self::signal_fence), but the message to the GPU gets lost.
    pub fn signal_unnoticed(&mut self, handle: u32) {
        self.unnoticed.insert(handle);
    }
    /// What the firmware has signalled since the last time.
    pub fn take_fired(&mut self) -> Vec<Fired> {
        std::mem::take(&mut self.fired)
    }
    /// Is this fence signalled?
    #[must_use]
    pub fn is_signalled(&self, handle: u32) -> bool {
        self.signalled.contains(&handle) || self.unnoticed.contains(&handle)
    }

    /// Of what `n` waits for, what is missing: a bit each.
    fn missing(&mut self, cx: &mut Ctx, w: &Wait) -> u32 {
        let mut missing = 0;
        for (i, &[handle, context, seqno, flags]) in w.fences.iter().enumerate() {
            let done = if flags & 2 != 0 {
                true
            } else if flags & 1 != 0 {
                // One it has forgotten had ended all its work.
                self.ended(cx, context as u32)
                    .is_none_or(|ended| ended.wrapping_sub(seqno as u32) < 1 << 31)
            } else {
                self.signalled.contains(&(handle as u32))
            };
            missing |= u32::from(!done) << i;
        }
        missing
    }
    /// The number of a context's work that has ended.
    fn ended(&self, cx: &mut Ctx, context: u32) -> Option<u32> {
        let c = self.gmu.sched.contexts.get(&context)?;
        let pa = self.maps.kernel(self.maps.ttbr0, c.words?.1)?;
        Some(cx.read_u32_le(pa))
    }

    /// May the context go on? Ends its wait if it can.
    pub(crate) fn fences_let(&mut self, cx: &mut Ctx, n: u32) -> bool {
        let front = |m: &Self| m.gmu.sched.contexts[&n].waiting.front()?.wait.clone();
        let Some(mut w) = front(self) else {
            return true;
        };
        let missing = self.missing(cx, &w);
        if missing == 0 {
            let c = self.gmu.sched.contexts.get_mut(&n).expect("it is there");
            c.waiting[0].wait = None;
            let queue = c.words.expect("it was told").2;
            if let Some(pa) = self.gmu_at(queue + 16) {
                cx.write_u32_le(pa, w.number);
            }
            return true;
        }
        if w.since.is_none() {
            w.since = Some(cx.now());
            let c = self.gmu.sched.contexts.get_mut(&n).expect("it is there");
            c.waiting[0].wait = Some(w);
            self.later(cx.now(), DOUBT, Event::Doubt);
        }
        false
    }
    /// Ask about every wait that has lasted for long.
    pub(crate) fn fences_doubt(&mut self, cx: &mut Ctx) {
        if self.gmu.sched.failed || !self.gmu.running() || self.active(Injection::Mute) {
            return;
        }
        let ids: Vec<u32> = self.gmu.sched.contexts.keys().copied().collect();
        let mut more = None;
        for n in ids {
            let front = self.gmu.sched.contexts[&n].waiting.front();
            let Some(w) = front.and_then(|f| f.wait.clone()) else {
                continue;
            };
            let Some(since) = w.since else { continue };
            let missing = self.missing(cx, &w);
            let age = cx.now().since(since);
            if missing == 0 || age < DOUBT {
                continue;
            }
            if age >= LIMIT {
                self.sched_fails_for(cx, (n, w.number), Bad::WAIT, &[]);
                return;
            }
            more = Some(age);
            let head = 8 << 8 | u32::from(id::QUESTION);
            self.gmu_sends(cx, 1, &[head, 0, n, w.number, missing, 0, 0, 0]);
        }
        if let Some(age) = more {
            // Less and less often, or it would fill its queue.
            self.later(cx.now(), age, Event::Doubt);
        }
    }
    /// The host says which of them are signalled.
    pub(crate) fn fences_told(&mut self, cx: &mut Ctx, body: &[u32]) {
        let (n, number, which) = (body[1], body[2], body[3]);
        let context = self.gmu.sched.contexts.get_mut(&n);
        let front = context.and_then(|c| c.waiting.front_mut()?.wait.as_mut());
        if let Some(w) = front.filter(|w| w.number == number) {
            for (i, f) in w.fences.iter_mut().enumerate() {
                f[3] |= u64::from(which >> i & 1) << 1;
            }
        }
        if body.len() != 7 {
            self.complain(Violation::Fences);
        }
        self.sched_runs(cx);
    }

    /// A fence to signal.
    pub(crate) fn fences_order(&mut self, now: Instant, body: &[u32]) {
        let &[0, n, 0, lo, _, ts, 0, 0, 0, handle, 0] = body else {
            self.complain(Violation::Fences);
            return;
        };
        let on = self.gmu.sched.fences;
        let Some(c) = self.gmu.sched.contexts.get_mut(&n).filter(|_| on) else {
            self.complain(Violation::Fences);
            return;
        };
        // The vendor's driver says that the firmware insists on this.
        let ahead = c
            .ordered
            .is_none_or(|last| (1..1 << 31).contains(&ts.wrapping_sub(last)));
        if !ahead || c.leaving.is_some() || lo == 0 {
            self.complain(Violation::Fences);
        }
        let c = self.gmu.sched.contexts.get_mut(&n).expect("it is there");
        c.ordered = Some(ts);
        c.orders.push_back(Order { ts, handle });
        self.later(now, us(1), Event::Look);
    }
    /// Signal what is due.
    pub(crate) fn fences_fire(&mut self, cx: &mut Ctx) {
        if !self.gmu.running() || self.active(Injection::Mute) || self.gmu.sched.failed {
            return;
        }
        if self.active(Injection::KeepsFences) {
            return;
        }
        let ids: Vec<u32> = self.gmu.sched.contexts.keys().copied().collect();
        for n in ids {
            while let Some(o) = self.gmu.sched.contexts[&n].orders.front().copied() {
                let ended = self.ended(cx, n).unwrap_or(0);
                if ended.wrapping_sub(o.ts) >= 1 << 31 {
                    break;
                }
                let c = self.gmu.sched.contexts.get_mut(&n).expect("it is there");
                c.orders.pop_front();
                let queue = c.words.expect("it was told").2;
                self.signalled.insert(o.handle);
                self.fired.push(Fired {
                    handle: o.handle,
                    ts: o.ts,
                });
                if let Some(pa) = self.gmu_at(queue + 12) {
                    cx.write_u32_le(pa, o.ts);
                }
            }
        }
        self.sched_runs(cx);
    }
}
