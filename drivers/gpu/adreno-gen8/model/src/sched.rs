//! The firmware's scheduler: contexts with queues of their own, rings, and
//! memory it asks the host for.
//!
//! Beyond the messages none of this is known from outside: that work is
//! dispatched one piece at a time, that more urgent work interrupts other
//! work at any packet, how often memory is asked for and in what order, and
//! that a failure ends all dispatching until the reset, are choices.
use crate::cp::Thread;
use crate::fences::{Order, Wait};
use crate::{Event, Injection, Model, Violation, g};
use adreno_gen8::hfi::{self, id};
use adreno_gen8::regs::{self, CpPipeInt, RbbmInt0};
use adreno_gen8::{RING_WORDS, pm4};
use hw::BusAddr;
use hw::time::{Instant, ms, us};
use sim::Ctx;
use std::collections::{BTreeMap, VecDeque};

/// `HFI_MEMFLAG_*`.
const GPU: u32 = 1;
const GPU_PRIV: u32 = 1 << 1;
const GPU_WRITE: u32 = 1 << 2;
const GMU: u32 = 1 << 3;
const GMU_PRIV: u32 = 1 << 4;
const GMU_WRITE: u32 = 1 << 5;
const CACHED: u32 = 1 << 7;
const CLEARED: u32 = 1 << 9;

const RINGS: usize = 4;
/// `HFI_MEMKIND_*`.
const RING: u32 = 1;
const SCRATCH: u32 = 2;
const RECORDS: u32 = 4;
const IPC: u32 = 19;
const MEMSTORE: u32 = 22;
const FENCES: u32 = 23;
const SHADOW: u32 = 26;
const RING_BYTES: u32 = RING_WORDS * 4;

/// What it wants: kind, handle, bytes, flags, alignment.
type Demand = (u32, u32, u32, u32, u32);

fn demands(preempts: bool, record: u32, fences: u32) -> Vec<Demand> {
    let both = GPU | GPU_PRIV | GPU_WRITE | GMU | GMU_PRIV | GMU_WRITE;
    let mut all: Vec<Demand> = (0..RINGS as u32)
        .map(|i| (RING, i, RING_BYTES, both | CLEARED, 0))
        .collect();
    all.extend([
        (SCRATCH, 9, 100, both | CLEARED, 0),
        (MEMSTORE, 10, 1, both, 0),
        // Its own, cached, at a megabyte.
        (0, 11, 0x1800, GMU | GMU_PRIV | GMU_WRITE | CACHED, 0x0014),
        (IPC, 12, 0x1000, GMU | GMU_PRIV | GMU_WRITE, 0),
    ]);
    if fences > 0 {
        let flags = GMU | GMU_PRIV | GMU_WRITE;
        // It does not know how large the first is.
        all.push((FENCES, 14, 0x1000, flags, 0));
        all.push((SHADOW, 15, fences * 8, flags | CACHED | CLEARED, 0));
    }
    if preempts {
        let flags = GPU | GPU_PRIV | GPU_WRITE;
        // A byte per KiB, or the tests would do nothing but clear it.
        all.push((RECORDS, 13, record * 4, flags, 0));
    }
    all
}

#[derive(Debug, Clone)]
pub(crate) struct Submission {
    context: u32,
    ts: u32,
    streams: Vec<(u64, u32)>,
    /// What it waits for.
    pub(crate) wait: Option<Wait>,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct Context {
    flags: u32,
    ttbr0: u64,
    tag: u32,
    /// Where the started and ended numbers go, and its queue, once told.
    pub(crate) words: Option<(u64, u64, u32)>,
    read: u32,
    /// A wait whose submission has not been read.
    wait: Option<Wait>,
    pub(crate) waiting: VecDeque<Submission>,
    /// Fences to signal, and the last number of one.
    pub(crate) orders: VecDeque<Order>,
    pub(crate) ordered: Option<u32>,
    /// The request to forget it, and the last number to wait for.
    pub(crate) leaving: Option<(u32, u32)>,
}

/// What one ring was doing when it was interrupted.
#[derive(Debug, Clone)]
struct Parked {
    level: usize,
    threads: [Thread; 2],
    write: u32,
    ttbr0: u64,
    tag: u32,
    work: Submission,
}

/// State of the scheduler. Gone with the firmware.
#[derive(Debug, Default)]
pub(crate) struct Scheduling {
    pub(crate) on: bool,
    bail_out: bool,
    preempts: bool,
    pub(crate) fences: bool,
    /// The start message, unanswered.
    start: Option<u32>,
    demands: VecDeque<Demand>,
    /// The one it waits for, and the header of its request.
    asked: Option<(Demand, u32)>,
    rings: [u64; RINGS],
    /// Where each ring goes on.
    at: [u32; RINGS],
    pub(crate) contexts: BTreeMap<u32, Context>,
    /// What the command processor has, on which ring, and since when.
    active: Option<(usize, Submission, Instant)>,
    parked: Vec<Parked>,
    pub(crate) failed: bool,
    /// Causes of the core that the firmware has not looked at.
    causes: u32,
    /// Numbers of preemptions.
    preemptions: u32,
}

/// What the host has given, which outlives the firmware.
pub(crate) type Granted = BTreeMap<(u32, u32), (u32, u64)>;

/// How long a stream may take before the firmware gives up on it. Linux
/// leaves that to the firmware; this is not its number.
const PATIENCE: std::time::Duration = ms(40);

impl Model {
    /// Contexts the firmware knows.
    #[must_use]
    pub fn contexts(&self) -> usize {
        self.gmu.sched.contexts.len()
    }
    /// What the scheduler is doing, for a test that is stuck.
    #[must_use]
    pub fn scheduling(&self) -> String {
        format!(
            "{:?}, core on {}, stalled {}",
            self.gmu.sched, self.gx, self.maps.stalled
        )
    }
    /// How often work was interrupted for more urgent work since the start.
    #[must_use]
    pub const fn interruptions(&self) -> u32 {
        self.gmu.sched.preemptions
    }
    fn vrb(&self, cx: &mut Ctx, index: u32) -> u32 {
        let base = self.get(g(regs::GMUCX_GENERAL_11));
        self.gmu_word(cx, base + index * 4).unwrap_or(0)
    }
    /// The host has turned the scheduler on, or preemption.
    pub(crate) fn sched_feature(&mut self, cx: &mut Ctx, feature: u32, data: u32) {
        match feature {
            hfi::FEATURE_SCHEDULER => {
                self.gmu.sched.on = true;
                let trace = self.vrb(cx, 2);
                let words = [1, 3, 8].map(|i| self.gmu_word(cx, trace + i * 4));
                let fine = self.vrb(cx, 0) == 1024
                    && self.vrb(cx, 10) >= self.vrb(cx, 12)
                    && self.vrb(cx, 12) == 6 * 1024 * self.cfg.slices.count_ones()
                    && words == [Some(1 << 30 | 1), Some(0x4000), Some(trace)];
                if !fine {
                    self.complain(Violation::Parameters);
                }
            }
            hfi::FEATURE_FENCES => {
                self.gmu.sched.fences = true;
                if !self.vrb(cx, 3).is_power_of_two() {
                    self.complain(Violation::Parameters);
                }
            }
            hfi::FEATURE_LONG_STREAMS => self.gmu.sched.bail_out = true,
            hfi::FEATURE_PREEMPTION => self.gmu.sched.preempts = data & 3 != 0,
            _ => {}
        }
    }
    /// The start message: ask for memory first, then answer.
    pub(crate) fn sched_start(&mut self, cx: &mut Ctx, head: u32) {
        let record = self.vrb(cx, 10);
        let fences = self.vrb(cx, 3);
        let s = &mut self.gmu.sched;
        let fences = if s.fences { fences } else { 0 };
        s.start = Some(head);
        s.demands = demands(s.preempts, record, fences).into();
        let trace = 5 << 8 | u32::from(id::PROCESS_TRACE);
        self.gmu_sends(cx, 1, &[trace, 1, 0, 0, 0]);
        self.sched_asks(cx);
    }
    fn sched_asks(&mut self, cx: &mut Ctx) {
        if let Some(d) = self.gmu.sched.demands.pop_front() {
            let (kind, handle, bytes, flags, align) = d;
            self.gmu.seq += 1;
            let head = (self.gmu.seq & 0xfff) << 20 | 11 << 8 | u32::from(id::MEMORY);
            self.gmu.sched.asked = Some((d, head));
            // The host must not trust these.
            let (gpu, gmu) = (0x5555, 0x7777);
            let words = [head, 1, gpu, 0, flags, kind, 0, handle, gmu, bytes, align];
            self.gmu_sends(cx, 1, &words);
        } else if let Some(start) = self.gmu.sched.start.take() {
            let counter = 3 << 8 | u32::from(id::COUNTER);
            self.gmu_sends(cx, 1, &[counter, 7, 8]);
            self.gmu.started = true;
            self.gmu_acks(cx, start, (0, 0));
        }
    }
    /// The host's answer to a request for memory.
    pub(crate) fn sched_given(&mut self, cx: &mut Ctx, body: &[u32]) {
        let at = |i: usize| body.get(i).copied().unwrap_or(0);
        let Some(((kind, handle, bytes, flags, _), head)) = self.gmu.sched.asked.take() else {
            self.complain(Violation::Early(id::MEMORY));
            return;
        };
        let (gpu, gmu) = (u64::from(at(2)) << 32 | u64::from(at(1)), at(7));
        let mut fine = body.len() == 10 && at(0) == head && at(6) == handle && at(5) == handle;
        for page in (0..bytes).step_by(4096) {
            let kernel = self.maps.kernel(self.maps.ttbr0, gpu + u64::from(page));
            fine &= flags & GPU == 0 || kernel.is_some();
            let mine = self.gmu_at(gmu + page);
            fine &= flags & GMU == 0 || mine.is_some();
            if flags & CLEARED != 0
                && let Some(pa) = mine
            {
                // A sample, for speed.
                fine &= (0..1024)
                    .step_by(61)
                    .all(|i| cx.read_u32_le(BusAddr(pa.0 + i * 4)) == 0);
            }
        }
        // The same ones as ever.
        let known = *self.granted.entry((kind, handle)).or_insert((gmu, gpu));
        if !fine || known != (gmu, gpu) {
            self.complain(Violation::Memory(kind));
        }
        if kind == RING {
            self.gmu.sched.rings[handle as usize % RINGS] = gpu;
        }
        self.sched_asks(cx);
    }

    /// The ring of a context (`KGSL_CTX_PRI_TO_RB_LEVEL()`).
    fn ring_of(&self, c: &Context) -> usize {
        if self.gmu.sched.preempts {
            (c.flags >> 14 & 3) as usize
        } else {
            0
        }
    }

    pub(crate) fn sched_registers(&mut self, body: &[u32]) -> bool {
        let at = |i: usize| body.get(i).copied().unwrap_or(0);
        let c = Context {
            flags: at(1),
            ttbr0: u64::from(at(3)) << 32 | u64::from(at(2)),
            tag: at(4),
            ..Context::default()
        };
        let fresh = self.gmu.sched.contexts.insert(at(0), c).is_none();
        fresh && at(0) != 0 && at(1) & 1 << 5 != 0 && body.len() == 6
    }
    pub(crate) fn sched_points(&mut self, cx: &mut Ctx, body: &[u32]) -> bool {
        let at = |i: usize| body.get(i).copied().unwrap_or(0);
        let wide = |i: usize| u64::from(at(i + 1)) << 32 | u64::from(at(i));
        let queue = at(8);
        let head: Vec<_> = (0..12).map(|i| self.gmu_word(cx, queue + i * 4)).collect();
        // Version, start, size, two numbers, empty. The numbers go on where
        // they were.
        let mut want = [Some(0); 12];
        want[3..5].copy_from_slice(&head[3..5]);
        if head[7] != Some(0) {
            (want[7], want[8]) = (head[7], Some(0x1000));
        }
        let theirs = head[7].unwrap_or(0);
        let buffered = theirs == 0 || self.gmu_at(theirs).is_some() && theirs != queue;
        let buffered = buffered && (theirs != 0 || !self.gmu.sched.fences);
        (want[1], want[2]) = (Some(queue + 48), Some(1012));
        let Some(c) = self.gmu.sched.contexts.get_mut(&at(0)) else {
            return false;
        };
        c.words = Some((wide(1), wide(3), queue));
        buffered && head == want && at(7) == 1 && body.len() == 10
    }
    pub(crate) fn sched_leaves(&mut self, cx: &mut Ctx, head: u32, body: &[u32]) {
        let (context, ts) = (body[0], body[1]);
        // All that is in its queue goes first.
        self.sched_reads(cx, None, true);
        let Some(c) = self.gmu.sched.contexts.get_mut(&context) else {
            self.complain(Violation::Early(id::UNREGISTER));
            self.gmu_acks(cx, head, (3, 3));
            return;
        };
        c.leaving = Some((head, ts));
        self.sched_runs(cx);
    }

    /// Kernel packets. The first ones start the microcode.
    pub(crate) fn sched_packets(&mut self, cx: &mut Ctx, body: &[u32]) {
        if !self.gx {
            self.complain(Violation::Early(id::PACKETS));
            return;
        }
        if self.get(regs::CP_SQE_CNTL.offset) == 0 {
            self.set(regs::CP_RB_CNTL_GC.offset, 0x20c);
            // The read pointers go to its scratch page.
            let scratch = self.granted.get(&(SCRATCH, 9)).map_or(0, |g| g.1);
            for (reg, at) in [
                (regs::CP_RB_RPTR_ADDR_LO_BR, scratch),
                (regs::CP_RB_RPTR_ADDR_LO_BV, scratch + 64),
            ] {
                self.set(reg.offset, at as u32);
                self.set(reg.offset + 4, (at >> 32) as u32);
            }
            self.sched_ring(0);
            self.set(regs::CP_SQE_CNTL.offset, 1);
            self.sqe_control(cx, 1);
        }
        self.sched_emits(cx, 0, body);
    }
    /// Which ring the command processor reads.
    fn sched_ring(&mut self, level: usize) {
        let base = self.gmu.sched.rings[level];
        self.set(regs::CP_RB_BASE_LO_GC.offset, base as u32);
        self.set(regs::CP_RB_BASE_LO_GC.offset + 4, (base >> 32) as u32);
    }
    fn sched_emits(&mut self, cx: &mut Ctx, level: usize, words: &[u32]) {
        let ring = self.gmu.sched.rings[level];
        let mut at = self.gmu.sched.at[level];
        for w in words {
            let pa = self.maps.kernel(self.maps.ttbr0, ring + u64::from(at) * 4);
            if let Some(pa) = pa {
                cx.write_u32_le(pa, *w);
            }
            at = (at + 1) % RING_WORDS;
        }
        self.gmu.sched.at[level] = at;
        self.account(cx.now());
        if !self.cp.busy() {
            self.cp.wake(cx.now());
        }
        self.cp.write = at;
    }

    /// A doorbell for the contexts of a level.
    pub(crate) fn sched_doorbell(&mut self, now: Instant, bits: u32) {
        for level in 0..RINGS {
            for waits in [false, true] {
                let first = if waits { 7 } else { 2 };
                if bits >> (first + level) & 1 != 0 {
                    self.later(now, us(5), Event::Work(level as u8, waits));
                }
            }
        }
    }
    /// Take what is in the queues of a level, or of all. It gets past a wait
    /// only if it was told that there is one.
    pub(crate) fn sched_reads(&mut self, cx: &mut Ctx, level: Option<usize>, waits: bool) {
        if !self.gmu.running() || self.active(Injection::Mute) {
            return;
        }
        let ids: Vec<u32> = self.gmu.sched.contexts.keys().copied().collect();
        for n in ids {
            let mut c = self.gmu.sched.contexts[&n].clone();
            let mine = level.is_none_or(|l| l == self.ring_of(&c));
            let (true, Some((.., queue))) = (mine, c.words) else {
                continue;
            };
            let write = self.gmu_word(cx, queue + 24).unwrap_or(0);
            while c.read != write && write < 1012 {
                let word = |m: &Self, cx: &mut Ctx, i: u32| {
                    let at = queue + 48 + (c.read + i) % 1012 * 4;
                    m.gmu_word(cx, at).unwrap_or(0)
                };
                let head = word(self, cx, 0);
                let len = head >> 8 & 0xff;
                let count = word(self, cx, 6);
                let whole = len.next_multiple_of(4);
                let there = (write + 1012 - c.read) % 1012;
                if head as u8 == id::WAIT && c.wait.is_none() && self.gmu.sched.fences {
                    if !waits {
                        break;
                    }
                    let count = word(self, cx, 4);
                    if len != 5 + 8 * count || whole > there || count == 0 {
                        self.complain(Violation::ContextQueue);
                        return;
                    }
                    let wide = |m: &Self, cx: &mut Ctx, i| {
                        u64::from(word(m, cx, i + 1)) << 32 | u64::from(word(m, cx, i))
                    };
                    let mut fences = Vec::new();
                    for at in (0..count).map(|i| 5 + 8 * i) {
                        if word(self, cx, at) != 8 {
                            self.complain(Violation::ContextQueue);
                        }
                        let handle = u64::from(word(self, cx, at + 1));
                        let rest = [2, 4, 6].map(|i| wide(self, cx, at + i));
                        fences.push([handle, rest[0], rest[1], rest[2]]);
                    }
                    c.wait = Some(Wait::new(word(self, cx, 3), fences));
                    c.read = (c.read + whole) % 1012;
                    if let Some(pa) = self.gmu_at(queue + 20) {
                        cx.write_u32_le(pa, c.read);
                    }
                    continue;
                }
                let fine = head as u8 == id::SUBMIT
                    && len == 8 + 3 * count
                    && whole <= there
                    && word(self, cx, 1) == n
                    && word(self, cx, 2) & 1 << 5 != 0;
                if !fine {
                    self.complain(Violation::ContextQueue);
                    return;
                }
                let streams = (0..count).map(|i| {
                    let at = 8 + 3 * i;
                    let va = u64::from(word(self, cx, at + 1)) << 32;
                    let va = va | u64::from(word(self, cx, at));
                    (va, word(self, cx, at + 2) / 4)
                });
                let streams = streams.collect();
                let ts = word(self, cx, 3);
                c.waiting.push_back(Submission {
                    context: n,
                    ts,
                    streams,
                    wait: c.wait.take(),
                });
                c.read = (c.read + whole) % 1012;
                if let Some(pa) = self.gmu_at(queue + 20) {
                    cx.write_u32_le(pa, c.read);
                }
            }
            self.gmu.sched.contexts.insert(n, c);
        }
        self.sched_runs(cx);
    }

    /// Run, and let the firmware react, until nothing moves any more.
    pub(crate) fn sched_drive(&mut self, cx: &mut Ctx) {
        self.run(cx);
        while self.gmu.sched.on {
            let before = self.cp.write;
            self.sched_runs(cx);
            if self.cp.write == before {
                break;
            }
            self.run(cx);
        }
    }
    /// See what has ended and what comes next. Called whenever anything
    /// moves.
    pub(crate) fn sched_runs(&mut self, cx: &mut Ctx) {
        if !self.gmu.sched.on || !self.gmu.running() || self.active(Injection::Mute) {
            return;
        }
        if self.gmu.sched.failed {
            return;
        }
        self.sched_looks(cx);
        if self.gmu.sched.failed {
            return;
        }
        self.sched_retires(cx);
        self.sched_dispatches(cx);
        // Nobody left to wait for.
        let ids: Vec<u32> = self.gmu.sched.contexts.keys().copied().collect();
        for n in ids {
            let c = &self.gmu.sched.contexts[&n];
            let running = self
                .gmu
                .sched
                .active
                .as_ref()
                .is_some_and(|a| a.1.context == n)
                || self.gmu.sched.parked.iter().any(|p| p.work.context == n);
            if let (Some((head, _)), true, false) = (c.leaving, c.waiting.is_empty(), running) {
                self.gmu.sched.contexts.remove(&n);
                self.gmu_acks(cx, head, (0, 0));
            }
        }
    }
    fn sched_retires(&mut self, cx: &mut Ctx) {
        let Some((level, work, _)) = self.gmu.sched.active.clone() else {
            return;
        };
        if self.cp.busy() {
            return;
        }
        self.gmu.sched.active = None;
        self.later(cx.now(), us(1), Event::Look);
        let len = 15 << 8;
        let mut words = [0; 15];
        (words[0], words[1], words[2]) = (len | u32::from(id::RETIRED), work.context, work.ts);
        if !self.lost_interrupt() {
            self.gmu_sends(cx, 1, &words);
        }
        // Back to what was interrupted.
        if let Some(p) = self.gmu.sched.parked.pop() {
            debug_assert!(p.level > level);
            self.sched_ring(p.level);
            (self.cp.threads, self.cp.write) = (p.threads, p.write);
            (self.maps.ttbr0, self.maps.tag) = (p.ttbr0, p.tag);
            self.cp.wake(cx.now());
            self.gmu.sched.active = Some((p.level, p.work, cx.now()));
        }
    }
    fn sched_dispatches(&mut self, cx: &mut Ctx) {
        let ids: Vec<u32> = self.gmu.sched.contexts.keys().copied().collect();
        let free: Vec<u32> = ids
            .into_iter()
            .filter(|n| self.fences_let(cx, *n))
            .collect();
        let s = &self.gmu.sched;
        let ready = s.contexts.iter().filter(|(_, c)| !c.waiting.is_empty());
        let ready = ready.filter(|(n, _)| free.contains(n));
        let best = ready
            .map(|(n, c)| (self.ring_of(c), c.waiting[0].ts, *n))
            .min();
        let Some((level, _, n)) = best else {
            return;
        };
        if s.active.as_ref().is_some_and(|a| a.0 <= level) || self.maps.stalled {
            return;
        }
        if !self.gx {
            if !self.events.iter().any(|(_, e)| *e == Event::Wake) {
                self.later(cx.now(), us(60), Event::Wake);
            }
            return;
        }
        if let Some((old, work, _)) = self.gmu.sched.active.take() {
            // The record has all that is in the caches too.
            self.clean(cx, 0);
            self.clean(cx, 1);
            self.gmu.sched.preemptions += 1;
            self.gmem_saved();
            let vrb = self.get(g(regs::GMUCX_GENERAL_11));
            for i in [5, 7] {
                if let Some(pa) = self.gmu_at(vrb + i * 4) {
                    cx.write_u32_le(pa, self.gmu.sched.preemptions);
                }
            }
            self.gmu.sched.parked.push(Parked {
                level: old,
                threads: self.cp.threads.clone(),
                write: self.cp.write,
                ttbr0: self.maps.ttbr0,
                tag: self.maps.tag,
                work,
            });
        }
        let c = self.gmu.sched.contexts.get_mut(&n).expect("it is there");
        let work = c.waiting.pop_front().expect("it has work");
        let (started, ended, _) = c.words.expect("it was told");
        let (ttbr0, tag) = (c.ttbr0, c.tag);
        let at = self.gmu.sched.at[level];
        self.cp.restart(at);
        self.sched_ring(level);
        let mut ring = Vec::new();
        ring.extend(pm4::threads(pm4::BOTH));
        ring.extend(pm4::marker(pm4::MARK_BUSY));
        ring.extend(pm4::threads(pm4::BR));
        if (ttbr0, tag) != (self.maps.ttbr0, self.maps.tag) {
            // The ring has run dry, so there is nothing to wait for.
            ring.extend(&pm4::switch_table(0, 0, ttbr0, tag)[5..]);
        }
        ring.extend(pm4::store(started, work.ts));
        ring.extend(pm4::threads(pm4::BOTH));
        for (va, dwords) in &work.streams {
            ring.extend(pm4::indirect_buffer(*va, *dwords));
        }
        ring.extend(pm4::threads(pm4::SYNC | pm4::BOTH));
        ring.extend(pm4::event(pm4::CACHE_CLEAN));
        ring.extend(pm4::threads(pm4::SYNC | pm4::BR));
        ring.extend(pm4::fence(ended, work.ts, false));
        ring.extend(pm4::threads(pm4::BOTH));
        ring.extend(pm4::marker(pm4::MARK_IDLE));
        ring.extend(pm4::threads(pm4::BR));
        self.gmu.sched.active = Some((level, work, cx.now()));
        self.sched_emits(cx, level, &ring);
        self.later(cx.now(), PATIENCE, Event::Patience);
    }
    /// The core interrupts the firmware, not the host.
    pub(crate) fn sched_cause(&mut self, bits: u32) -> bool {
        let mine = self.gmu.sched.on && !self.gmu.dead;
        if mine {
            self.gmu.sched.causes |= bits;
        }
        mine
    }
    fn sched_looks(&mut self, cx: &mut Ctx) {
        let causes = std::mem::take(&mut self.gmu.sched.causes);
        let bad = |bit: hw::Field<u32>| RbbmInt0(causes).is_set(bit);
        if bad(RbbmInt0::HANG_DETECT) {
            return self.sched_fails(cx, 601, &[]);
        }
        if bad(RbbmInt0::CP_HW_ERROR) {
            // Refused opcode and register: of BV, or rather of BR.
            let of = |pipe: u8, reg: usize| self.peek(pipe, (reg / 4) as u32);
            let (mut error, mut pairs) = (700, Vec::new());
            for (pipe, first, key) in [(2, 610, 4), (1, 604, 1)] {
                let status = CpPipeInt(of(pipe, regs::CP_INTERRUPT_STATUS_PIPE.offset));
                if status.is_set(CpPipeInt::OPCODE_ERROR) {
                    error = first;
                    pairs = vec![(key, of(pipe, regs::CP_SQE_STAT_DATA_PIPE.offset))];
                } else if status.is_set(CpPipeInt::REGISTER_PROTECTION_ERROR) {
                    error = first + 1;
                    pairs = vec![(key + 1, of(pipe, regs::CP_PROTECT_STATUS_PIPE.offset))];
                }
            }
            return self.sched_fails(cx, error, &pairs);
        }
        let (now, s) = (cx.now(), &self.gmu.sched);
        let late = |a: &(usize, Submission, Instant)| now.since(a.2) >= PATIENCE;
        if s.bail_out && s.active.as_ref().is_some_and(late) && !self.maps.stalled {
            self.sched_fails(cx, 603, &[]);
        }
    }
    /// Tell the host of an error of what runs, and stop for good if it is
    /// one of those.
    pub(crate) fn sched_fails(&mut self, cx: &mut Ctx, error: u32, pairs: &[(u32, u32)]) {
        let who = match &self.gmu.sched.active {
            Some((_, work, _)) => (work.context, work.ts),
            None => (0, 0),
        };
        self.sched_fails_for(cx, who, error, pairs);
    }
    pub(crate) fn sched_fails_for(
        &mut self,
        cx: &mut Ctx,
        (context, ts): (u32, u32),
        error: u32,
        pairs: &[(u32, u32)],
    ) {
        let mut words = vec![0, 1, context, 0, ts, 0, 0, 0, error];
        words.push((pairs.len() as u32 * 2) << 16 | 1);
        words.extend(pairs.iter().flat_map(|(k, v)| [*k, *v]));
        words.extend([2 << 16 | 4, 1, 2]);
        words[0] = (words.len() as u32) << 8 | u32::from(id::BAD);
        self.gmu_sends(cx, 1, &words);
        if !matches!(error, 650..=652 | 654 | 655) {
            self.gmu.sched.failed = true;
        }
    }
    /// The registers of the interprocessor interrupts are nobody's memory.
    #[must_use]
    pub const fn ipc_registers() -> BusAddr {
        BusAddr(0x0110_0000)
    }
    pub(crate) fn lost_interrupt(&mut self) -> bool {
        for i in &mut self.injected {
            if let Injection::DropInterrupts(left @ 1..) = i {
                *left -= 1;
                return true;
            }
        }
        false
    }
}
