//! One queue: a command stream interpreter with its scoreboard and heap.

use crate::{Violation, asm, cache::Unit, chip::Chip, mmu::Stop};
use core::time::Duration;
use hw::time::{Instant, us};
use mali_csf::{
    iface::{CsReq, CsStatusBlockedReason, CsStatusWait, blocked_reason},
    regs::exception,
};
use sim::Ctx;

/// Instructions per turn, and the time until the next turn if they were not
/// enough. It doubles this many times for a stream that goes on and on, so
/// that seconds of an endless one are quick to simulate.
const TURN: usize = 64;
const TURN_TIME: Duration = us(100);
const TURN_DOUBLINGS: u32 = 6;
/// How often a stalled access is tried again.
const RETRY: Duration = us(50);
/// Time to fill one heap chunk.
const CHUNK_TIME: Duration = us(20);
const CALL_DEPTH: usize = 8;

/// What the firmware has to tell the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Event {
    Fault(u8, u64),
    Fatal(u8, u64),
    TilerOom,
    ProtectedPending,
    /// A sync object changed.
    Sync,
}

#[derive(Clone, Copy, Debug)]
enum Kind {
    Compute(asm::Job),
    Flush(u32),
    /// Chunks still wanted.
    Tiler(u32),
    Fragment,
    /// Done by [`crate::Cores`] when it was issued.
    Drawn,
    /// End of tiling, or chunks given back.
    Settled,
}

/// Work that holds a scoreboard entry.
#[derive(Clone, Debug)]
struct Work {
    slot: u8,
    kind: Kind,
    /// `None`: never, or not until something else happens.
    until: Option<Instant>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Blocked {
    #[default]
    No,
    Scoreboard(u16),
    Sync {
        va: u64,
        value: u64,
        condition: u32,
        wide: bool,
    },
    Protected,
}

#[derive(Clone, Debug, Default)]
struct Heap {
    context: u64,
    /// Encoded pointer to the chunk to fill next. `None`: the context has
    /// not been read yet.
    next: Option<u64>,
    vt_start: u32,
    vt_end: u32,
    frag_end: u32,
    /// Waits for the host's answer to `TILER_OOM`.
    waiting: bool,
    /// The last chunk the host gave.
    last_answer: u64,
    /// The stream to call when the host has no chunk: address and bytes.
    handler: Option<(u64, u64)>,
    /// How deep the stack is while it runs.
    handling: Option<usize>,
}

/// What a group may use.
#[derive(Clone, Copy)]
pub(crate) struct Endpoints {
    pub(crate) compute: bool,
    pub(crate) tiler: bool,
    /// Shader cores the MCU may power for it.
    pub(crate) cores: u64,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct Queue {
    pub(crate) running: bool,
    /// Stopped by a fatal error.
    pub(crate) dead: bool,
    pub(crate) base: u64,
    pub(crate) size: u64,
    pub(crate) doorbell: u8,
    pub(crate) input: u32,
    pub(crate) output: u32,
    pub(crate) insert: u64,
    pub(crate) extract: u64,
    /// The `IDLE_` levels of `CS_REQ`.
    pub(crate) idle_when: u32,
    /// `EXTRACT` as the output page has it.
    pub(crate) published: Option<u64>,
    /// When the output page will have it, if somebody rang for it.
    pub(crate) publish: Option<Instant>,
    /// When to run next.
    pub(crate) at: Option<Instant>,
    /// Last time a job got anywhere.
    pub(crate) progress: Instant,
    regs: Vec<u32>,
    /// Called streams: next instruction and end.
    stack: Vec<(u64, u64)>,
    work: Vec<Work>,
    blocked: Blocked,
    /// Full turns in a row, at most `TURN_DOUBLINGS`.
    turns: u32,
    /// In the error state until an `ERROR_BARRIER`.
    error: u8,
    heap: Heap,
    /// Scoreboard entry that endpoint work holds, if the stream has chosen
    /// one. Mesa: v11.xml `CS SET_STATE_IMM32`, state `SB_SEL_ENDPOINT`
    endpoint: Option<u8>,
}

/// The status words of a queue.
pub(crate) struct Status {
    pub(crate) pointer: u64,
    pub(crate) wait: CsStatusWait,
    pub(crate) sync: (u64, u64),
    pub(crate) scoreboards: u32,
    pub(crate) reason: CsStatusBlockedReason,
}

/// How an instruction ended.
enum Done {
    Next,
    /// Try the same one later.
    Again,
    Fatal(u8, u64),
}

impl From<Stop> for Done {
    fn from(stop: Stop) -> Self {
        match stop {
            Stop::Stall => Self::Again,
            Stop::Terminated => Self::Fatal(exception::CS_BUS_FAULT, 0),
        }
    }
}

struct Env<'a, 'b> {
    chip: &'a mut Chip,
    cx: &'b mut Ctx,
    space: u8,
    endpoints: Endpoints,
    events: &'a mut Vec<Event>,
}

impl Env<'_, '_> {
    fn read<const N: usize>(&mut self, va: u64) -> Result<[u8; N], Stop> {
        let mut b = [0; N];
        self.chip
            .read(self.cx, self.space, Unit::Stream, va, &mut b)?;
        Ok(b)
    }
    fn read64(&mut self, va: u64) -> Result<u64, Stop> {
        self.read(va).map(u64::from_le_bytes)
    }
    fn write(&mut self, va: u64, src: &[u8]) -> Result<bool, Stop> {
        self.chip.write(self.cx, self.space, Unit::Stream, va, src)
    }
    /// A write by a shader core or the tiler.
    fn core_write(&mut self, va: u64, src: &[u8]) -> Result<bool, Stop> {
        self.chip.write(self.cx, self.space, Unit::Core, va, src)
    }
    /// Have something done by what a test has installed. `None`: nothing is.
    fn cores<T>(
        &mut self,
        f: impl FnOnce(&mut dyn crate::Cores, &mut Through<'_>) -> T,
    ) -> Option<(T, Option<Stop>)> {
        let mut cores = self.chip.cores.take()?;
        let mut through = Through {
            chip: &mut *self.chip,
            cx: &mut *self.cx,
            space: self.space,
            stopped: None,
        };
        let out = f(&mut *cores, &mut through);
        let stopped = through.stopped;
        self.chip.cores = Some(cores);
        Some((out, stopped))
    }
}

/// Memory as shader cores see it.
struct Through<'a> {
    chip: &'a mut Chip,
    cx: &'a mut Ctx,
    space: u8,
    /// Why the last access went nowhere.
    stopped: Option<Stop>,
}

impl Through<'_> {
    fn did(&mut self, r: Result<(), Stop>) -> bool {
        self.stopped = r.err();
        self.stopped.is_none()
    }
}

impl crate::Memory for Through<'_> {
    fn read(&mut self, va: u64, dst: &mut [u8]) -> bool {
        let r = self.chip.read(self.cx, self.space, Unit::Core, va, dst);
        self.did(r)
    }
    fn fetch(&mut self, va: u64, dst: &mut [u8]) -> bool {
        let r = self.chip.fetch(self.cx, self.space, va, dst);
        self.did(r)
    }
    fn write(&mut self, va: u64, src: &[u8]) -> bool {
        let r = self.chip.write(self.cx, self.space, Unit::Core, va, src);
        self.did(r.map(drop))
    }
}

impl Queue {
    pub(crate) fn new(registers: u8) -> Self {
        Self {
            regs: vec![0; usize::from(registers)],
            ..Self::default()
        }
    }

    pub(crate) fn kick(&mut self, now: Instant) {
        if self.running && !self.dead {
            self.at = Some(now);
        }
    }

    /// Some sync object changed: look again, a moment later.
    pub(crate) fn sync_changed(&mut self, now: Instant) {
        if matches!(self.blocked, Blocked::Sync { .. }) {
            self.at = Some(now + us(1));
        }
    }

    /// Does a shader run that never ends?
    pub(crate) fn hung(&self) -> bool {
        let endless = |w: &Work| matches!(w.kind, Kind::Compute(_)) && w.until.is_none();
        self.work.iter().any(endless)
    }

    /// End shaders that never do. The queue is in the error state then.
    pub(crate) fn evict(&mut self) -> Option<Event> {
        if !self.hung() {
            return None;
        }
        self.work
            .retain(|w| !matches!(w.kind, Kind::Compute(_)) || w.until.is_some());
        self.error = exception::CSF_RES_EVICTION_TIMEOUT;
        Some(Event::Fault(self.error, 0))
    }

    /// Is the hardware working on a job (as opposed to waiting for the host)?
    pub(crate) fn busy(&self) -> bool {
        let stands = self.heap.waiting || self.heap.handling.is_some();
        let working = |w: &Work| !matches!(w.kind, Kind::Tiler(_)) || !stands;
        self.running && self.work.iter().any(working)
    }

    pub(crate) fn idle(&self) -> bool {
        if !self.running || self.dead {
            return true;
        }
        if !self.work.is_empty() {
            return false;
        }
        let allowed = |field: hw::Field<u32>| CsReq(self.idle_when).is_set(field);
        match self.blocked {
            Blocked::Sync { .. } => allowed(CsReq::IDLE_SYNC_WAIT),
            Blocked::Protected => allowed(CsReq::IDLE_PROTM_PEND),
            _ => self.at_end() && allowed(CsReq::IDLE_EMPTY),
        }
    }

    fn at_end(&self) -> bool {
        self.stack.is_empty() && self.extract == self.insert
    }

    /// Time stands still for a saved group: turn deadlines into rests.
    pub(crate) fn shift(&mut self, from: Instant, to: Instant) {
        for w in &mut self.work {
            w.until = w.until.map(|at| to + at.since(from));
        }
        self.progress = to;
        self.at = Some(to);
    }

    pub(crate) fn status(&self) -> Status {
        let (mut wait, mut sync, mut reason) = (CsStatusWait(0), (0, 0), blocked_reason::UNBLOCKED);
        match self.blocked {
            Blocked::No => {}
            Blocked::Scoreboard(mask) => {
                reason = blocked_reason::SB_WAIT;
                wait = wait
                    .with(CsStatusWait::SB_MASK, mask.into())
                    .with(CsStatusWait::SB_SOURCE, 8);
            }
            Blocked::Sync {
                va,
                value,
                condition,
                wide,
            } => {
                reason = blocked_reason::SYNC_WAIT;
                sync = (va, value);
                wait = wait
                    .with(CsStatusWait::SYNC_WAIT, 1)
                    .with(CsStatusWait::SYNC_WAIT_SIZE, wide.into())
                    .with(CsStatusWait::SYNC_WAIT_CONDITION, condition);
            }
            Blocked::Protected => wait = wait.with(CsStatusWait::PROTM_PEND, 1),
        }
        let pointer = self
            .stack
            .last()
            .map_or(self.base + self.extract % self.size.max(1), |(at, _)| *at);
        Status {
            pointer,
            wait,
            sync,
            scoreboards: self.scoreboards(),
            reason: CsStatusBlockedReason(reason),
        }
    }

    fn scoreboards(&self) -> u32 {
        self.work.iter().fold(0, |bits, w| bits | 1 << w.slot)
    }

    /// `CS_HEAP_VT_START`, `_VT_END`, `_FRAG_END` and `_ADDRESS`.
    pub(crate) fn heap(&self) -> ([u32; 3], u64) {
        let h = &self.heap;
        ([h.vt_start, h.vt_end, h.frag_end], h.context)
    }

    pub(crate) fn waits_for_heap(&self) -> bool {
        self.heap.waiting
    }

    /// The host acknowledged `TILER_OOM` with this chunk pointer. Returns
    /// whether the answer is new.
    pub(crate) fn heap_answer(&mut self, now: Instant, chunk: u64) -> bool {
        self.heap.waiting = false;
        self.heap.next = Some(chunk);
        let fresh = chunk == 0 || chunk != self.heap.last_answer;
        self.heap.last_answer = chunk;
        if let (0, Some((at, size)), None) = (chunk, self.heap.handler, self.heap.handling) {
            // The job stands still until its own handler returns.
            self.stack.push((at, at + size));
            self.heap.handling = Some(self.stack.len());
        } else {
            self.tiler_goes_on(now, chunk != 0);
        }
        self.at = Some(now);
        fresh
    }

    /// Tiler work goes on, or is given up with OOM.
    fn tiler_goes_on(&mut self, now: Instant, room: bool) {
        for w in &mut self.work {
            if matches!(w.kind, Kind::Tiler(_)) {
                w.until = Some(now);
                if !room {
                    w.kind = Kind::Tiler(u32::MAX);
                }
            }
        }
    }

    /// Run until blocked, out of instructions or out of turn.
    pub(crate) fn run(
        &mut self,
        chip: &mut Chip,
        cx: &mut Ctx,
        space: u8,
        endpoints: Endpoints,
    ) -> Vec<Event> {
        let now = cx.now();
        let mut events = Vec::new();
        let mut env = Env {
            chip,
            cx,
            space,
            endpoints,
            events: &mut events,
        };
        self.at = None;
        self.finish_work(&mut env);
        if self.running && !self.dead {
            self.turn(&mut env);
        }
        if self.dead {
            self.at = None;
        }
        let next = self.work.iter().filter_map(|w| w.until).min();
        // Work that is due and could not finish is stalled.
        let next = next.map(|at| if at <= now { now + RETRY } else { at });
        self.at = self.at.into_iter().chain(next).min();
        events
    }

    fn turn(&mut self, env: &mut Env) {
        let now = env.cx.now();
        let turns = core::mem::take(&mut self.turns);
        for _ in 0..TURN {
            self.blocked = Blocked::No;
            let (at, called) = match self.stack.last() {
                Some((at, end)) if at == end => {
                    let depth = self.stack.len();
                    self.stack.pop();
                    if self.heap.handling == Some(depth) {
                        // It has to have given the chunks back.
                        self.heap.handling = None;
                        self.tiler_goes_on(now, self.heap.next.is_none());
                        self.at = Some(now);
                        return;
                    }
                    if self.stack.is_empty() {
                        self.extract += 8;
                    }
                    continue;
                }
                Some((at, _)) => (*at, true),
                None if self.extract >= self.insert => return,
                None => (self.base + self.extract % self.size, false),
            };
            let depth = self.stack.len();
            let done = match env.read64(at) {
                Ok(instruction) => self.execute(env, instruction, called),
                Err(stop) => stop.into(),
            };
            match done {
                Done::Next if called => self.stack[depth - 1].0 += 8,
                // The ring moves on when the called stream returns.
                Done::Next if self.stack.is_empty() => self.extract += 8,
                Done::Next => {}
                Done::Again => {
                    if self.blocked == Blocked::No {
                        self.at = Some(now + RETRY);
                    }
                    return;
                }
                Done::Fatal(kind, info) => {
                    self.dead = true;
                    let info = if info == 0 { at } else { info };
                    env.events.push(Event::Fatal(kind, info));
                    return;
                }
            }
        }
        self.at = Some(now + TURN_TIME * (1 << turns));
        self.turns = TURN_DOUBLINGS.min(turns + 1);
    }

    fn reg(&self, n: u8) -> Option<u32> {
        self.regs.get(usize::from(n)).copied()
    }
    fn pair(&self, n: u8) -> Option<u64> {
        let hi = self.reg(n.checked_add(1)?)?;
        Some(u64::from(self.reg(n)?) | u64::from(hi) << 32)
    }
    fn set(&mut self, n: usize, v: u32) -> Option<()> {
        *self.regs.get_mut(n)? = v;
        Some(())
    }

    /// `None`: not an instruction, or an operand is no register.
    fn execute(&mut self, env: &mut Env, i: u64, called: bool) -> Done {
        let done = self
            .decode(env, i, called)
            .unwrap_or(Done::Fatal(exception::CS_INSTR_INVALID, 0));
        let work = matches!(i >> 56, 6 | 7);
        if called && !work && matches!(done, Done::Next) {
            let _ = env.cores(|c, _| c.after(i));
        }
        done
    }

    /// Work on corners or pixels. `other` is what it is without anybody who
    /// knows how to do it.
    fn draw(&mut self, env: &mut Env, i: u64, slot: u8, called: bool, other: Kind) -> Done {
        let slot = self.endpoint.unwrap_or(slot);
        if self.error != 0 || !called {
            return self.start(env, slot, other);
        }
        let kind = match env.cores(|c, m| c.before(i, m)) {
            None => other,
            Some((_, Some(stop))) => return stop.into(),
            Some((Err(kind), None)) => {
                self.fail(env, kind, 0);
                return Done::Next;
            }
            Some((Ok(()), None)) => Kind::Drawn,
        };
        self.start(env, slot, kind)
    }

    fn decode(&mut self, env: &mut Env, instruction: u64, called: bool) -> Option<Done> {
        let [low0, low1, mask0, mask1, src1, src0, dst, code] = instruction.to_le_bytes();
        let low = u32::from_le_bytes([low0, low1, mask0, mask1]);
        let (offset, mask) = (i64::from((low as u16).cast_signed()), (low >> 16) as u16);
        let now = env.cx.now();
        Some(match code {
            // NOP, REQ_RESOURCE
            0 | 34 => Done::Next,
            1 => {
                self.set(dst.into(), low)?;
                self.set(usize::from(dst) + 1, (instruction >> 32 & 0xffff) as u32)?;
                Done::Next
            }
            2 => {
                self.set(dst.into(), low)?;
                Done::Next
            }
            3 => {
                if self.scoreboards() & u32::from(mask) != 0 {
                    self.blocked = Blocked::Scoreboard(mask);
                    Done::Again
                } else {
                    Done::Next
                }
            }
            4 => {
                let job = match env.read(self.pair(src0)?) {
                    Ok(b) => asm::Job::parse(&b),
                    Err(stop) => return Some(stop.into()),
                };
                self.start(env, dst, Kind::Compute(job))
            }
            6 => {
                let other = Kind::Tiler(self.reg(src0)?);
                self.draw(env, instruction, dst, called, other)
            }
            7 => self.draw(env, instruction, dst, called, Kind::Fragment),
            // FINISH_TILING, and FINISH_FRAGMENT with a pair of pairs.
            9 | 11 => {
                if code == 11 {
                    self.pair(src0)?;
                    self.pair(src1)?;
                    // Without the count the pass goes on, with its chunks from the start.
                    if low & 1 != 0 {
                        self.heap.frag_end += 1;
                    } else {
                        self.heap.next = None;
                    }
                }
                self.start(env, self.endpoint.unwrap_or(dst), Kind::Settled)
            }
            20 | 21 => {
                let base = self.pair(src0)?.wrapping_add_signed(offset);
                // In memory they have no gaps. Mesa: `cs_load_to()`, whose
                // callers give the offset of the first one asked for.
                let which = (0..16).filter(|n| mask & 1 << n != 0);
                for (i, n) in (0_u64..).zip(which) {
                    let (va, n) = (base + 4 * i, usize::from(dst) + n);
                    let r = if code == 20 {
                        env.read(va)
                            .map(|b| self.set(n, u32::from_le_bytes(b)))
                            .map(|r| r.is_some())
                    } else {
                        let v = *self.regs.get(n)?;
                        env.write(va, &v.to_le_bytes()).map(|_| true)
                    };
                    match r {
                        Ok(true) => {}
                        Ok(false) => return None,
                        Err(stop) => return Some(stop.into()),
                    }
                }
                Done::Next
            }
            22 if called => {
                let (at, _) = self.stack.last_mut()?;
                *at = at.wrapping_add_signed(offset * 8);
                Done::Next
            }
            // SET_EXCEPTION_HANDLER, of which there is one kind here: no heap left.
            25 => {
                let (at, size) = (self.pair(src0)?, u64::from(self.reg(src1)?));
                if low != 2 || at % 8 != 0 || size % 8 != 0 {
                    return None;
                }
                self.heap.handler = (size != 0).then_some((at, size));
                Done::Next
            }
            // SET_STATE_IMM32: which entries endpoint work and all else hold.
            28 => {
                match src1 {
                    0 => self.endpoint = Some(low.try_into().ok()?),
                    1 if low < 16 => {}
                    _ => return None,
                }
                Done::Next
            }
            32 => {
                let (va, size) = (self.pair(src0)?, u64::from(self.reg(src1)?));
                if self.stack.len() == CALL_DEPTH {
                    return Some(Done::Fatal(exception::CS_CALL_STACK_OVERFLOW, 0));
                }
                if va % 8 != 0 || size % 8 != 0 {
                    return None;
                }
                if !called {
                    self.endpoint = None;
                    let _ = env.cores(|c, _| c.begin());
                }
                self.stack.push((va, va + size));
                Done::Next
            }
            36 => {
                let id = self.reg(src0)?;
                let mode = low & 0xfff;
                let skip = id != 0 && id != env.chip.latest_flush;
                if !skip {
                    env.chip.count_flush(mode);
                    let until = Some(now + env.chip.cfg.latency.flush);
                    let kind = Kind::Flush(mode);
                    self.work.push(Work {
                        slot: dst & 0xf,
                        kind,
                        until,
                    });
                }
                Done::Next
            }
            37 | 38 | 51 | 52 => {
                let wide = code >= 51;
                let (va, add) = (self.pair(src0)?, matches!(code, 37 | 51));
                let value = if wide {
                    self.pair(src1)?
                } else {
                    self.reg(src1)?.into()
                };
                match self.signal(env, va, value, wide, add, low & 1 != 0) {
                    Ok(()) => Done::Next,
                    Err(stop) => stop.into(),
                }
            }
            39 | 53 => {
                let wide = code == 53;
                let (va, condition) = (self.pair(src0)?, low >> 28);
                let value = if wide {
                    self.pair(src1)?
                } else {
                    self.reg(src1)?.into()
                };
                let (now, status) = match sync_object(env, va, wide) {
                    Ok(v) => v,
                    Err(stop) => return Some(stop.into()),
                };
                let met = match condition {
                    0 => now <= value,
                    1 => now > value,
                    5 => now >= value,
                    _ => return None,
                };
                if status != 0 && low & 1 == 0 && self.error == 0 {
                    self.fail(env, exception::CS_INHERIT_FAULT, va);
                    Done::Next
                } else if met {
                    Done::Next
                } else {
                    self.blocked = Blocked::Sync {
                        va,
                        value,
                        condition,
                        wide,
                    };
                    Done::Again
                }
            }
            40 => {
                let hz = [env.chip.cfg.timestamp_hz, env.chip.cfg.gpu_hz];
                let hz = *hz.get(usize::from(src1))?;
                let v = Chip::time_ticks(now - Instant::ZERO, hz);
                match env.write(
                    self.pair(src0)?.wrapping_add_signed(offset),
                    &v.to_le_bytes(),
                ) {
                    Ok(_) => Done::Next,
                    Err(stop) => stop.into(),
                }
            }
            41 => {
                self.blocked = Blocked::Protected;
                env.events.push(Event::ProtectedPending);
                Done::Again
            }
            47 => {
                self.error = 0;
                Done::Next
            }
            48 => {
                self.heap.context = self.pair(src0)?;
                self.heap.next = None;
                Done::Next
            }
            // HEAP_OPERATION: tiling begins, tiling ends.
            49 => {
                match src1 {
                    0 => self.heap.vt_start += 1,
                    1 => self.heap.vt_end += 1,
                    _ => return None,
                }
                Done::Next
            }
            _ => return None,
        })
    }

    fn fail(&mut self, env: &mut Env, kind: u8, info: u64) {
        self.error = kind;
        env.events.push(Event::Fault(kind, info));
    }

    fn signal(
        &self,
        env: &mut Env,
        va: u64,
        value: u64,
        wide: bool,
        add: bool,
        propagate: bool,
    ) -> Result<(), Stop> {
        let (old, _) = sync_object(env, va, wide)?;
        let new = if add { old.wrapping_add(value) } else { value };
        let size = if wide { 8 } else { 4 };
        let cached = env.write(va, &new.to_le_bytes()[..size])?;
        if cached {
            env.chip.note(Violation::CachedSyncObject(va));
        }
        if propagate && self.error != 0 {
            env.write(va + size as u64, &u32::from(self.error).to_le_bytes())?;
        }
        env.events.push(Event::Sync);
        Ok(())
    }

    /// Issue work that needs an endpoint.
    fn start(&mut self, env: &mut Env, slot: u8, kind: Kind) -> Done {
        let now = env.cx.now();
        let slot = slot & 0xf;
        if self.error != 0 {
            // Dropped until the error barrier.
            return Done::Next;
        }
        let tiler = matches!(kind, Kind::Tiler(_));
        let allowed = if tiler {
            env.endpoints.tiler
        } else {
            env.endpoints.compute || !matches!(kind, Kind::Compute(_))
        };
        if !allowed {
            return Done::Fatal(exception::CS_ENDPOINT_FAULT, 0);
        }
        self.heap.vt_start += u32::from(tiler);
        let power = env.chip.cfg.latency.power;
        let cores = env.endpoints.cores;
        let missing = cores & !env.chip.shader.ready != 0;
        let mut begin = now;
        if missing {
            env.chip.shader.go(cores, now + power);
            env.chip.tiler.go(env.chip.cfg.tiler_present, now + power);
            begin = now + power;
        }
        let time = match kind {
            Kind::Compute(job) if job.micros == asm::Job::FOREVER => None,
            Kind::Compute(job) => Some(us(job.micros.into())),
            _ => Some(CHUNK_TIME),
        };
        if self.work.is_empty() {
            self.progress = begin;
        }
        // Without cores nothing ever starts.
        let until = time.filter(|_| cores != 0).map(|t| begin + t);
        self.work.push(Work { slot, kind, until });
        Done::Next
    }

    fn finish_work(&mut self, env: &mut Env) {
        let now = env.cx.now();
        let mut kept = Vec::new();
        for mut w in core::mem::take(&mut self.work) {
            if w.until.is_none_or(|at| at > now) || !self.finish(env, &mut w) {
                kept.push(w);
            } else {
                self.progress = now;
            }
        }
        self.work = kept;
    }

    /// Returns whether the work is over.
    fn finish(&mut self, env: &mut Env, w: &mut Work) -> bool {
        match &mut w.kind {
            Kind::Compute(job) if job.fault != 0 => {
                let (fault, address) = (job.fault, job.address);
                self.fail(env, fault, address);
                true
            }
            Kind::Compute(job) => match env.core_write(job.address, &job.value.to_le_bytes()) {
                Ok(_) => true,
                Err(Stop::Stall) => false,
                Err(Stop::Terminated) => {
                    let address = job.address;
                    self.fail(env, exception::CS_BUS_FAULT, address);
                    true
                }
            },
            Kind::Flush(payload) => {
                env.chip.mmu.caches.flush(env.cx.bus(), *payload);
                true
            }
            Kind::Drawn | Kind::Settled => true,
            Kind::Fragment => {
                self.heap.frag_end += 1;
                true
            }
            Kind::Tiler(u32::MAX) => {
                self.heap.vt_end += 1;
                let context = self.heap.context;
                self.fail(env, exception::OOM, context);
                true
            }
            Kind::Tiler(0) => {
                self.heap.vt_end += 1;
                true
            }
            Kind::Tiler(chunks) => match self.take_chunk(env) {
                Ok(true) => {
                    *chunks -= 1;
                    self.progress = env.cx.now();
                    w.until = Some(env.cx.now() + CHUNK_TIME);
                    false
                }
                Ok(false) => {
                    w.until = None;
                    self.heap.waiting = true;
                    env.events.push(Event::TilerOom);
                    false
                }
                Err(Stop::Stall) => false,
                Err(Stop::Terminated) => {
                    let context = self.heap.context;
                    self.fail(env, exception::CS_BUS_FAULT, context);
                    true
                }
            },
        }
    }

    /// Move to the next chunk of the list. `false`: there is none.
    fn take_chunk(&mut self, env: &mut Env) -> Result<bool, Stop> {
        let chunk = match self.heap.next {
            Some(chunk) => chunk,
            None => env.read64(self.heap.context)?,
        };
        if chunk == 0 {
            self.heap.next = Some(0);
            return Ok(false);
        }
        // The header links to the next one. The rest gets written.
        let header = chunk & !0xfff;
        let next = env.read64(header)?;
        env.core_write(header + 64, &[0xc4; 64])?;
        self.heap.next = Some(next);
        Ok(true)
    }
}

/// Value and error status of a sync object.
fn sync_object(env: &mut Env, va: u64, wide: bool) -> Result<(u64, u32), Stop> {
    let (value, status) = if wide {
        (env.read64(va)?, va + 8)
    } else {
        (u32::from_le_bytes(env.read(va)?).into(), va + 4)
    };
    Ok((value, u32::from_le_bytes(env.read(status)?)))
}
