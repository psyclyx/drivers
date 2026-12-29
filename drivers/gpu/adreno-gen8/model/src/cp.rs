//! The command processor: two threads that read the same ring, each at its
//! own pace, and run streams without privilege.
use crate::maps::Client;
use crate::stream::{BIN, BINNING, DRAW, HANG, SPIN, WORK};
use crate::switch::{Aside, Habits};
use crate::{Event, Injection, MAGIC, Model, Violation, is_banked};
use adreno_gen8::fault::SmmuFault;
use adreno_gen8::regs::{self, CpPipeInt, RbbmInt0, number};
use adreno_gen8::{RING_WORDS, pm4};
use hw::BusAddr;
use hw::time::{Instant, us};
use sim::Ctx;
use std::collections::BTreeMap;
use std::time::Duration;

/// What the microcode does.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum Engine {
    #[default]
    Off,
    Running,
    Halted,
    /// It reads nothing any more.
    Dead,
}

/// Where a thread is in one level of the program: the packet it is at.
#[derive(Debug, Clone, Copy)]
struct Frame {
    va: u64,
    at: u64,
    /// Words in all. The ring has no end.
    size: u64,
    /// Words of the packet that called the next level.
    call: u64,
}

const RING: Frame = Frame {
    va: 0,
    at: 0,
    size: u64::MAX,
    call: 0,
};

/// One thread.
#[derive(Debug, Clone)]
pub(crate) struct Thread {
    /// Which it is, as the packets name it.
    pipe: u8,
    /// Ring index.
    pub(crate) read: u32,
    frames: Vec<Frame>,
    /// Address and words left, per level, of the last stream.
    pub(crate) last: Vec<(u64, u32)>,
    /// Which threads take packets, and whether BR takes all.
    takes: u32,
    pub(crate) free: Instant,
    /// It is at a place that the kernel offers.
    pub(crate) offers: bool,
    /// In a draw that never ends.
    hangs: bool,
    blocked: bool,
    pub(crate) spins: bool,
    /// What was drawn and not written back.
    cache: BTreeMap<u64, u32>,
    /// Where in the ring the last stream was called.
    called: u64,
}

impl Thread {
    fn new(pipe: u32) -> Self {
        Self {
            pipe: pipe as u8,
            read: 0,
            frames: vec![RING],
            last: Vec::new(),
            takes: pm4::SERIAL,
            free: Instant::ZERO,
            offers: false,
            hangs: false,
            blocked: false,
            spins: false,
            cache: BTreeMap::new(),
            called: 0,
        }
    }
    /// Its place in the program, to compare with the other's.
    fn place(&self) -> Vec<u64> {
        self.frames.iter().map(|f| f.at).collect()
    }
    /// In a stream, with nothing half done.
    pub(crate) fn between_bins(&self) -> bool {
        self.frames.len() > 1 && !self.hangs && !self.spins
    }
    fn mine(&self) -> bool {
        if self.takes & pm4::SERIAL != 0 {
            u32::from(self.pipe) == pm4::BR
        } else {
            self.takes & u32::from(self.pipe) != 0
        }
    }
}

#[derive(Debug, Clone)]
pub(crate) struct Cp {
    pub(crate) engine: Engine,
    pub(crate) threads: [Thread; 2],
    pub(crate) write: u32,
    pub(crate) initialized: bool,
    pub(crate) secure: bool,
    /// The kernel said that the core may collapse.
    pub(crate) idle_marked: bool,
    /// Address of the list of registers to restore.
    pub(crate) restore: Option<u64>,
    pub(crate) hang_seen: bool,
    /// The rings that are not in it, by the address of their record.
    pub(crate) aside: BTreeMap<u64, Aside>,
    pub(crate) habits: Habits,
    pub(crate) changing: bool,
    pub(crate) changes: u32,
    /// When something last moved.
    moved: Instant,
}

impl Default for Cp {
    fn default() -> Self {
        Self {
            engine: Engine::Off,
            threads: [Thread::new(pm4::BR), Thread::new(pm4::BV)],
            write: 0,
            initialized: false,
            secure: true,
            idle_marked: false,
            restore: None,
            hang_seen: false,
            aside: BTreeMap::new(),
            habits: Habits::default(),
            changing: false,
            changes: 0,
            moved: Instant::ZERO,
        }
    }
}

impl Cp {
    pub(crate) fn busy(&self) -> bool {
        let behind = |t: &Thread| t.read != self.write;
        matches!(self.engine, Engine::Running | Engine::Dead) && self.threads.iter().any(behind)
    }
    /// Both threads at this place of a ring, with nothing to do.
    pub(crate) fn restart(&mut self, at: u32) {
        for t in &mut self.threads {
            let (takes, pipe, free) = (t.takes, t.pipe, t.free);
            *t = Thread::new(u32::from(pipe));
            (t.takes, t.free, t.read) = (takes, free, at);
            t.frames[0].at = u64::from(at);
        }
        self.write = at;
    }
    pub(crate) fn wake(&mut self, now: Instant) {
        self.moved = now;
        for t in &mut self.threads {
            t.free = t.free.max(now);
        }
    }
}

/// What a packet came to.
enum Step {
    /// Go on after the packet, once this has passed.
    Next(Duration),
    /// Try again when something has changed.
    Wait,
    /// The packet has moved the thread by itself.
    Moved,
}

impl Model {
    /// The oldest page fault that nobody has asked for, as the SMMU's owner
    /// would copy it.
    pub fn take_fault(&mut self) -> Option<SmmuFault> {
        if self.maps.faults.is_empty() {
            return None;
        }
        let f = self.maps.faults.remove(0);
        Some(SmmuFault {
            fsr: 2 | u32::from(self.maps.stalled) << 30,
            far: f.va,
            fsynr0: u32::from(f.write) << 4,
            fsynr1: match f.client {
                Client::CommandProcessor => 0,
                Client::Shader => 3,
            },
            ttbr0: f.ttbr0,
            contextidr: f.tag,
        })
    }

    pub(crate) fn sqe_control(&mut self, cx: &mut Ctx, value: u32) {
        if value & 2 != 0 {
            self.cp.engine = Engine::Halted;
            return;
        }
        if value & 1 == 0 || self.cp.engine != Engine::Off {
            return;
        }
        if self.get(regs::GBIF_HALT.offset) & 3 != 0 {
            self.complain(Violation::StartedWhileHalted);
        }
        let privilege = [(1, 0x6f), (2, 0xf)]
            .iter()
            .all(|(p, v)| self.of_pipe(*p, regs::CP_APRIV_CNTL_PIPE) == *v);
        let protect = [1, 2]
            .iter()
            .all(|p| self.of_pipe(*p, regs::CP_PROTECT_CNTL_PIPE) & 0xb == 0xb);
        let spans = self.cfg.chip.protect.iter().all(|s| {
            let slot = regs::CP_PROTECT_REG_GLOBAL.at(usize::from(s.slot), 4);
            Some(self.get(slot.offset)) == s.encode().map(|v| v.0)
        });
        let statics = self.cfg.chip.statics.iter().all(|w| {
            let n = (w.offset / 4) as u32;
            let lost = n == number(regs::RB_GC_GMEM_PROTECT);
            // Written once more with another value.
            let hang = n == number(regs::RBBM_INTERFACE_HANG_INT_CNTL);
            let same = |p: u8| w.pipes & 1 << p == 0 || self.peek(p, n) == w.value;
            lost || hang || (0..8).all(same)
        });
        let ring = self.get(regs::CP_RB_CNTL_GC.offset) == 0x20c;
        for (fine, name) in [
            (privilege, "privilege"),
            (protect && spans, "register protection"),
            (statics, "static registers"),
            (ring, "ring"),
        ] {
            if !fine {
                self.complain(Violation::CoreSetup(name));
            }
        }
        let code = self.wide(regs::CP_SQE_INSTR_BASE_LO.offset);
        let word = self.maps.kernel(self.maps.ttbr0, code + 4);
        let fine = word.is_some_and(|pa| cx.read_u32_le(pa) == MAGIC);
        if word.is_none() {
            self.complain(Violation::KernelAccessRefused(code + 4));
        }
        self.cp.engine = if fine { Engine::Running } else { Engine::Dead };
        self.cp.wake(cx.now());
    }
    pub(crate) fn wide(&self, lo: usize) -> u64 {
        u64::from(self.get(lo + 4)) << 32 | u64::from(self.get(lo))
    }

    // ---- time --------------------------------------------------------------

    fn moves(&self) -> bool {
        self.gx
            && self.cp.engine == Engine::Running
            && !self.cp.changing
            && !self.maps.stalled
            && self.halt_ack.trailing_zeros() >= 2
            && self.presence.is_present()
    }
    /// When a thread does something next.
    pub(crate) fn cp_next(&self) -> Option<Instant> {
        let ready = |t: &&Thread| t.read != self.cp.write && !t.blocked && !t.spins;
        let threads = self.cp.threads.iter().filter(ready);
        threads.map(|t| t.free).min().filter(|_| self.moves())
    }
    /// When the hang detector has seen enough.
    pub(crate) fn hang_deadline(&self) -> Option<Instant> {
        let control = self.get(regs::RBBM_INTERFACE_HANG_INT_CNTL.offset);
        let watching = self.gx && self.cp.busy() && control & 1 << 30 != 0;
        let spins = self.cp.threads.iter().any(|t| t.spins);
        if !watching || self.cp.changing || self.cp.hang_seen || spins || self.cp_next().is_some() {
            return None;
        }
        let cycles = u64::from(control & 0x0fff_ffff);
        let limit = Duration::from_nanos(cycles * 1_000_000_000 / self.cfg.core_hz);
        Some(self.cp.moved + limit)
    }
    /// Everything up to now.
    pub(crate) fn run(&mut self, cx: &mut Ctx) {
        let now = cx.now();
        for t in &mut self.cp.threads {
            t.blocked = false;
        }
        loop {
            self.switch_begins(cx);
            if !self.moves() {
                return;
            }
            let ready = |i: &usize| {
                let t = &self.cp.threads[*i];
                t.read != self.cp.write && !t.blocked && !t.spins && t.free <= now
            };
            let Some(i) = [0, 1]
                .into_iter()
                .filter(ready)
                .min_by_key(|i| self.cp.threads[*i].free)
            else {
                return;
            };
            let before = self.cp.threads[i].free;
            if self.step(cx, i) {
                self.cp.moved = self.cp.moved.max(before);
                self.cp.threads[1 - i].blocked = false;
            } else {
                self.cp.threads[i].blocked = true;
            }
        }
    }

    // ---- one packet ----------------------------------------------------------

    fn user(&self, i: usize) -> bool {
        self.cp.threads[i].frames.len() > 1
    }
    /// A word of the program, `n` after the current packet.
    fn fetch(&mut self, cx: &mut Ctx, i: usize, n: u64) -> Option<u32> {
        let f = *self.cp.threads[i].frames.last()?;
        let user = self.user(i);
        let va = if user {
            f.va + (f.at + n) * 4
        } else {
            let base = self.wide(regs::CP_RB_BASE_LO_GC.offset);
            base + (f.at + n) % u64::from(RING_WORDS) * 4
        };
        let pa = self.maps.access(va, false, !user, Client::CommandProcessor);
        if pa.is_none() && !user {
            self.complain(Violation::KernelAccessRefused(va));
        }
        pa.map(|pa| cx.read_u32_le(pa))
    }
    /// Where a packet's own access goes.
    fn reach(&mut self, i: usize, va: u64, write: bool) -> Option<BusAddr> {
        let user = self.user(i);
        let pa = self.maps.access(va, write, !user, Client::CommandProcessor);
        if pa.is_none() && !user {
            self.complain(Violation::KernelAccessRefused(va));
        }
        pa
    }
    /// Go on `words` after the packet.
    fn advance(&mut self, cx: &mut Ctx, i: usize, words: u64) {
        let t = &mut self.cp.threads[i];
        let depth = t.frames.len();
        let f = t.frames.last_mut().expect("the ring");
        f.at += words;
        if depth > 1 {
            let left = f.size.saturating_sub(f.at) as u32;
            t.last[depth - 2].1 = left;
            return;
        }
        t.read = (f.at % u64::from(RING_WORDS)) as u32;
        let (read, reg) = match i {
            0 => (t.read, regs::CP_RB_RPTR_ADDR_LO_BR),
            _ => (t.read, regs::CP_RB_RPTR_ADDR_LO_BV),
        };
        let va = self.wide(reg.offset);
        if let Some(pa) = self.reach(i, va, true) {
            cx.write_u32_le(pa, read);
        }
    }

    /// Do one thing. `false` if it has to wait for something else.
    fn step(&mut self, cx: &mut Ctx, i: usize) -> bool {
        self.traffic = true;
        let start = self.cp.threads[i].free;
        self.cp.threads[i].offers = false;
        let cost = self.cfg.packet[i];
        let f = *self.cp.threads[i].frames.last().expect("the ring");
        if f.at >= f.size {
            // The stream has ended.
            self.cp.threads[i].frames.pop();
            let call = self.cp.threads[i].frames.last().expect("the ring").call;
            self.advance(cx, i, call);
            self.cp.threads[i].free = start + cost;
            return true;
        }
        let Some(header) = self.fetch(cx, i, 0) else {
            return self.lost(i);
        };
        let count = match header >> 28 {
            7 => u64::from(header & 0x3fff),
            4 => u64::from(header & 0x7f),
            _ => {
                if !self.user(i) {
                    self.complain(Violation::UnknownPacket(header));
                    self.cp.engine = Engine::Dead;
                    return false;
                }
                self.refuse(i, CpPipeInt::OPCODE_ERROR, header);
                0
            }
        };
        let kind = header >> 28;
        let opcode = (header >> 16 & 0x7f) as u8;
        // Which threads take part is for both to know.
        let taken = self.cp.threads[i].mine() || opcode == pm4::CP_THREAD_CONTROL && kind == 7;
        let mut words = Vec::new();
        if taken && (kind == 7 || kind == 4) {
            for n in 0..count.min(256) {
                let Some(w) = self.fetch(cx, i, 1 + n) else {
                    return self.lost(i);
                };
                words.push(w);
            }
        }
        let step = match kind {
            _ if !taken => Step::Next(Duration::ZERO),
            7 => self.opcode(cx, i, opcode, &words),
            4 => {
                self.registers(cx, i, header >> 8 & 0x3_ffff, &words);
                Step::Next(Duration::ZERO)
            }
            _ => Step::Next(Duration::ZERO),
        };
        match step {
            Step::Wait => return false,
            Step::Moved => self.cp.threads[i].free = start + cost,
            Step::Next(time) => {
                self.advance(cx, i, 1 + count);
                let end = start + cost + time;
                self.cp.threads[i].free = end;
                // Draws move all the time.
                self.cp.moved = self.cp.moved.max(end);
            }
        }
        true
    }
    /// The program could not be read. A stream ends there; the ring is the
    /// end of everything.
    fn lost(&mut self, i: usize) -> bool {
        if !self.user(i) {
            self.cp.engine = Engine::Dead;
            return false;
        }
        let f = self.cp.threads[i].frames.last_mut().expect("a stream");
        f.at = f.size;
        true
    }
    /// A stream asked for something that is not for it.
    fn refuse(&mut self, i: usize, why: hw::Field<u32>, word: u32) {
        let pipe = self.cp.threads[i].pipe;
        let status = CpPipeInt(0).with(why, 1).0;
        let data = if why == CpPipeInt::REGISTER_PROTECTION_ERROR {
            number(regs::CP_PROTECT_STATUS_PIPE)
        } else {
            number(regs::CP_SQE_STAT_DATA_PIPE)
        };
        self.regs.insert((pipe, data), word);
        let cause = number(regs::CP_INTERRUPT_STATUS_PIPE);
        self.regs.insert((pipe, cause), status);
        let global = 1 << (16 + u32::from(pipe) - 1);
        self.set(regs::CP_INTERRUPT_STATUS_GLOBAL.offset, global);
        let wanted = status & self.of_pipe(pipe, regs::CP_INTERRUPT_STATUS_MASK_PIPE) != 0
            && global & self.get(regs::CP_INTERRUPT_STATUS_MASK_GLOBAL.offset) != 0;
        if self.gmu.sched.on {
            // The firmware halts it, a choice like the rest of its scheduler.
            self.cp.engine = Engine::Dead;
        }
        if wanted {
            self.raise(RbbmInt0::CP_HW_ERROR.mask());
        }
    }

    fn registers(&mut self, cx: &mut Ctx, i: usize, first: u32, words: &[u32]) {
        let now = cx.now();
        let pipe = self.cp.threads[i].pipe;
        for (n, value) in (first..).zip(words) {
            if self.user(i) {
                let hit = self.cfg.chip.protect.iter().any(|s| {
                    let slot = regs::CP_PROTECT_REG_GLOBAL.at(usize::from(s.slot), 4);
                    let v = self.get(slot.offset);
                    let first = v & 0x3_ffff;
                    (first..=first + (v >> 18 & 0x1fff)).contains(&n)
                });
                let last = self.of_pipe(pipe, regs::CP_PROTECT_REG_PIPE.at(15, 4));
                if hit || last != 0 && n >= last & 0x3_ffff {
                    self.refuse(i, CpPipeInt::REGISTER_PROTECTION_ERROR, n);
                    continue;
                }
            }
            if n == number(regs::RBBM_PERFCTR_SRAM_INIT_CMD) {
                self.set(regs::RBBM_PERFCTR_SRAM_INIT_STATUS.offset, 0);
                self.later(now, us(1), Event::CountersClear);
            }
            let bank = if is_banked(self.cfg.chip, n) { pipe } else { 0 };
            self.regs.insert((bank, n), *value);
        }
    }

    #[allow(clippy::too_many_lines)] // one arm per packet
    fn opcode(&mut self, cx: &mut Ctx, i: usize, opcode: u8, words: &[u32]) -> Step {
        let user = self.user(i);
        let at = |n: usize| words.get(n).copied().unwrap_or(0);
        let wide = |n: usize| u64::from(at(n + 1)) << 32 | u64::from(at(n));
        let done = Step::Next(Duration::ZERO);
        let kernels = [
            pm4::CP_ME_INIT,
            pm4::CP_SMMU_TABLE_UPDATE,
            pm4::CP_SET_SECURE_MODE,
            pm4::CP_RESET_CONTEXT_STATE,
            pm4::CP_SET_PSEUDO_REGISTER,
            pm4::CP_SET_AMBLE,
            pm4::CP_CONTEXT_SWITCH_YIELD,
        ];
        if user && kernels.contains(&opcode) {
            self.refuse(i, CpPipeInt::OPCODE_ERROR, u32::from(opcode));
            return done;
        }
        match opcode {
            pm4::CP_NOP => return self.stand_in(i, words),
            pm4::CP_THREAD_CONTROL => {
                if at(0) & pm4::SYNC != 0 {
                    let (me, other) = (&self.cp.threads[i], &self.cp.threads[1 - i]);
                    if other.place() < me.place() {
                        return Step::Wait;
                    }
                }
                self.cp.threads[i].takes = at(0) & !pm4::SYNC;
            }
            pm4::CP_ME_INIT => {
                self.cp.initialized = true;
                self.cp.restore = Some(wide(4));
            }
            pm4::CP_SET_MARKER => match at(0) {
                pm4::MARK_IDLE => self.cp.idle_marked = true,
                pm4::MARK_BUSY => self.cp.idle_marked = false,
                _ => {}
            },
            pm4::CP_RESET_CONTEXT_STATE => {}
            pm4::CP_MEM_WRITE => {
                for (n, w) in (0..).zip(words.iter().skip(2)) {
                    if let Some(pa) = self.reach(i, wide(0) + n * 4, true) {
                        cx.write_u32_le(pa, *w);
                    }
                }
            }
            pm4::CP_EVENT_WRITE => {
                if at(0) & 0xff == pm4::CACHE_CLEAN {
                    self.clean(cx, i);
                }
                if words.len() == 4
                    && let Some(pa) = self.reach(i, wide(1), true)
                {
                    cx.write_u32_le(pa, at(3));
                }
                if at(0) & pm4::EVENT_IRQ != 0 {
                    self.raise(RbbmInt0::CACHE_CLEAN_TS.mask());
                }
            }
            pm4::CP_WAIT_TIMESTAMP => {
                let Some(pa) = self.reach(i, wide(1), false) else {
                    return done;
                };
                if (cx.read_u32_le(pa).wrapping_sub(at(3)).cast_signed()) < 0 {
                    return Step::Wait;
                }
            }
            pm4::CP_WAIT_REG_MEM => {
                let have = if at(0) & 0x10 == 0 {
                    self.peek(0, at(1))
                } else {
                    match self.reach(i, wide(1), false) {
                        Some(pa) => cx.read_u32_le(pa),
                        None => return done,
                    }
                };
                if have & at(4) != at(3) {
                    return Step::Wait;
                }
            }
            pm4::CP_SMMU_TABLE_UPDATE => {
                let place = self.cp.threads[i].frames[0].at;
                let other = &self.cp.threads[1 - i];
                if other.frames.len() > 1 || other.called > place {
                    self.complain(Violation::SwitchWhileBinning);
                }
                if self.aperture {
                    self.clean(cx, 0);
                    self.clean(cx, 1);
                    self.maps.ttbr0 = wide(0);
                    self.maps.tag = at(2);
                } else {
                    self.complain(Violation::ApertureClosed);
                }
            }
            pm4::CP_SET_SECURE_MODE => {
                if self.zap {
                    self.cp.secure = at(0) & 1 != 0;
                } else {
                    self.complain(Violation::SecureExitWithoutZap);
                }
            }
            // Which address, and where to: the record's is 1.
            pm4::CP_SET_PSEUDO_REGISTER => {
                for n in (0..words.len()).step_by(3) {
                    if at(n) == 1 {
                        self.cp.habits.record = Some(wide(n + 1));
                    }
                }
            }
            pm4::CP_SET_AMBLE => {
                if at(2) >> 20 != 3 {
                    self.complain(Violation::UnknownPacket(at(2)));
                }
                self.cp.habits.amble = Some((wide(0), at(2) & 0xf_ffff));
            }
            // Both threads meet here.
            pm4::CP_CONTEXT_SWITCH_YIELD => {
                self.cp.threads[i].offers = true;
                let (me, other) = (&self.cp.threads[i], &self.cp.threads[1 - i]);
                if other.place() < me.place() {
                    return Step::Wait;
                }
            }
            pm4::CP_INDIRECT_BUFFER => return self.call(i, wide(0), at(2), words.len() as u64),
            _ if user => self.refuse(i, CpPipeInt::OPCODE_ERROR, u32::from(opcode)),
            _ => self.complain(Violation::UnknownPacket(u32::from(opcode))),
        }
        done
    }

    fn call(&mut self, i: usize, va: u64, size: u32, payload: u64) -> Step {
        if size & 1 << 20 != 0 && !self.user(i) {
            self.complain(Violation::PrivilegedUser);
        }
        if self.cp.secure {
            self.complain(Violation::StillSecure);
        }
        let guard = number(regs::RB_GC_GMEM_PROTECT);
        let mut statics = self.cfg.chip.statics.iter();
        if let Some(w) = statics.find(|w| w.offset == regs::RB_GC_GMEM_PROTECT.offset)
            && self.peek(1, guard) != w.value
        {
            self.complain(Violation::MemoryUnguarded);
        }
        let t = &mut self.cp.threads[i];
        let depth = t.frames.len();
        // Two levels, and a third for state.
        if depth > 3 {
            self.refuse(
                i,
                CpPipeInt::OPCODE_ERROR,
                u32::from(pm4::CP_INDIRECT_BUFFER),
            );
            return Step::Next(Duration::ZERO);
        }
        let size = size & pm4::IB_SIZE_MASK;
        let caller = t.frames.last_mut().expect("the ring");
        caller.call = 1 + payload;
        t.called = t.called.max(t.frames[0].at);
        t.last.truncate(depth - 1);
        t.last.push((va, size));
        t.frames.push(Frame {
            va,
            at: 0,
            size: u64::from(size),
            call: 0,
        });
        Step::Moved
    }

    /// Packets that stand for draws.
    fn stand_in(&mut self, i: usize, words: &[u32]) -> Step {
        let at = |n: usize| words.get(n).copied().unwrap_or(0);
        let br = i == 0;
        let nanos = Duration::from_nanos(u64::from(at(1)));
        if !self.user(i) {
            return Step::Next(Duration::ZERO);
        }
        match at(0) {
            DRAW if br => self.draw(i, u64::from(at(2)) << 32 | u64::from(at(1)), at(3)),
            BIN if !br => self.draw(i, u64::from(at(2)) << 32 | u64::from(at(1)), at(3)),
            WORK if br => return Step::Next(nanos),
            BINNING if !br => return Step::Next(nanos),
            HANG if br => {
                self.cp.threads[i].hangs = true;
                return Step::Wait;
            }
            SPIN if br => {
                self.cp.threads[i].spins = true;
                return Step::Wait;
            }
            _ => {}
        }
        Step::Next(Duration::ZERO)
    }
    fn draw(&mut self, i: usize, va: u64, value: u32) {
        match self.maps.access(va, true, false, Client::Shader) {
            Some(pa) => {
                self.cp.threads[i].cache.insert(pa.0, value);
            }
            None => self.set(regs::UCHE_CLIENT_PF.offset, if i == 0 { 1 } else { 9 }),
        }
    }
    /// Write a thread's cache back.
    pub(crate) fn clean(&mut self, cx: &mut Ctx, i: usize) {
        for (pa, w) in std::mem::take(&mut self.cp.threads[i].cache) {
            cx.write_u32_le(BusAddr(pa), w);
        }
    }

    /// For [`Injection::CpStuck`]: whether it still does anything.
    #[must_use]
    pub fn is_stuck(&self) -> bool {
        self.cp.engine == Engine::Dead || self.active(Injection::CoreStuck)
    }
}
