//! The command processor changes rings when the host says so.
//!
//! Known are the registers, the head of a record, what the packets say and
//! where the vendor lets a ring be left. The rest is a choice: how long it
//! takes, that a ring is left at the first place where both threads can
//! stop, and that the microcode keeps what the packets said with the record.
use crate::cp::{Engine, Thread};
use crate::{Event, Injection, Model, Violation, g};
use adreno_gen8::regs::{self, RbbmInt0, number};
use hw::BusAddr;
use hw::time::us;
use sim::Ctx;

/// Where in a record the model notes that it holds something.
const TOKEN: u64 = 0x1000;

/// What the microcode knows of the ring it is in.
#[derive(Debug, Clone, Default)]
pub(crate) struct Habits {
    /// Where to save it.
    pub(crate) record: Option<u64>,
    /// What to run after a change: address and words.
    pub(crate) amble: Option<(u64, u32)>,
}

/// A ring that was put aside.
#[derive(Debug, Clone)]
pub(crate) struct Aside {
    token: u32,
    threads: [Thread; 2],
    habits: Habits,
    ttbr0: u64,
    tag: u32,
}

/// The registers of a change. The fence stands in front of them.
pub(crate) const fn is_switch(n: u32) -> bool {
    n >= 0x8c0 && n <= 0x8f2
}

impl Model {
    /// How often the rings were changed.
    #[must_use]
    pub fn changes(&self) -> u32 {
        self.cp.changes
    }
    /// The host has asked for a change that is not done.
    pub(crate) fn switch_wanted(&self) -> bool {
        self.get(regs::CP_CONTEXT_SWITCH_CNTL.offset) & 1 != 0
    }
    /// A write that the fence let through.
    pub(crate) fn switch_write(&mut self, n: u32, value: u32) {
        let first = number(regs::CP_CONTEXT_SWITCH_PNSR_ADDR_LO);
        let state = self.get(g(regs::GMUCX_RPMH_POWER_STATE));
        if self.gmu.up && n != first && n >= first | 1 && state != regs::IDLE_ACTIVE {
            self.complain(Violation::SwitchWhileWaking);
        }
        if self.switch_wanted() {
            self.complain(Violation::SwitchWhileChanging);
        }
        self.regs.insert((0, n), value);
        if n == number(regs::CP_CONTEXT_SWITCH_CNTL) && value & 1 << 8 != 0 {
            self.gmem_saved();
        }
    }
    /// On-chip memory is saved with the rest only if this is set.
    pub(crate) fn gmem_saved(&mut self) {
        if self.peek(1, number(regs::RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE)) != 1 {
            self.complain(Violation::CoreSetup("on-chip memory of what is put aside"));
        }
    }
    /// Can the ring be left here?
    fn may_leave(&self, now: hw::time::Instant) -> bool {
        let [br, bv] = &self.cp.threads;
        let dry = br.read == self.cp.write && bv.read == self.cp.write;
        let level = self.get(regs::CP_CONTEXT_SWITCH_CNTL.offset) >> 6 & 3;
        // The user's memory is not saved in the middle of what the kernel
        // does, nor of a draw.
        let inside = level > 0 && br.free <= now && br.between_bins();
        dry || br.offers && bv.offers || inside
    }
    /// If a change is wanted and this is the place for it, begin.
    pub(crate) fn switch_begins(&mut self, cx: &mut Ctx) {
        let now = cx.now();
        if self.cp.changing
            || !self.switch_wanted()
            || !self.gx
            || self.maps.stalled
            || self.cp.engine != Engine::Running
            || self.active(Injection::ChangeStuck)
            || !self.may_leave(now)
        {
            return;
        }
        self.cp.changing = true;
        self.later(now, us(3), Event::Changed);
    }
    fn record_at(&mut self, va: u64) -> Option<BusAddr> {
        let pa = self.maps.kernel(self.maps.ttbr0, va);
        if pa.is_none() {
            self.complain(Violation::KernelAccessRefused(va));
            self.cp.engine = Engine::Dead;
        }
        pa
    }
    /// Save one ring, load the other.
    pub(crate) fn switch_ends(&mut self, cx: &mut Ctx) {
        self.cp.changing = false;
        let all = self.get(regs::CP_CONTEXT_SWITCH_CNTL.offset) & 1 << 8 != 0;
        if !all && self.cp.threads[0].between_bins() {
            self.complain(Violation::Record("without on-chip memory"));
        }
        self.traffic = true;
        self.clean(cx, 0);
        self.clean(cx, 1);
        // Out with the one.
        let Some(va) = self.cp.habits.record else {
            self.complain(Violation::Record("nobody said where"));
            self.cp.engine = Engine::Dead;
            return;
        };
        let Some(pa) = self.record_at(va) else {
            return;
        };
        self.cp.changes += 1;
        let token = self.cp.changes;
        cx.write_u32_le(pa.offset(20), self.cp.threads[0].read);
        cx.write_u32_le(pa.offset(24), self.cp.write);
        cx.write_u32_le(pa.offset(TOKEN), token);
        let aside = Aside {
            token,
            threads: self.cp.threads.clone(),
            habits: self.cp.habits.clone(),
            ttbr0: self.maps.ttbr0,
            tag: self.maps.tag,
        };
        self.cp.aside.insert(va, aside);
        // In with the other.
        let va = self.wide(regs::CP_CONTEXT_SWITCH_PNSR_ADDR_LO.offset);
        let Some(pa) = self.record_at(va) else {
            return;
        };
        let word = |cx: &Ctx, at: u64| cx.read_u32_le(pa.offset(at));
        let wide = |cx: &Ctx, at: u64| u64::from(word(cx, at + 4)) << 32 | u64::from(word(cx, at));
        let read = [wide(cx, 32), wide(cx, 56)];
        let (rbase, write, token) = (wide(cx, 40), word(cx, 24), word(cx, TOKEN));
        if word(cx, 0) != 0xae39_9d6e || word(cx, 16) != 0x20c || rbase == 0 || read.contains(&0) {
            self.complain(Violation::Record("its head"));
        }
        if write >= adreno_gen8::RING_WORDS {
            self.complain(Violation::WptrOutOfRange(write));
        }
        let info = self.wide(regs::CP_CONTEXT_SWITCH_SMMU_INFO_LO.offset);
        let Some(info) = self.record_at(info) else {
            return;
        };
        if cx.read_u32_le(info) != 0x2413_50d5 {
            self.complain(Violation::Record("the table's head"));
        }
        let ttbr0 = u64::from(cx.read_u32_le(info.offset(12))) << 32
            | u64::from(cx.read_u32_le(info.offset(8)));
        let tag = cx.read_u32_le(info.offset(20));
        let back = self.cp.aside.remove(&va).filter(|a| a.token == token);
        if let Some(a) = back {
            if (a.ttbr0, a.tag) != (ttbr0, tag) {
                self.complain(Violation::Record("another table than before"));
            }
            self.cp.threads = a.threads;
            self.cp.habits = a.habits;
        } else {
            if token != 0 || word(cx, 20) != 0 {
                self.complain(Violation::Record("of an earlier life"));
            }
            self.cp.restart(0);
            self.cp.habits = Habits::default();
        }
        self.cp.write = write;
        for (reg, value) in [
            (regs::CP_RB_BASE_LO_GC.offset, rbase),
            (regs::CP_RB_RPTR_ADDR_LO_BR.offset, read[0]),
            (regs::CP_RB_RPTR_ADDR_LO_BV.offset, read[1]),
        ] {
            self.set(reg, value as u32);
            self.set(reg + 4, (value >> 32) as u32);
        }
        if !self.aperture {
            self.complain(Violation::ApertureClosed);
        }
        (self.maps.ttbr0, self.maps.tag) = (ttbr0, tag);
        self.amble_runs(cx, token != 0);
        self.cp.wake(cx.now());
        let done = self.get(regs::CP_CONTEXT_SWITCH_CNTL.offset) & !1;
        self.set(regs::CP_CONTEXT_SWITCH_CNTL.offset, done);
        self.raise(RbbmInt0::CP_SW.mask());
    }
    /// The packets that hide one space's counters from the other.
    fn amble_runs(&mut self, cx: &mut Ctx, was_there: bool) {
        let Some((va, dwords)) = self.cp.habits.amble else {
            // A ring says so with its first submission.
            if was_there {
                self.complain(Violation::CountersKept);
            }
            return;
        };
        let clear = number(regs::RBBM_PERFCTR_SRAM_INIT_CMD);
        let mut clears = false;
        for i in 0..u64::from(dwords) {
            let Some(pa) = self.record_at(va + i * 4) else {
                return;
            };
            clears |= cx.read_u32_le(pa) == adreno_gen8::pm4::type4(clear, 1);
        }
        if !clears {
            self.complain(Violation::CountersKept);
        }
    }
}
