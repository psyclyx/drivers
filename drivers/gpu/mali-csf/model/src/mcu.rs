//! The firmware: boot, the global interface, group slots.
//!
//! It lives behind address space 0 like the real one, reads the host's
//! requests only when a doorbell leads it there, and answers through the
//! shared memory. How the host is told, by interrupt, follows the
//! `ACK_IRQ_MASK` words.

mod boot;
mod global;
mod group;
mod news;
mod queue;

use crate::{
    Injection, Violation,
    cache::Unit,
    chip::{Chip, Domain},
    stream::{Event, Queue},
};
use core::time::Duration;
use hw::{
    BusAddr, Reg,
    time::{Instant, us},
};
use mali_csf::{
    iface::{CsgEpReq, CsgReq, GLB_ACK, GLB_FATAL_STATUS, GLB_REQ, GlbReq, halt_status},
    regs::{GpuIrq, JobIrq, McuControl, McuStatus},
};
use sim::Ctx;
use std::collections::{BTreeMap, BTreeSet};

/// The global configuration the firmware works with.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Global {
    /// Shader cores in use.
    pub alloc_en: u64,
    /// Idle time before a core is powered off.
    pub poweroff: Option<Duration>,
    /// Idle time before `IDLE_EVENT`, while enabled.
    pub idle: Option<Duration>,
    /// Time without progress before a group is reported.
    pub progress: Option<Duration>,
    /// Time to take resources from a group.
    pub eviction: Option<Duration>,
    /// Pings answered since the last boot.
    pub pings: usize,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum State {
    /// Disabled.
    #[default]
    Off,
    /// Booting, or, without an end, hanging in the boot.
    Booting(Option<Instant>),
    Running,
    Halted,
    Asleep,
    Dead,
}

/// A CSG slot.
#[derive(Default)]
struct Group {
    /// The acknowledged state.
    state: u32,
    space: u8,
    endpoints: CsgEpReq,
    compute: u64,
    tiler: u32,
    buffer: u64,
    queues: Vec<Queue>,
    /// `SUSPEND` finishes then.
    suspending: Option<Instant>,
    /// Shaders that never end are killed then, so that it can finish.
    evict: Option<Instant>,
    idle: bool,
    timed_out: bool,
}

impl Group {
    fn on_slot(&self) -> bool {
        matches!(self.state, CsgReq::STATE_START | CsgReq::STATE_RESUME)
    }
    fn priority(&self) -> u32 {
        self.endpoints.get(CsgEpReq::PRIORITY)
    }
}

/// A group in a suspend buffer.
struct Saved {
    at: Instant,
    queues: Vec<Queue>,
}

/// Input and output block of an interface.
type Blocks = (u32, u32);

#[derive(Default)]
struct Layout {
    global: Blocks,
    groups: Vec<(Blocks, Vec<Blocks>)>,
}

/// News for the host: words to write, then the event bit to toggle.
struct News {
    group: usize,
    /// `None`: an event of the group itself.
    queue: Option<usize>,
    bit: u32,
    words: Vec<(u32, u32)>,
}

#[derive(Default)]
pub(crate) struct Mcu {
    state: State,
    /// Halted in order: the writable sections are good for another start.
    warm: bool,
    pub(crate) boots: usize,
    pub(crate) global: Global,
    layout: Layout,
    groups: Vec<Group>,
    /// Saved groups by the token written to their buffer.
    saved: BTreeMap<u64, Saved>,
    tokens: u64,
    /// Doorbells rung, handled at `answer`.
    bells: BTreeSet<usize>,
    answer: Option<Instant>,
    /// `CFG_ALLOC_EN` is acknowledged then.
    alloc_done: Option<Instant>,
    idle_word: u32,
    idle_since: Option<Instant>,
    idle_told: bool,
    cores_idle: Option<Instant>,
    /// Held for `Injection::EventAtIrqClear`.
    held: Vec<News>,
    since: Option<Instant>,
    /// Jobs run since then.
    working_since: Option<Instant>,
}

/// Address of a register of an interface block.
fn at<T>(block: u32, reg: Reg<T>) -> u32 {
    block + reg.offset as u32
}

fn pattern(token: u64, len: usize) -> Vec<u8> {
    (0..len as u64 / 8)
        .flat_map(|i| (token ^ i << 32).to_le_bytes())
        .collect()
}

impl Mcu {
    // --- Shared memory -------------------------------------------------

    fn read32(chip: &mut Chip, cx: &mut Ctx, va: u32) -> u32 {
        let mut b = [0; 4];
        // A failure has raised its fault. Zero is as good as anything then.
        let _ = chip.read(cx, 0, Unit::Mcu, va.into(), &mut b);
        u32::from_le_bytes(b)
    }

    fn read64(chip: &mut Chip, cx: &mut Ctx, va: u32) -> u64 {
        let lo = Self::read32(chip, cx, va);
        u64::from(lo) | u64::from(Self::read32(chip, cx, va + 4)) << 32
    }

    fn write32(chip: &mut Chip, cx: &mut Ctx, va: u32, v: u32) {
        let _ = chip.write(cx, 0, Unit::Mcu, va.into(), &v.to_le_bytes());
    }

    fn write64(chip: &mut Chip, cx: &mut Ctx, va: u32, v: u64) {
        let _ = chip.write(cx, 0, Unit::Mcu, va.into(), &v.to_le_bytes());
    }

    /// A word the host may be in the middle of changing. The firmware looks
    /// at some without a doorbell, and that is no reason to complain.
    fn glance(chip: &Chip, cx: &mut Ctx, va: u32) -> u32 {
        chip.mmu.look(cx, &chip.cfg, 0, va.into()).map_or(0, |t| {
            let mut b = [0; 4];
            // Denied memory reads as zero here. Checked reads report it.
            let _ = cx.try_read(BusAddr(t.pa), &mut b);
            u32::from_le_bytes(b)
        })
    }

    // --- Outside view --------------------------------------------------

    pub(crate) fn status(&self) -> u32 {
        match self.state {
            State::Off => McuStatus::DISABLED,
            State::Booting(_) | State::Running => McuStatus::ENABLED,
            State::Halted | State::Asleep => McuStatus::HALT,
            State::Dead => McuStatus::FATAL,
        }
    }

    pub(crate) fn state_of(&self, group: usize) -> Option<(u32, u8, u32)> {
        let g = self.groups.get(group).filter(|g| g.on_slot())?;
        Some((g.state, g.space, g.priority()))
    }

    fn enter(&mut self, chip: &mut Chip, now: Instant, state: State) {
        if let Some(since) = self.since.take() {
            chip.mcu_time += now - since;
        }
        self.state = state;
        chip.mcu_runs = matches!(state, State::Booting(_) | State::Running);
        if chip.mcu_runs {
            self.since = Some(now);
        } else {
            chip.shader.go(0, now + chip.cfg.latency.power);
            chip.tiler.go(0, now + chip.cfg.latency.power);
        }
    }

    /// The GPU was reset, or its rails lost power.
    pub(crate) fn reset(&mut self, chip: &mut Chip, now: Instant) {
        let boots = self.boots;
        let fresh = Self {
            warm: self.warm && matches!(self.state, State::Halted | State::Off),
            boots,
            saved: core::mem::take(&mut self.saved),
            tokens: self.tokens,
            ..Self::default()
        };
        self.enter(chip, now, State::Off);
        (chip.shader, chip.tiler) = (Domain::default(), Domain::default());
        chip.as_in_use = 0;
        *self = fresh;
    }

    /// `MCU_CONTROL` was written.
    pub(crate) fn control(&mut self, chip: &mut Chip, now: Instant, old: u32, new: u32) {
        let (old, new) = (McuControl(old), McuControl(new));
        if new.get(McuControl::REQ) == McuControl::DISABLE {
            if self.state != State::Off && !chip.l2.off() {
                chip.note(Violation::McuDisabledBeforeL2Off);
            }
            self.enter(chip, now, State::Off);
            return;
        }
        if self.state == State::Asleep {
            if old.is_set(McuControl::DOORBELL_DISABLE) && !new.is_set(McuControl::DOORBELL_DISABLE)
            {
                if chip.mmu.status(0, now).raw() & 2 != 0 {
                    chip.note(Violation::WakeWhileAsActive);
                }
                self.enter(chip, now, State::Running);
            }
            return;
        }
        // A halted MCU starts again on a write, whatever the old value.
        if !matches!(self.state, State::Off | State::Halted) {
            return;
        }
        let mut end = Some(now + chip.cfg.latency.boot);
        if chip.l2.ready == 0 {
            chip.note(Violation::McuStartWithoutL2);
            end = None;
        } else if !chip.mmu.slots[0].mapped() {
            chip.note(Violation::McuStartWithoutAs0);
            end = None;
        }
        self.enter(chip, now, State::Booting(end));
    }

    /// A doorbell page was written.
    pub(crate) fn doorbell(&mut self, chip: &mut Chip, cx: &mut Ctx, n: usize) {
        let now = cx.now();
        if self.state == State::Asleep {
            chip.gpu.raise(now, GpuIrq::DOORBELL_MIRROR.mask());
            return;
        }
        if self.state != State::Running {
            return;
        }
        if n == 0 {
            let (input, output) = self.layout.global;
            let change = Self::glance(chip, cx, at(input, GLB_REQ))
                ^ Self::glance(chip, cx, at(output, GLB_ACK));
            chip.core_mask_change |= GlbReq(change).is_set(GlbReq::CFG_ALLOC_EN);
        }
        self.bells.insert(n);
        self.answer.get_or_insert(now + chip.cfg.latency.firmware);
    }

    /// `JOB_IRQ_CLEAR` is about to be written.
    pub(crate) fn before_irq_clear(&mut self, chip: &mut Chip, cx: &mut Ctx) {
        for news in core::mem::take(&mut self.held) {
            self.tell(chip, cx, &news);
        }
    }

    // --- Time ----------------------------------------------------------

    pub(crate) fn tick(&mut self, chip: &mut Chip, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        if let State::Booting(Some(end)) = self.state {
            if end > now {
                return Some(end);
            }
            self.boot(chip, cx);
        }
        if self.state != State::Running {
            return None;
        }
        if chip.mmu.held(0) {
            // Every instruction it fetches could be in the region.
            return Some(now + us(5));
        }
        if chip.injections.contains(&Injection::FirmwareFatal) {
            chip.take(Injection::FirmwareFatal);
            self.die(chip, cx);
            return None;
        }
        if self.answer.is_some_and(|t| t <= now) {
            self.answer = None;
            self.answer_doorbells(chip, cx);
        }
        if self.state != State::Running {
            return None;
        }
        if self.alloc_done.is_some_and(|t| t <= now) {
            self.alloc_done = None;
            chip.core_mask_change = false;
            self.acknowledge(chip, cx, GlbReq::CFG_ALLOC_EN.mask());
        }
        self.injected_events(chip, cx);
        if let Some(since) = self.working_since.take() {
            chip.busy += now - since;
        }
        let mut next = [self.answer, self.alloc_done].into_iter().flatten().min();
        for g in 0..self.groups.len() {
            let at = self.run_group(chip, cx, g);
            next = next.into_iter().chain(at).min();
        }
        let idle = self.watch_idle(chip, cx);
        next.into_iter().chain(idle).min()
    }

    fn injected_events(&mut self, chip: &mut Chip, cx: &mut Ctx) {
        let mut mine = Vec::new();
        chip.injections.retain(|i| {
            let event = match *i {
                Injection::QueueFault { group, queue, kind } => {
                    (group, queue, Event::Fault(kind, 0))
                }
                Injection::QueueFatal { group, queue, kind } => {
                    (group, queue, Event::Fatal(kind, 0))
                }
                _ => return true,
            };
            mine.push(event);
            false
        });
        for (g, q, event) in mine {
            let (g, q) = (usize::from(g), usize::from(q));
            if matches!(event, Event::Fatal(..))
                && let Some(queue) = self.groups.get_mut(g).and_then(|g| g.queues.get_mut(q))
            {
                queue.dead = true;
            }
            self.queue_event(chip, cx, g, q, event);
        }
    }

    fn die(&mut self, chip: &mut Chip, cx: &mut Ctx) {
        let now = cx.now();
        let output = self.layout.global.1;
        Self::write32(
            chip,
            cx,
            at(output, GLB_FATAL_STATUS),
            halt_status::ON_PANIC,
        );
        let ack = Self::glance(chip, cx, at(output, GLB_ACK)) ^ GlbReq::FATAL.mask();
        Self::write32(chip, cx, at(output, GLB_ACK), ack);
        self.enter(chip, now, State::Dead);
        chip.job.raise(now, JobIrq::GLOBAL_IF.mask());
        chip.gpu.raise(now, GpuIrq::MCU_STATUS_CHANGED.mask());
    }
}
