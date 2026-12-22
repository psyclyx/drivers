//! The global interface: doorbells, requests, timers, idleness.

use super::{Group, Mcu, State, at};
use crate::{Injection, Timer, Violation, chip::Chip, stream::Queue};
use core::time::Duration;
use hw::time::{Instant, ms, us};
use mali_csf::{
    iface::{
        GLB_ACK, GLB_ACK_IRQ_MASK, GLB_ALLOC_EN, GLB_DB_ACK, GLB_DB_REQ, GLB_EVICTION_TIMER,
        GLB_EVICTION_TIMER_CONFIG, GLB_IDLE_TIMER, GLB_IDLE_TIMER_CONFIG, GLB_PROGRESS_TIMER,
        GLB_PWROFF_TIMER, GLB_PWROFF_TIMER_CONFIG, GLB_REQ, GlbReq, GlbTimer, GlbTimerConfig,
    },
    regs::{GpuIrq, JobIrq, MCU_CONTROL, McuControl},
};
use sim::Ctx;

impl Mcu {
    pub(super) fn answer_doorbells(&mut self, chip: &mut Chip, cx: &mut Ctx) {
        let now = cx.now();
        let bells = core::mem::take(&mut self.bells);
        if bells.contains(&0) {
            self.global_requests(chip, cx);
        }
        for g in 0..self.groups.len() {
            for q in 0..self.groups[g].queues.len() {
                let queue = &mut self.groups[g].queues[q];
                if queue.running && queue.doorbell != 0 && bells.contains(&queue.doorbell.into()) {
                    // Another ring puts it off: the least helpful firmware.
                    queue.publish = chip.cfg.latency.extract.map(|d| now + d);
                    self.take_insert(chip, cx, g, q);
                }
                // Any doorbell makes it look at sync objects again.
                self.groups[g].queues[q].kick(now);
            }
        }
    }

    /// Copy the request's bits in `mask` to `GLB_ACK`, unless told not to.
    pub(super) fn acknowledge(&mut self, chip: &mut Chip, cx: &mut Ctx, mask: u32) {
        let (input, output) = self.layout.global;
        let mut mask = mask;
        for i in &chip.injections {
            if let Injection::IgnoreGlobal(bits) = i {
                mask &= !bits;
            }
        }
        let req = Self::glance(chip, cx, at(input, GLB_REQ));
        let ack = Self::glance(chip, cx, at(output, GLB_ACK));
        let new = ack & !mask | req & mask;
        if new == ack {
            return;
        }
        Self::write32(chip, cx, at(output, GLB_ACK), new);
        let wanted = Self::glance(chip, cx, at(input, GLB_ACK_IRQ_MASK));
        if (new ^ ack) & wanted != 0 {
            chip.job.raise(cx.now(), JobIrq::GLOBAL_IF.mask());
        }
    }

    /// The time a timer register pair stands for.
    fn timer(
        chip: &mut Chip,
        cx: &mut Ctx,
        which: Timer,
        value: u32,
        config: u32,
    ) -> Option<Duration> {
        let timer = GlbTimer(value);
        let ticks = u64::from(timer.get(GlbTimer::TIMEOUT));
        if ticks == 0 {
            return None;
        }
        let config = GlbTimerConfig(Self::read32(chip, cx, config));
        let unit = if config.is_set(GlbTimerConfig::NO_MODIFIER) {
            1
        } else {
            1024
        };
        let hz = if timer.is_set(GlbTimer::TIMER_SOURCE) {
            chip.cfg.gpu_hz
        } else {
            chip.cfg.timestamp_hz
        };
        Some(Self::plausible(chip, which, ticks * unit, hz))
    }

    fn plausible(chip: &mut Chip, which: Timer, ticks: u64, hz: u64) -> Duration {
        let ns = u128::from(ticks) * 1_000_000_000 / u128::from(hz);
        let time = Duration::from_nanos(u64::try_from(ns).unwrap_or(u64::MAX));
        // Wide, but narrower than the factor of 1024 between the units.
        let range = match which {
            Timer::Poweroff => us(10)..=ms(500),
            Timer::Idle => us(50)..=ms(500),
            // kbase allows 200 ms at the least. Tests are in a hurry.
            Timer::Eviction => ms(5)..=ms(60_000),
            Timer::Progress => ms(50)..=ms(60_000),
        };
        if !range.contains(&time) {
            chip.note(Violation::TimerUnit(which));
        }
        time
    }

    fn global_requests(&mut self, chip: &mut Chip, cx: &mut Ctx) {
        let now = cx.now();
        let (input, output) = self.layout.global;
        let req = Self::read32(chip, cx, at(input, GLB_REQ));
        let ack = Self::glance(chip, cx, at(output, GLB_ACK));
        let change = GlbReq(req ^ ack);
        let mut done = 0;

        // Groups first, so that a halt in the same breath finds them gone.
        let db = Self::read32(chip, cx, at(input, GLB_DB_REQ));
        let seen = Self::glance(chip, cx, at(output, GLB_DB_ACK));
        for g in (0..self.groups.len()).filter(|g| (db ^ seen) >> g & 1 == 1) {
            self.group_requests(chip, cx, g);
        }
        Self::write32(chip, cx, at(output, GLB_DB_ACK), db);

        if change.is_set(GlbReq::CFG_PROGRESS_TIMER) {
            let v = Self::read32(chip, cx, at(input, GLB_PROGRESS_TIMER));
            let hz = chip.cfg.gpu_hz;
            self.global.progress =
                (v != 0).then(|| Self::plausible(chip, Timer::Progress, u64::from(v) * 1024, hz));
            done |= GlbReq::CFG_PROGRESS_TIMER.mask();
        }
        if change.is_set(GlbReq::CFG_PWROFF_TIMER) {
            let v = Self::read32(chip, cx, at(input, GLB_PWROFF_TIMER));
            let config = at(input, GLB_PWROFF_TIMER_CONFIG);
            self.global.poweroff = Self::timer(chip, cx, Timer::Poweroff, v, config);
            if self.global.poweroff.is_none() {
                chip.note(Violation::ZeroPoweroffTimer);
            }
            done |= GlbReq::CFG_PWROFF_TIMER.mask();
        }
        if change.is_set(GlbReq::CFG_EVICTION_TIMER) {
            let v = Self::read32(chip, cx, at(input, GLB_EVICTION_TIMER));
            let config = at(input, GLB_EVICTION_TIMER_CONFIG);
            self.global.eviction = Self::timer(chip, cx, Timer::Eviction, v, config);
            done |= GlbReq::CFG_EVICTION_TIMER.mask();
        }
        self.idle_requests(chip, cx, GlbReq(req), change);
        if change.is_set(GlbReq::CFG_ALLOC_EN) && self.alloc_done.is_none() {
            self.global.alloc_en =
                Self::read64(chip, cx, at(input, GLB_ALLOC_EN)) & chip.cfg.shader_present;
            if chip.shader.goal() != 0 {
                chip.shader
                    .go(self.global.alloc_en, now + chip.cfg.latency.power);
            }
            self.alloc_done = Some(now + chip.cfg.latency.power);
        }
        if change.is_set(GlbReq::PING) {
            self.global.pings += 1;
            done |= GlbReq::PING.mask();
        }
        done |= GlbReq::IDLE_ENABLE.mask()
            | GlbReq::COUNTER_ENABLE.mask()
            | GlbReq::FIRMWARE_CONFIG_UPDATE.mask()
            | GlbReq::PRFCNT_ENABLE.mask()
            | GlbReq::PRFCNT_SAMPLE.mask()
            | GlbReq::ITER_TRACE_ENABLE.mask()
            | GlbReq::SLEEP.mask();
        self.acknowledge(chip, cx, done);

        if GlbReq(req).is_set(GlbReq::HALT) && !chip.has(Injection::HangHalt) {
            self.halt(chip, cx);
        } else if change.is_set(GlbReq::SLEEP) && GlbReq(req).is_set(GlbReq::SLEEP) {
            let offset = MCU_CONTROL.offset;
            let control = McuControl(chip.stored(offset)).with(McuControl::DOORBELL_DISABLE, 1);
            chip.store(offset, control.raw());
            self.enter(chip, now, State::Asleep);
            chip.gpu.raise(now, GpuIrq::MCU_STATUS_CHANGED.mask());
        }
    }

    fn idle_requests(&mut self, chip: &mut Chip, cx: &mut Ctx, req: GlbReq, change: GlbReq) {
        let input = self.layout.global.0;
        let word = Self::read32(chip, cx, at(input, GLB_IDLE_TIMER));
        if !req.is_set(GlbReq::IDLE_ENABLE) {
            self.global.idle = None;
        } else if change.is_set(GlbReq::IDLE_ENABLE) {
            self.idle_word = word;
            let config = at(input, GLB_IDLE_TIMER_CONFIG);
            self.global.idle = Self::timer(chip, cx, Timer::Idle, word, config);
            self.idle_since = None;
            self.idle_told = false;
        } else if word != self.idle_word {
            chip.note(Violation::IdleTimerWhileEnabled);
        }
    }

    pub(super) fn halt(&mut self, chip: &mut Chip, cx: &mut Ctx) {
        let on_slot: u32 = (0..self.groups.len())
            .filter(|g| self.groups[*g].on_slot())
            .map(|g| 1 << g)
            .sum();
        if on_slot != 0 {
            chip.note(Violation::HaltWithGroups(on_slot));
        }
        self.warm = true;
        self.groups.iter_mut().for_each(|g| *g = Group::default());
        chip.as_in_use = 0;
        self.enter(chip, cx.now(), State::Halted);
        chip.gpu.raise(cx.now(), GpuIrq::MCU_STATUS_CHANGED.mask());
    }

    pub(super) fn raise_global(&mut self, chip: &mut Chip, cx: &mut Ctx, bit: u32) {
        let (input, output) = self.layout.global;
        let req = Self::glance(chip, cx, at(input, GLB_REQ));
        let ack = Self::glance(chip, cx, at(output, GLB_ACK));
        if (req ^ ack) & bit != 0 {
            return;
        }
        Self::write32(chip, cx, at(output, GLB_ACK), ack ^ bit);
        if Self::glance(chip, cx, at(input, GLB_ACK_IRQ_MASK)) & bit != 0 {
            chip.job.raise(cx.now(), JobIrq::GLOBAL_IF.mask());
        }
    }

    /// Idle notification and shader power.
    pub(super) fn watch_idle(&mut self, chip: &mut Chip, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        let on_slot = self.groups.iter().any(Group::on_slot);
        let idle = self.groups.iter().all(|g| !g.on_slot() || g.idle);
        let mut next = None;
        if !idle || !on_slot {
            self.idle_since = None;
            self.idle_told = false;
        } else if let Some(timer) = self.global.idle
            && !self.idle_told
        {
            let at = *self.idle_since.get_or_insert(now) + timer;
            if at <= now {
                self.idle_told = true;
                self.raise_global(chip, cx, GlbReq::IDLE_EVENT.mask());
            } else {
                next = Some(at);
            }
        }
        let working = self
            .groups
            .iter()
            .any(|g| g.on_slot() && g.queues.iter().any(Queue::busy));
        self.working_since = working.then_some(now);
        if working || chip.shader.goal() == 0 {
            self.cores_idle = None;
        } else if let Some(timer) = self.global.poweroff {
            let at = *self.cores_idle.get_or_insert(now) + timer;
            if at <= now {
                chip.shader.go(0, now + chip.cfg.latency.power);
                chip.tiler.go(0, now + chip.cfg.latency.power);
                self.cores_idle = None;
                next = next.into_iter().chain([now + us(1)]).min();
            } else {
                next = next.into_iter().chain([at]).min();
            }
        }
        next
    }
}
