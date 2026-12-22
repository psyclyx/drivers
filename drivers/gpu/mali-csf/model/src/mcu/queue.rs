//! Queues: requests, ring offsets, running.

use super::{Mcu, at};
use crate::{
    Violation,
    chip::Chip,
    stream::{Endpoints, Event, Queue},
};
use hw::time::Instant;
use mali_csf::{
    iface::{
        CS_ACK, CS_ACK_IRQ_MASK, CS_ACTIVE, CS_BASE, CS_CONFIG, CS_EXTRACT, CS_EXTRACT_INIT,
        CS_INSERT, CS_REQ, CS_SIZE, CS_TILER_HEAP_END, CS_TILER_HEAP_START, CS_USER_INPUT,
        CS_USER_OUTPUT, CSG_STATUS_STATE, CsConfig, CsReq, CsgEpReq, CsgReq,
    },
    regs::exception,
};
use sim::Ctx;

impl Mcu {
    pub(super) fn queue_requests(
        &mut self,
        chip: &mut Chip,
        cx: &mut Ctx,
        g: usize,
        q: usize,
        fresh: bool,
    ) {
        let now = cx.now();
        let (input, output) = self.layout.groups[g].1[q];
        let req = CsReq(Self::read32(chip, cx, at(input, CS_REQ)));
        let ack = CsReq(Self::glance(chip, cx, at(output, CS_ACK)));
        let running = self.groups[g].queues[q].running;
        match req.get(CsReq::STATE) {
            CsReq::STATE_START if !running || fresh => self.start_queue(chip, cx, g, q),
            CsReq::STATE_STOP if running => self.groups[g].queues[q].running = false,
            _ => {}
        }
        let levels = CsReq::IDLE_SYNC_WAIT.mask()
            | CsReq::IDLE_PROTM_PEND.mask()
            | CsReq::IDLE_EMPTY.mask()
            | CsReq::IDLE_RESOURCE_REQ.mask()
            | CsReq::IDLE_SHARED_SB_DEC.mask();
        let queue = &mut self.groups[g].queues[q];
        queue.idle_when = req.raw() & levels;
        let told = (req.raw() ^ ack.raw()) & CsReq::TILER_OOM.mask() == 0;
        if queue.waits_for_heap() && told && !fresh {
            let start = Self::read64(chip, cx, at(input, CS_TILER_HEAP_START));
            let end = Self::read64(chip, cx, at(input, CS_TILER_HEAP_END));
            let new = self.groups[g].queues[q].heap_answer(now, start);
            if !new || (start == 0) != (end == 0) {
                chip.note(Violation::StaleHeapChunk {
                    group: g as u8,
                    queue: q as u8,
                });
            }
        }
        if self.groups[g].queues[q].running && !fresh {
            self.take_insert(chip, cx, g, q);
        }
        let mask = levels | CsReq::STATE.mask() | CsReq::EXTRACT_EVENT.mask();
        // Starting it may have raised an event.
        let ack = CsReq(Self::glance(chip, cx, at(output, CS_ACK)));
        let new = ack.raw() & !mask | req.raw() & mask;
        if new != ack.raw() {
            Self::write32(chip, cx, at(output, CS_ACK), new);
            let wanted = Self::glance(chip, cx, at(input, CS_ACK_IRQ_MASK));
            if (new ^ ack.raw()) & wanted != 0 {
                self.queue_irq(chip, cx, g, q);
            }
        }
        if fresh && self.groups[g].queues[q].waits_for_heap() {
            // Told again on every resume.
            self.queue_event(chip, cx, g, q, Event::TilerOom);
        }
        self.groups[g].queues[q].kick(now);
    }

    fn start_queue(&mut self, chip: &mut Chip, cx: &mut Ctx, g: usize, q: usize) {
        let block = self.layout.groups[g].1[q].0;
        let config = CsConfig(Self::read32(chip, cx, at(block, CS_CONFIG)));
        let base = Self::read64(chip, cx, at(block, CS_BASE));
        let size = u64::from(Self::read32(chip, cx, at(block, CS_SIZE)));
        let user = [CS_USER_INPUT, CS_USER_OUTPUT].map(|r| Self::read64(chip, cx, at(block, r)));
        let (group, queue) = (g as u8, q as u8);
        let pages_good = user.iter().all(|va| {
            let page = chip.mmu.look(cx, &chip.cfg, 0, *va);
            va % 0x1000 == 0 && page.is_some_and(|t| !t.cached)
        });
        let output_good = chip
            .mmu
            .look(cx, &chip.cfg, 0, user[1])
            .is_some_and(|t| t.writable);
        if !pages_good
            || !output_good
            || !size.is_power_of_two()
            || size < 0x1000
            || !base.is_multiple_of(0x1000)
        {
            chip.note(Violation::QueueConfig { group, queue });
            self.queue_event(
                chip,
                cx,
                g,
                q,
                Event::Fatal(exception::CS_CONFIG_FAULT, base),
            );
            return;
        }
        let [input, output] = user.map(|va| va as u32);
        let init = Self::read64(chip, cx, at(input, CS_EXTRACT_INIT));
        let last = Self::read64(chip, cx, at(output, CS_EXTRACT));
        if init != last {
            chip.note(Violation::ExtractInit { group, queue });
        }
        let s = &mut self.groups[g].queues[q];
        // A saved queue continues in the middle of its instruction only if
        // it is put back exactly there.
        if s.extract != init {
            *s = Queue::new(chip.cfg.work_registers);
            s.extract = init;
            s.insert = init;
        }
        s.running = !s.dead;
        (s.base, s.size, s.input, s.output) = (base, size, input, output);
        s.doorbell = config.get(CsConfig::USER_DOORBELL) as u8;
        s.published = None;
        self.take_insert(chip, cx, g, q);
    }

    pub(super) fn take_insert(&mut self, chip: &mut Chip, cx: &mut Ctx, g: usize, q: usize) {
        let s = &self.groups[g].queues[q];
        let new = Self::read64(chip, cx, at(s.input, CS_INSERT));
        let extract = s.extract;
        let good = new >= s.insert && new - extract <= s.size && new.is_multiple_of(8);
        if good {
            self.groups[g].queues[q].insert = new;
            if new != extract {
                // However soon it is done, idleness starts anew.
                self.groups[g].idle = false;
                (self.idle_since, self.idle_told) = (None, false);
            }
        } else {
            chip.note(Violation::Insert {
                group: g as u8,
                queue: q as u8,
            });
        }
    }

    /// `EXTRACT` for whoever looks. `last`: the group is about to leave.
    pub(super) fn publish_extracts(&mut self, chip: &mut Chip, cx: &mut Ctx, g: usize, last: bool) {
        let now = cx.now();
        let always = last || chip.cfg.latency.extract.is_none();
        for s in self.groups[g].queues.iter_mut().filter(|s| s.running) {
            let asked = s.publish.is_some_and(|at| at <= now);
            if asked {
                s.publish = None;
            }
            if (always || asked) && s.published != Some(s.extract) {
                s.published = Some(s.extract);
                Self::write64(chip, cx, at(s.output, CS_EXTRACT), s.extract);
            }
            let active = u32::from(s.extract != s.insert);
            Self::write32(chip, cx, at(s.output, CS_ACTIVE), active);
        }
    }

    pub(super) fn run_group(&mut self, chip: &mut Chip, cx: &mut Ctx, g: usize) -> Option<Instant> {
        let now = cx.now();
        if !self.groups[g].on_slot() {
            return None;
        }
        if self.groups[g].evict.is_some_and(|at| at <= now) {
            self.evict(chip, cx, g);
        }
        if let Some(at) = self.groups[g].suspending {
            if at <= now {
                self.save(chip, cx, g);
                return None;
            }
            return Some(at);
        }
        let group = &self.groups[g];
        let allowed = self.global.alloc_en & group.compute;
        let endpoints = Endpoints {
            compute: group.endpoints.get(CsgEpReq::COMPUTE_EP) != 0 && allowed != 0,
            tiler: group.endpoints.get(CsgEpReq::TILER_EP) != 0 && group.tiler != 0,
            cores: if self.global.poweroff.is_some() {
                self.global.alloc_en
            } else {
                0
            },
        };
        let space = group.space;
        for q in 0..self.groups[g].queues.len() {
            let queue = &mut self.groups[g].queues[q];
            if queue.at.is_none_or(|at| at > now) {
                continue;
            }
            let events = queue.run(chip, cx, space, endpoints);
            if !events.is_empty() {
                // A fault handler finds its job by the ring position.
                self.publish_extracts(chip, cx, g, false);
            }
            for event in events {
                self.queue_event(chip, cx, g, q, event);
            }
        }
        self.publish_extracts(chip, cx, g, false);
        self.watch_group(chip, cx, g);
        let group = &self.groups[g];
        let turn = group
            .queues
            .iter()
            .flat_map(|q| [q.at, q.publish])
            .flatten()
            .min();
        let ends = [self.progress_end(g), group.evict];
        turn.into_iter().chain(ends.into_iter().flatten()).min()
    }

    /// When the group will have made no progress for too long. A stream
    /// that only loops counts as progress: jobs are what is watched.
    fn progress_end(&self, g: usize) -> Option<Instant> {
        let (group, timer) = (&self.groups[g], self.global.progress?);
        let busy = group.queues.iter().filter(|q| q.busy());
        let last = busy.map(|q| q.progress).max()?;
        (!group.timed_out).then_some(last + timer)
    }

    fn watch_group(&mut self, chip: &mut Chip, cx: &mut Ctx, g: usize) {
        if self.progress_end(g).is_some_and(|end| end <= cx.now()) {
            self.groups[g].timed_out = true;
            self.group_event(chip, cx, g, CsgReq::PROGRESS_TIMER_EVENT.mask());
        }
        let idle = self.groups[g].queues.iter().all(Queue::idle);
        let was = core::mem::replace(&mut self.groups[g].idle, idle);
        if idle != was {
            let output = self.layout.groups[g].0.1;
            Self::write32(chip, cx, at(output, CSG_STATUS_STATE), idle.into());
        }
        if idle && !was {
            self.group_event(chip, cx, g, CsgReq::IDLE.mask());
        }
    }
}
