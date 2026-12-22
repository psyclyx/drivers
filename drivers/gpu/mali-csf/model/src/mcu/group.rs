//! Group slots: state changes, the suspend buffer, status.

use super::{Group, Mcu, Saved, at, pattern};
use crate::{Injection, Violation, cache::Unit, chip::Chip, stream::Queue};
use mali_csf::{
    iface::{
        CS_ACK, CS_STATUS_BLOCKED_REASON, CS_STATUS_CMD_PTR, CS_STATUS_SCOREBOARDS, CS_STATUS_WAIT,
        CS_STATUS_WAIT_SYNC_POINTER, CS_STATUS_WAIT_SYNC_VALUE, CS_STATUS_WAIT_SYNC_VALUE_HI,
        CSG_ACK, CSG_ACK_IRQ_MASK, CSG_ALLOW_COMPUTE, CSG_ALLOW_OTHER, CSG_CONFIG, CSG_DB_ACK,
        CSG_DB_REQ, CSG_EP_REQ, CSG_REQ, CSG_STATUS_EP_CURRENT, CSG_STATUS_STATE, CSG_SUSPEND_BUF,
        CsReq, CsStatusBlockedReason, CsStatusWait, CsgEpReq, CsgReq, CsgStatusEpCurrent,
    },
    regs::exception,
};
use sim::Ctx;

impl Mcu {
    fn ignored(chip: &Chip, g: usize) -> u32 {
        chip.injections.iter().fold(0, |bits, i| match i {
            Injection::IgnoreGroup { group, bits: b } if usize::from(*group) == g => bits | b,
            _ => bits,
        })
    }

    /// Change `CSG_ACK` under `mask` and interrupt if the host wants to.
    fn group_ack(&self, chip: &mut Chip, cx: &mut Ctx, g: usize, mask: u32, v: u32) {
        let mask = mask & !Self::ignored(chip, g);
        let (input, output) = self.layout.groups[g].0;
        let ack = Self::glance(chip, cx, at(output, CSG_ACK));
        let new = ack & !mask | v & mask;
        if new == ack {
            return;
        }
        Self::write32(chip, cx, at(output, CSG_ACK), new);
        if (new ^ ack) & Self::glance(chip, cx, at(input, CSG_ACK_IRQ_MASK)) != 0 {
            chip.job.raise(cx.now(), 1 << g);
        }
    }

    /// `CSG_ACK.STATE`, and with a group off its slot, every `CS_ACK.STATE`.
    pub(super) fn write_state(&self, chip: &mut Chip, cx: &mut Ctx, g: usize, state: u32) {
        if matches!(state, CsgReq::STATE_TERMINATE | CsgReq::STATE_SUSPEND) {
            for (_, output) in &self.layout.groups[g].1 {
                let ack = CsReq(Self::glance(chip, cx, at(*output, CS_ACK)));
                let stopped = ack.with(CsReq::STATE, CsReq::STATE_STOP);
                Self::write32(chip, cx, at(*output, CS_ACK), stopped.raw());
            }
        }
        self.group_ack(chip, cx, g, CsgReq::STATE.mask(), state);
    }

    pub(super) fn group_requests(&mut self, chip: &mut Chip, cx: &mut Ctx, g: usize) {
        let (input, output) = self.layout.groups[g].0;
        let req = Self::read32(chip, cx, at(input, CSG_REQ));
        let ack = Self::glance(chip, cx, at(output, CSG_ACK));
        let ignored = Self::ignored(chip, g);
        let change = CsgReq((req ^ ack) & !ignored);
        let mut fresh = false;
        if change.is_set(CsgReq::STATE) {
            fresh = self.change_state(chip, cx, g, CsgReq(req).get(CsgReq::STATE));
        }
        let on_slot = self.groups[g].on_slot() && self.groups[g].suspending.is_none();
        if change.is_set(CsgReq::EP_CFG) {
            self.read_endpoints(chip, cx, g);
        }
        let db = Self::read32(chip, cx, at(input, CSG_DB_REQ));
        let seen = Self::glance(chip, cx, at(output, CSG_DB_ACK));
        if on_slot {
            for q in 0..self.layout.groups[g].1.len() {
                if (db ^ seen) >> q & 1 == 1 {
                    self.queue_requests(chip, cx, g, q, fresh);
                }
            }
        }
        Self::write32(chip, cx, at(output, CSG_DB_ACK), db);
        if change.is_set(CsgReq::STATUS_UPDATE) {
            self.write_status(chip, cx, g);
        }
        let done = CsgReq::EP_CFG.mask() | CsgReq::STATUS_UPDATE.mask();
        self.group_ack(chip, cx, g, done, req);
    }

    /// Returns whether the group has just come to its slot.
    fn change_state(&mut self, chip: &mut Chip, cx: &mut Ctx, g: usize, to: u32) -> bool {
        let group = &mut self.groups[g];
        let (from, on_slot) = (group.state, group.on_slot());
        let coming = matches!(to, CsgReq::STATE_START | CsgReq::STATE_RESUME);
        let legal = if coming {
            !on_slot
        } else {
            on_slot || to == CsgReq::STATE_TERMINATE
        };
        if !legal {
            let group = g as u8;
            chip.note(Violation::GroupState { group, from, to });
            return false;
        }
        if to == CsgReq::STATE_SUSPEND {
            // A shader that never ends cannot be saved. What holds up the
            // suspend is killed after the eviction time.
            let now = cx.now();
            if group.queues.iter().any(Queue::hung) {
                let time = self.global.eviction;
                group.evict = group.evict.or(time.map(|t| now + t));
            } else {
                let at = now + chip.cfg.latency.suspend;
                group.suspending.get_or_insert(at);
            }
            return false;
        }
        if coming {
            self.bring_up(chip, cx, g, to);
        } else {
            self.publish_extracts(chip, cx, g, true);
            self.groups[g] = Group::default();
        }
        self.write_state(chip, cx, g, to);
        self.count_spaces(chip);
        coming
    }

    fn count_spaces(&self, chip: &mut Chip) {
        let on_slot = self.groups.iter().filter(|g| g.on_slot());
        chip.as_in_use = on_slot.fold(0, |bits, g| bits | 1 << g.space);
    }

    fn read_endpoints(&mut self, chip: &mut Chip, cx: &mut Ctx, g: usize) {
        let input = self.layout.groups[g].0.0;
        let endpoints = CsgEpReq(Self::read32(chip, cx, at(input, CSG_EP_REQ)));
        let group = &mut self.groups[g];
        group.endpoints = endpoints;
        group.compute = Self::read64(chip, cx, at(input, CSG_ALLOW_COMPUTE));
        group.tiler = Self::read32(chip, cx, at(input, CSG_ALLOW_OTHER));
        if endpoints.get(CsgEpReq::TILER_EP) > 1 {
            chip.note(Violation::TilerEndpoints(g as u8));
        }
        let mine = self.groups[g].priority();
        let twin = (0..self.groups.len())
            .filter(|o| *o != g && self.groups[*o].on_slot())
            .find(|o| self.groups[*o].priority() == mine);
        if let Some(other) = twin.filter(|_| self.groups[g].on_slot()) {
            chip.note(Violation::DuplicatePriority {
                group: g as u8,
                other: other as u8,
            });
        }
    }

    fn bring_up(&mut self, chip: &mut Chip, cx: &mut Ctx, g: usize, to: u32) {
        let now = cx.now();
        let input = self.layout.groups[g].0.0;
        let global = &self.global;
        if global.alloc_en == 0 || global.poweroff.is_none() || global.progress.is_none() {
            chip.note(Violation::StartBeforeGlobalInit(g as u8));
        }
        let space = (Self::read32(chip, cx, at(input, CSG_CONFIG)) & 0xf) as u8;
        let buffer = Self::read64(chip, cx, at(input, CSG_SUSPEND_BUF));
        let count = self.layout.groups[g].1.len();
        self.groups[g] = Group {
            state: to,
            space,
            buffer,
            queues: vec![Queue::new(chip.cfg.work_registers); count],
            ..Group::default()
        };
        self.read_endpoints(chip, cx, g);
        if space == 0 || !chip.mmu.slots[usize::from(space)].mapped() {
            chip.note(Violation::GroupWithoutAs(g as u8));
        }
        let size = chip.cfg.suspend_size as usize;
        if to == CsgReq::STATE_START {
            if buffer != 0 && !chip.flushed(cx, 0, buffer, size) {
                chip.note(Violation::SuspendBufferReuse(g as u8));
            }
            return;
        }
        let mut bytes = vec![0; size];
        let read = chip.read(cx, 0, Unit::Mcu, buffer, &mut bytes);
        let token = u64::from_le_bytes(bytes[..8].try_into().expect("eight bytes"));
        let intact = read.is_ok() && bytes == pattern(token, size);
        if let Some(saved) = self.saved.remove(&token).filter(|_| intact) {
            let mut queues = saved.queues;
            for q in &mut queues {
                q.shift(saved.at, now);
            }
            self.groups[g].queues = queues;
        } else {
            chip.note(Violation::ResumeState(g as u8));
            for (q, queue) in self.groups[g].queues.iter_mut().enumerate() {
                queue.dead = true;
                if q == 0 {
                    let kind = exception::CS_UNRECOVERABLE;
                    chip.injections.push(Injection::QueueFatal {
                        group: g as u8,
                        queue: 0,
                        kind,
                    });
                }
            }
        }
    }

    /// Kill whatever kept the group from being saved, and save it.
    ///
    /// linux: kbase `CS_FAULT_EXCEPTION_TYPE_RESOURCE_EVICTION_TIMEOUT`, a
    /// fault, not a fatal error: the stream goes on at its next error barrier
    pub(super) fn evict(&mut self, chip: &mut Chip, cx: &mut Ctx, g: usize) {
        let now = cx.now();
        for q in 0..self.groups[g].queues.len() {
            if let Some(fault) = self.groups[g].queues[q].evict() {
                self.queue_event(chip, cx, g, q, fault);
            }
        }
        let group = &mut self.groups[g];
        group.evict = None;
        group.suspending = Some(now + chip.cfg.latency.suspend);
    }

    /// Write the group to its suspend buffer, through L2.
    pub(super) fn save(&mut self, chip: &mut Chip, cx: &mut Ctx, g: usize) {
        let now = cx.now();
        self.publish_extracts(chip, cx, g, true);
        self.write_status(chip, cx, g);
        let group = core::mem::take(&mut self.groups[g]);
        self.tokens += 1;
        let token = self.tokens.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
        let bytes = pattern(token, chip.cfg.suspend_size as usize);
        let written =
            group.buffer != 0 && chip.write(cx, 0, Unit::Mcu, group.buffer, &bytes).is_ok();
        if !written {
            chip.note(Violation::SuspendBuffer(g as u8));
        }
        let queues = group.queues;
        self.saved.insert(token, Saved { at: now, queues });
        self.groups[g].state = CsgReq::STATE_SUSPEND;
        self.write_state(chip, cx, g, CsgReq::STATE_SUSPEND);
        self.count_spaces(chip);
    }

    pub(super) fn write_status(&self, chip: &mut Chip, cx: &mut Ctx, g: usize) {
        let ((_, output), streams) = &self.layout.groups[g];
        let group = &self.groups[g];
        let ep = group.endpoints;
        let held = CsgStatusEpCurrent(0)
            .with(CsgStatusEpCurrent::COMPUTE_EP, ep.get(CsgEpReq::COMPUTE_EP))
            .with(
                CsgStatusEpCurrent::FRAGMENT_EP,
                ep.get(CsgEpReq::FRAGMENT_EP),
            )
            .with(CsgStatusEpCurrent::TILER_EP, ep.get(CsgEpReq::TILER_EP));
        Self::write32(chip, cx, at(*output, CSG_STATUS_EP_CURRENT), held.raw());
        Self::write32(chip, cx, at(*output, CSG_STATUS_STATE), group.idle.into());
        for (queue, (_, out)) in group.queues.iter().zip(streams) {
            let s = if queue.running {
                queue.status()
            } else {
                Queue::new(0).status()
            };
            let CsStatusWait(wait) = s.wait;
            let CsStatusBlockedReason(reason) = s.reason;
            Self::write64(chip, cx, at(*out, CS_STATUS_CMD_PTR), s.pointer);
            Self::write32(chip, cx, at(*out, CS_STATUS_WAIT), wait);
            Self::write64(chip, cx, at(*out, CS_STATUS_WAIT_SYNC_POINTER), s.sync.0);
            let (lo, hi) = (s.sync.1 as u32, (s.sync.1 >> 32) as u32);
            Self::write32(chip, cx, at(*out, CS_STATUS_WAIT_SYNC_VALUE), lo);
            Self::write32(chip, cx, at(*out, CS_STATUS_WAIT_SYNC_VALUE_HI), hi);
            Self::write32(chip, cx, at(*out, CS_STATUS_SCOREBOARDS), s.scoreboards);
            Self::write32(chip, cx, at(*out, CS_STATUS_BLOCKED_REASON), reason);
        }
    }
}
