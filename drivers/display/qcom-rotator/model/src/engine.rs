//! Independent sequencer and IRQ behavior.

use crate::{Flight, Model, Packet, Queue, VBIF_BASE, r, render};
use hw::{Instant, Reg, regmap::lookup, time::ms};
use sim::Ctx;

fn priority(index: usize) -> Queue {
    if index == 0 { Queue::High } else { Queue::Low }
}

impl Model {
    fn reject(&mut self, cause: u32, reason: &'static str) {
        self.errors.push(reason);
        self.regs.set(r::REGDMA_INT_STATUS, cause);
    }
    fn busy(&mut self) {
        let executing = self.flight.is_some();
        let active = executing || self.queues.iter().any(|q| !q.is_empty());
        self.regs.write(
            r::REGDMA_BLOCK_STATUS,
            u32::from(active && self.mdss(r::REGDMA_OP_MODE) & 1 != 0),
        );
        self.regs.clear(r::ROTTOP_STATUS, 1);
        if executing {
            self.regs.set(r::ROTTOP_STATUS, 1);
        }
        for i in 0..2 {
            self.regs
                .write(r::REGDMA_QUEUE_STATUS.at(i, 8), self.queues[i].len() as u32);
        }
    }
    pub(super) fn cancel(&mut self) {
        self.queues
            .iter_mut()
            .for_each(std::collections::VecDeque::clear);
        self.flight = None;
        self.triggered = false;
        self.busy();
    }
    fn reset(&mut self, cx: &Ctx, value: u32) {
        if value & 1 != 0 {
            self.reset_at = Some(cx.now());
            self.regs.write(r::ROTTOP_SW_RESET_OVERRIDE, 1);
            self.cancel();
            return;
        }
        if self.faults.reset {
            return;
        }
        let Some(start) = self.reset_at.take() else {
            self.errors.push("reset released before assertion");
            return;
        };
        if cx.now().since(start) < ms(10) {
            self.errors.push("short reset pulse");
        }
        self.regs
            .0
            .retain(|off, _| *off <= r::ROTTOP_CLK_CTRL.offset || *off >= VBIF_BASE);
        self.regs.write(r::SSPP_TPG_RGB_MAPPING, 1);
        self.resets += 1;
    }
    pub(super) fn write_bus(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if lookup(r::VBIF, off).is_none() {
            self.errors.push("unknown VBIF offset");
            return;
        }
        if off == r::VBIF_XIN_CLR_ERR.offset {
            for source in [r::VBIF_XIN_SRC_ERR, r::VBIF_XIN_PND_ERR] {
                self.regs
                    .put(VBIF_BASE + source.offset, self.vbif(source) & !v);
            }
        } else if off == r::VBIF_XIN_HALT_CTRL0.offset {
            if v & !self.vbif(r::VBIF_XIN_HALT_CTRL0) != 0 && self.mdss(r::MDP_CLK_CTRL) & 3 != 3 {
                self.errors
                    .push("XIN halt while the rotator clocks are gated");
            }
            self.regs.put(VBIF_BASE + off, v);
            if !self.faults.halt {
                let at = cx.now() + self.cfg.halt;
                cx.wake_at(at);
                self.halt_at = Some(at);
            }
        } else {
            self.regs.put(VBIF_BASE + off, v);
        }
    }
    fn submit(&mut self, cx: &mut Ctx, queue: usize, descriptor: u32) {
        self.descriptors.push((priority(queue), descriptor));
        let start = (descriptor & 0x3fff) as usize;
        let words = (descriptor >> 14 & 0x3ff) as usize;
        if descriptor & 0x3700_0000 != 0
            || words == 0
            || start / 1024 != queue
            || start / 128 != (start + words - 1) / 128
            || self.queues[queue].len() >= 16
            || self.mdss(r::REGDMA_OP_MODE) & 1 == 0
            || self.reset_at.is_some()
        {
            self.reject(1 << 18, "invalid queue descriptor");
            return;
        }
        self.queues[queue].push_back(Packet {
            queue,
            descriptor,
            start,
            words,
        });
        self.busy();
        cx.wake_at(cx.now());
    }
    fn write_ram(&mut self, off: usize, v: u32) {
        let pos = (off - r::REGDMA_CMD_RAM.offset) / 4;
        if self
            .queues
            .iter()
            .flatten()
            .any(|p| (p.start..p.start + p.words).contains(&pos))
        {
            self.reject(1 << 16, "live command RAM overwritten");
        } else {
            self.regs.put(off, v);
        }
    }
    pub(super) fn write_core(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if lookup(r::MDSS, off).is_none() {
            self.errors.push("unknown MDSS offset");
            return;
        }
        let reg = Reg::new(off);
        if reg == r::ROTTOP_SW_RESET_OVERRIDE {
            self.reset(cx, v);
        } else if reg == r::ROTTOP_INTR_CLEAR {
            self.regs.clear(r::ROTTOP_INTR_STATUS, v);
        } else if reg == r::REGDMA_INT_CLEAR {
            self.regs.clear(r::REGDMA_INT_STATUS, v);
        } else if reg == r::REGDMA_QUEUE_SUBMIT || reg == r::REGDMA_QUEUE_SUBMIT.at(1, 8) {
            self.submit(cx, usize::from(reg != r::REGDMA_QUEUE_SUBMIT), v);
        } else if (r::REGDMA_CMD_RAM.offset..r::REGDMA_VERSION.offset).contains(&off) {
            self.write_ram(off, v);
        } else if reg == r::ROTTOP_START_CTRL && v & 1 != 0 {
            if self.mdss(r::REGDMA_OP_MODE) & 1 != 0
                || self.flight.is_some()
                || self.reset_at.is_some()
            {
                self.reject(1 << 16, "overlapping direct launch");
                return;
            }
            self.regs.put(off, v);
            self.begin(cx, None);
        } else if reg == r::MDSS_HW_VERSION
            || reg == r::ROTTOP_HW_VERSION
            || reg == r::ROTTOP_STATUS
        {
            self.errors.push("read-only MDSS register");
        } else {
            self.regs.put(off, v);
        }
    }

    fn begin(&mut self, cx: &mut Ctx, packet: Option<Packet>) {
        let at = cx.now() + self.cfg.frame;
        self.flight = Some(Flight { packet, at });
        self.busy();
        if !self.faults.stall {
            cx.wake_at(at);
        }
    }
    fn cmd_value(&self, p: Packet, i: &mut usize) -> Result<u32, &'static str> {
        if *i >= p.words {
            return Err("truncated command");
        }
        let word = self.mdss(r::REGDMA_CMD_RAM.at(p.start + *i, 4));
        *i += 1;
        Ok(word)
    }
    fn program(&mut self, offset: usize, v: u32) -> Result<(), &'static str> {
        if !(r::ROTTOP_START_CTRL.offset..r::REGDMA_CMD_RAM.offset).contains(&offset)
            || lookup(r::MDSS, offset).is_none()
            || offset & 3 != 0
        {
            return Err("illegal command offset");
        }
        self.regs.put(offset, v);
        Ok(())
    }
    fn decode(&mut self, p: Packet) -> Result<(), &'static str> {
        let mut i = 0;
        let mut last_start = false;
        while i < p.words {
            self.regs
                .write(r::REGDMA_INVALID_CMD_RAM_OFFSET, (p.start + i) as u32);
            let cmd = self.cmd_value(p, &mut i)?;
            let off = (cmd & 0xfffff) as usize;
            if cmd & 0x0ff0_0000 != 0 {
                return Err("unknown command addressing");
            }
            last_start = false;
            match cmd >> 28 {
                0 if cmd == 0 => (),
                1 => {
                    let value = self.cmd_value(p, &mut i)?;
                    self.program(off, value)?;
                    last_start = off == r::ROTTOP_START_CTRL.offset;
                }
                2 => {
                    let keep = self.cmd_value(p, &mut i)?;
                    let value = self.cmd_value(p, &mut i)?;
                    self.program(off, (self.regs.get(off) & keep) | value)?;
                }
                op @ (3 | 4) => {
                    let words = self.cmd_value(p, &mut i)? as usize;
                    if words == 0 || words > p.words - i {
                        return Err("invalid command block length");
                    }
                    for j in 0..words {
                        let value = self.cmd_value(p, &mut i)?;
                        self.program(if op == 3 { off } else { off + 4 * j }, value)?;
                    }
                }
                _ => return Err("unknown register DMA opcode"),
            }
        }
        let start = self.mdss(r::ROTTOP_START_CTRL);
        if !last_start
            || (!p.external() && start != 1)
            || (p.external() && !matches!(start, 16 | 32 | 48))
        {
            return Err("command missing a matching start");
        }
        self.regs.write(r::REGDMA_INVALID_CMD_RAM_OFFSET, 0);
        Ok(())
    }
    fn schedule(&mut self, cx: &mut Ctx) {
        if self.flight.is_some()
            || self.reset_at.is_some()
            || self.mdss(r::REGDMA_INT_STATUS) & r::ERRORS != 0
        {
            return;
        }
        for q in 0..2 {
            let Some(p) = self.queues[q].front().copied() else {
                continue;
            };
            if p.external() {
                if !self.triggered {
                    continue;
                }
                self.triggered = false;
            }
            self.queues[q].pop_front();
            if let Err(reason) = self.decode(p) {
                self.reject(1 << 16, reason);
                self.busy();
            } else {
                self.begin(cx, Some(p));
            }
            break;
        }
    }
    fn finish(&mut self, cx: &mut Ctx, packet: Option<Packet>) {
        let q = packet.map(|p| priority(p.queue));
        match render::execute(&self.regs, &self.maps, cx, self.cfg.pixels, q) {
            Ok(frame) => self.frames.push(frame),
            Err(reason) => {
                self.errors.push(reason);
                self.regs.set(r::ROTTOP_STATUS, 1 << 8);
                self.busy();
                return;
            }
        }
        if let Some(p) = packet {
            if self.mdss(r::ROT_CNTR_CTRL) & (1 << p.queue) != 0 {
                let counter = r::ROT_CNTR.at(p.queue, 4);
                self.regs
                    .write(counter, self.mdss(counter).wrapping_add(1) & 0xfff);
                self.regs.clear(r::ROT_CNTR_CTRL, 1 << p.queue);
            }
            if !self.faults.mute {
                self.regs.set(r::REGDMA_INT_STATUS, p.interrupt());
            }
        } else if !self.faults.mute {
            self.regs.set(r::ROTTOP_INTR_STATUS, 1);
        }
        self.regs.write(r::ROTTOP_START_CTRL, 0);
        self.busy();
    }
    pub(super) fn advance(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if self.halt_at.is_some_and(|t| t <= cx.now()) {
            self.regs.put(
                VBIF_BASE + r::VBIF_XIN_HALT_CTRL1.offset,
                self.vbif(r::VBIF_XIN_HALT_CTRL0),
            );
            self.halt_at = None;
        }
        if !self.faults.stall
            && self.flight.as_ref().is_some_and(|f| f.at <= cx.now())
            && let Some(f) = self.flight.take()
        {
            self.finish(cx, f.packet);
        }
        self.schedule(cx);
        let next = self
            .flight
            .as_ref()
            .filter(|_| !self.faults.stall)
            .map(|f| f.at);
        self.halt_at.into_iter().chain(next).min()
    }
}
