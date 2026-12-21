//! Register-side context capture and queue advancement.
use super::{BusAddr, Check, Ctx, Model, Port};

#[derive(Clone, Copy)]
struct Queue {
    base: BusAddr,
    entries: u32,
    stride: u32,
    wrap: u32,
}
impl Queue {
    fn validate(self, m: &Model) -> Check<()> {
        if self.entries == 0
            || self.entries >= self.wrap
            || self.base.0 == 0
            || self.base.0 >= (1 << 36)
        {
            return Err("invalid queue context");
        }
        m.grant(self.base, (self.entries * self.stride) as usize)
    }
    fn index(self, pos: u32) -> Check<u32> {
        let i = pos & !self.wrap;
        if i >= self.entries {
            return Err("cursor out of range");
        }
        Ok(i)
    }
    fn slot(self, pos: u32) -> Check<BusAddr> {
        Ok(self.base.offset(u64::from(self.index(pos)? * self.stride)))
    }
    fn next(self, pos: u32) -> Check<u32> {
        let index = self.index(pos)?;
        Ok(if index + 1 == self.entries {
            (pos & self.wrap) ^ self.wrap
        } else {
            pos + 1
        })
    }
}
#[derive(Clone, Copy)]
pub(super) struct Context {
    command: Queue,
    response: Option<Queue>,
}

impl Model {
    pub(super) const fn dsp(&self) -> bool {
        matches!(self.cfg.port, Port::DspKci | Port::Uci | Port::Iif)
    }
    fn capture(&self, cx: &mut Ctx) -> Check<Context> {
        let (tx, rx, tx_count, rx_count, wrap) = if self.dsp() {
            let a = BusAddr(u64::from(self.get(0x84)));
            self.grant(a, 24)?;
            if self.get(0x88) != 0 || self.get(0x8c) != 0 {
                return Err("uncleared DSP cursors");
            }
            (
                cx.read_u64_le(a),
                cx.read_u64_le(a.offset(8)),
                cx.read_u32_le(a.offset(16)),
                cx.read_u32_le(a.offset(20)),
                0x8000,
            )
        } else {
            if self.get(8) != 1
                || self.get(0x20) != 1
                || self.get(0x1008) | self.get(0x100c) | self.get(0x180c) | self.get(0x1810) != 0
            {
                return Err("Rio context enabled before reset");
            }
            let ptr = |off| u64::from(self.get(off)) | (u64::from(self.get(off + 4)) << 32);
            (ptr(0x14), ptr(0x28), self.get(0x1c), self.get(0x30), 0x400)
        };
        let (command_stride, response_stride) = if self.cfg.external {
            (1, 1)
        } else {
            match self.cfg.port {
                Port::DspKci | Port::TpuKci => (32, 16),
                Port::Uci => (64, 32),
                Port::Vii => (48, 24),
                Port::Iif => (64, 0),
            }
        };
        let command = Queue {
            base: BusAddr(tx),
            entries: tx_count,
            stride: command_stride,
            wrap,
        };
        command.validate(self)?;
        let response = if response_stride == 0 {
            if rx != 0 || rx_count != 0 {
                return Err("unexpected simplex response queue");
            }
            None
        } else {
            let q = Queue {
                base: BusAddr(rx),
                entries: rx_count,
                stride: response_stride,
                wrap,
            };
            q.validate(self)?;
            if tx < rx + u64::from(rx_count * response_stride)
                && rx < tx + u64::from(tx_count * command_stride)
            {
                return Err("overlapping mailbox queues");
            }
            Some(q)
        };
        Ok(Context { command, response })
    }

    fn set_active(&mut self, cx: &mut Ctx, off: usize, v: u32) -> Check<()> {
        if v == 0 {
            self.context = None;
            self.due = None;
            self.ready.clear();
            self.held.clear();
            self.regs.insert(off, 0);
        } else if v == 1 {
            if self.context.is_some() {
                return Err("active mailbox enabled twice");
            }
            if !self.faults.inactive {
                let context = self.capture(cx)?;
                self.context = Some(context);
                self.regs.insert(off, 1);
            }
        } else {
            return Err("invalid mailbox enable");
        }
        Ok(())
    }
    fn kick(&mut self, cx: &mut Ctx) -> Check<()> {
        if self.context.is_none() {
            return Err("doorbell without active context");
        }
        self.kicks = self.kicks.saturating_add(1);
        self.regs.insert(if self.dsp() { 0x30 } else { 0x1004 }, 1);
        self.schedule(cx);
        Ok(())
    }
    pub(super) fn raise(&mut self, bits: u32) {
        if self.faults.mute {
            return;
        }
        let off = if self.dsp() { 0x50 } else { 0x1808 };
        self.regs.insert(off, self.get(off) | bits);
    }

    pub(super) fn write(&mut self, cx: &mut Ctx, off: usize, v: u32) -> Check<()> {
        if self.dsp() {
            match off {
                0 if v == 1 => self.reset(),
                0x20 if v == 1 => self.kick(cx)?,
                0x44 => {
                    self.regs.insert(0x50, self.get(0x50) & !v);
                }
                0x80 => self.set_active(cx, off, v)?,
                0x84 | 0x8c if !self.enabled() => {
                    self.regs.insert(off, v);
                }
                0x88 => {
                    self.regs.insert(off, v);
                }
                _ => return Err("unexpected DSP CSR write"),
            }
        } else {
            match off {
                0 => self.set_active(cx, off, v)?,
                0x10 if v == 1 => {
                    self.regs.insert(0x1004, 0);
                }
                0x1804 if v == 1 => {
                    self.regs.insert(0x1808, 0);
                }
                0x1000 if v == 1 => self.kick(cx)?,
                0x100c | 0x180c => {
                    self.regs.insert(off, v);
                }
                4..=0x40 | 0x1008 | 0x1810 if !self.enabled() => {
                    self.regs.insert(off, v);
                }
                _ => return Err("unexpected Rio CSR write"),
            }
        }
        Ok(())
    }

    fn command_indices(&self) -> (u32, u32) {
        if self.dsp() {
            (self.get(0x8c) >> 16, self.get(0x88) >> 16)
        } else {
            (self.get(0x1008), self.get(0x100c))
        }
    }
    fn response_indices(&self) -> (u32, u32) {
        if self.dsp() {
            (self.get(0x88) & 0xffff, self.get(0x8c) & 0xffff)
        } else {
            (self.get(0x180c), self.get(0x1810))
        }
    }
    fn consume(&mut self, head: u32) {
        if self.dsp() {
            self.regs
                .insert(0x8c, (head << 16) | (self.get(0x8c) & 0xffff));
        } else {
            self.regs.insert(0x1008, head);
        }
    }
    fn publish(&mut self, tail: u32) {
        if self.dsp() {
            self.regs
                .insert(0x8c, (self.get(0x8c) & 0xffff_0000) | tail);
        } else {
            self.regs.insert(0x1810, tail);
        }
        self.raise(1);
    }

    pub(super) fn dispatch(&mut self, cx: &mut Ctx) -> Check<()> {
        let q = self.context.ok_or("doorbell after disable")?.command;
        if self.cfg.external {
            return Err("host posted to remote context");
        }
        self.regs.insert(if self.dsp() { 0x30 } else { 0x1004 }, 0);
        let (mut head, tail) = self.command_indices();
        q.index(tail)?;
        for _ in 0..q.entries {
            if head == tail {
                break;
            }
            let mut bytes = vec![0; q.stride as usize];
            let base = q.slot(head)?;
            self.grant(base, bytes.len())?;
            cx.read(base, &mut bytes);
            self.process(cx, bytes)?;
            head = q.next(head)?;
            self.consume(head);
        }
        if head != tail {
            return Err("command overrun");
        }
        self.flush(cx)
    }

    pub(super) fn flush(&mut self, cx: &mut Ctx) -> Check<()> {
        if self.ready.is_empty() || !self.presence.is_present() {
            return Ok(());
        }
        let q = self
            .context
            .and_then(|c| c.response)
            .ok_or("response on inactive or simplex context")?;
        let (head, mut tail) = self.response_indices();
        q.index(head)?;
        while !self.ready.is_empty() && tail ^ q.wrap != head {
            let response = self.ready.pop_front().ok_or("missing completion")?;
            if response.len() != q.stride as usize {
                return Err("malformed completion length");
            }
            let addr = q.slot(tail)?;
            self.grant(addr, response.len())?;
            cx.write(addr, &response);
            tail = q.next(tail)?;
            self.publish(tail);
        }
        Ok(())
    }
}
