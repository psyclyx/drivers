//! Per-master CCI packet interpreter.

use core::time::Duration;
use hw::Instant;
use i2c::Addr;
use i2c_model::TargetBus;
use qcom_cci::Queue;
use std::collections::VecDeque;

use super::ModelConfig;

pub(super) enum Event {
    Busy(Option<Instant>),
    Nack(Queue),
    Error,
    Report(Queue, u32),
    Read { done: bool },
}

struct Active {
    q: Queue,
    words: VecDeque<u32>,
    addr: Addr,
    retries: u8,
    armed: bool,
    writing: bool,
    locked: bool,
    wait: Option<Instant>,
    sync: Option<u16>,
}

pub(super) struct Engine {
    pub(super) bus: TargetBus,
    pub(super) words: [Vec<u32>; 2],
    active: Option<Active>,
    fifo: VecDeque<u32>,
    to_read: VecDeque<u32>,
}
impl Engine {
    pub(super) fn new() -> Self {
        Self {
            bus: TargetBus::new(),
            words: [Vec::new(), Vec::new()],
            active: None,
            fifo: VecDeque::new(),
            to_read: VecDeque::new(),
        }
    }

    pub(super) fn reset(&mut self) {
        if self.active.take().is_some() {
            self.bus.stop();
        }
        self.fifo.clear();
        self.to_read.clear();
        self.words.iter_mut().for_each(Vec::clear);
    }
    pub(super) fn idle(&self) -> bool {
        self.active.is_none() && self.fifo.is_empty() && self.to_read.is_empty()
    }
    pub(super) fn start(&mut self, q: Queue, words: Vec<u32>) {
        self.active = Some(Active {
            q,
            words: words.into(),
            addr: Addr::new(0),
            retries: 0,
            armed: false,
            writing: false,
            locked: false,
            wait: None,
            sync: None,
        });
    }
    pub(super) fn release(&mut self, line: u16) -> bool {
        if let Some(a) = &mut self.active
            && a.sync == Some(line)
        {
            a.sync = None;
            true
        } else {
            false
        }
    }
    pub(super) fn level(&self) -> u32 {
        self.fifo.len() as u32
    }
    pub(super) fn pop(&mut self) -> u32 {
        self.fifo.pop_front().unwrap_or(0)
    }

    fn refill(&mut self, cfg: ModelConfig) -> Event {
        let depth = if cfg.version == 0x100a_0000 {
            cfg.fifo_words
        } else {
            cfg.fifo_words.min(64)
        };
        let n = usize::from(depth).min(self.to_read.len());
        self.fifo.extend(self.to_read.drain(..n));
        Event::Read {
            done: self.to_read.is_empty(),
        }
    }

    pub(super) fn tick(
        &mut self,
        now: Instant,
        cfg: ModelConfig,
        nack: bool,
        bus_fault: bool,
    ) -> Event {
        if !self.fifo.is_empty() {
            return Event::Busy(None);
        }
        if !self.to_read.is_empty() {
            return self.refill(cfg);
        }
        let Some(mut task) = self.active.take() else {
            return Event::Busy(None);
        };
        if bus_fault {
            self.bus.stop();
            return Event::Error;
        }
        if task.sync.is_some() || task.wait.is_some_and(|due| now < due) {
            let at = task.wait;
            self.active = Some(task);
            return Event::Busy(at);
        }
        task.wait = None;
        let result = self.execute(&mut task, now, cfg, nack);
        if matches!(result, Event::Busy(_)) {
            self.active = Some(task);
        }
        if matches!(result, Event::Error | Event::Nack(_)) {
            self.to_read.clear();
            self.bus.stop();
        }
        result
    }

    fn execute(&mut self, a: &mut Active, now: Instant, cfg: ModelConfig, nack: bool) -> Event {
        while let Some(cmd) = a.words.pop_front() {
            match cmd & 15 {
                1 if !a.armed => {
                    a.addr = Addr::new(((cmd >> 4) & 127) as u8);
                    a.retries = ((cmd >> 16) & 3) as u8;
                    a.armed = true;
                }
                2 if cfg.source_hz != 0 => {
                    let ns =
                        (u64::from(cmd >> 4) * 1_000_000_000).div_ceil(u64::from(cfg.source_hz));
                    a.wait = Some(now + Duration::from_nanos(ns));
                    return Event::Busy(a.wait);
                }
                3 => {
                    a.sync = Some((cmd >> 4) as u16);
                    return Event::Busy(None);
                }
                6 if !a.locked => a.locked = true,
                7 if a.locked => a.locked = false,
                8 if !a.locked && a.words.is_empty() && cmd & (1 << 8) != 0 => {
                    return Event::Report(a.q, (cmd >> 4) & 15);
                }
                9 | 11 if a.armed => {
                    if !a.writing && !address(&mut self.bus, a, false, nack) {
                        return Event::Nack(a.q);
                    }
                    let count = (cmd >> 4) & 15;
                    let len = match count {
                        1..=11 => count,
                        15 => 11,
                        _ => return Event::Error,
                    };
                    let mut word = cmd;
                    for i in 1..=len {
                        if i % 4 == 0 {
                            let Some(next) = a.words.pop_front() else {
                                return Event::Error;
                            };
                            word = next;
                        }
                        if !self.bus.write((word >> (i % 4 * 8)) as u8) {
                            return Event::Nack(a.q);
                        }
                    }
                    a.writing = count == 15;
                    if !a.writing && cmd & 15 == 9 {
                        self.bus.stop();
                    }
                }
                10 if a.armed && a.locked => {
                    if !address(&mut self.bus, a, true, nack) {
                        return Event::Nack(a.q);
                    }
                    let n = (cmd >> 4) & 0xffff;
                    let mut word = u32::from(a.addr.wire_byte(true));
                    for i in 1..=n {
                        word |= u32::from(self.bus.read()) << ((i % 4) * 8);
                        if i % 4 == 3 {
                            self.to_read.push_back(word);
                            word = 0;
                        }
                    }
                    if n % 4 != 3 {
                        self.to_read.push_back(word);
                    }
                    self.bus.stop();
                }
                _ => return Event::Error,
            }
        }
        if a.locked || self.to_read.is_empty() {
            Event::Error
        } else {
            self.refill(cfg)
        }
    }
}

fn address(bus: &mut TargetBus, a: &Active, read: bool, nack: bool) -> bool {
    for _ in 0..=a.retries {
        if !nack && bus.start(a.addr, read) {
            return true;
        }
    }
    false
}
