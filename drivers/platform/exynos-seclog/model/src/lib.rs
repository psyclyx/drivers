//! EL3 registration, coherent log production and edge notification.
#![forbid(unsafe_code)]
use exynos_seclog::wire::{
    BYTES, CPUS, HEADER, INFO, INITIAL, LIMIT, READ, RETURN, SEC_LOG_INFO, SLOT, START, WRITE,
};
use hw::BusAddr;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use smccc::Registers;
pub use smccc_model::{COMPLETE, CONDUIT, ENTER};
use std::collections::VecDeque;
/// Simulated SMCCC register exchange.
pub type Conduit<'a, M> = smccc_model::Conduit<'a, M, Model>;

/// Initial producer state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Initial sequence of an empty log.
    pub count: u32,
    /// First record offset within each slot, rounded down to a word.
    pub first: usize,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            count: 0,
            first: INFO,
        }
    }
}
/// One-shot registration fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Return a specific X0 status.
    Reply(u64),
}

struct Pending {
    count: u32,
    start: usize,
    end: usize,
}
#[derive(Default)]
struct Producer {
    next: usize,
    records: VecDeque<Pending>,
}
impl Producer {
    fn append(
        &mut self,
        cx: &mut Ctx,
        slot: BusAddr,
        seconds: u32,
        micros: u32,
        data: &[u8],
    ) -> bool {
        let write = cx.read_u32_le(slot.offset(WRITE as u64));
        let read = cx.read_u32_le(slot.offset(READ as u64));
        while self.records.front().is_some_and(|r| r.count != read) {
            self.records.pop_front();
        }
        let wrap = slot.offset(RETURN as u64);
        let mut pos = self.next;
        let size = HEADER + data.len();
        let returning = pos + size >= SLOT;
        if returning {
            pos = INFO;
            if read != write && (write == 0 || cx.read_u32_le(wrap) != 0) {
                return false;
            }
        }
        let end = (pos + size + 3) & !3;
        if self.records.iter().any(|r| pos < r.end && end > r.start) {
            return false;
        }
        let start = slot.offset(pos as u64);
        if read == write {
            cx.write_u64_le(slot.offset(START as u64), start.0);
        } else if returning {
            cx.write_u32_le(wrap, write);
        }
        cx.write_u32_le(start, data.len() as u32);
        cx.write_u32_le(start.offset(4), seconds);
        cx.write_u32_le(start.offset(8), micros);
        cx.write(start.offset(HEADER as u64), data);
        self.records.push_back(Pending {
            count: write,
            start: pos,
            end,
        });
        self.next = end;
        cx.write_u32_le(slot.offset(WRITE as u64), write.wrapping_add(1));
        true
    }
}
/// Model of a single monitor registration with eight producer slots.
pub struct Model {
    presence: Presence,
    config: ModelConfig,
    input: Registers,
    output: Registers,
    reply: Option<u64>,
    registered: Option<BusAddr>,
    producers: [Producer; CPUS],
    interrupt: bool,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create an unregistered service.
    pub fn new(config: ModelConfig) -> Self {
        Self {
            presence: Presence::new(8),
            config,
            input: [0; 8],
            output: [0; 8],
            reply: None,
            registered: None,
            producers: Default::default(),
            interrupt: false,
        }
    }
    /// Producer settings.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Override the next registration result.
    pub fn inject(&mut self, x: Injection) {
        let Injection::Reply(status) = x;
        self.reply = Some(status);
    }
    /// Disconnect the simulated transport.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Return and clear a latched interrupt edge.
    pub fn take_irq(&mut self) -> bool {
        self.presence.is_present() && core::mem::take(&mut self.interrupt)
    }
    /// Retire the registration and every active producer.
    pub fn reset(&mut self) {
        self.registered = None;
        self.interrupt = false;
    }
    /// Current host-visible reservation.
    pub const fn registered(&self) -> Option<BusAddr> {
        self.registered
    }
    /// Append a complete message if it fits without overwriting unread bytes.
    pub fn append(
        &mut self,
        cx: &mut Ctx,
        cpu: u8,
        seconds: u32,
        micros: u32,
        data: &[u8],
    ) -> bool {
        let Some(base) = self.registered else {
            return false;
        };
        let i = usize::from(cpu);
        if !self.presence.is_present() || data.len() > LIMIT || i >= CPUS {
            return false;
        }
        let added =
            self.producers[i].append(cx, base.offset((i * SLOT) as u64), seconds, micros, data);
        self.interrupt |= added;
        added
    }
    fn register(&mut self, cx: &mut Ctx, command: u32) -> u64 {
        let [op, base, bytes, irq, ..] = self.input;
        if command != SEC_LOG_INFO.raw() || op != u64::from(command) || self.input[4..] != [0; 4] {
            return u64::from(command);
        }
        if bytes != BYTES as u64 {
            return 0xffff_ffff;
        }
        if base == 0 || base % 4096 != 0 || base > (1u64 << 32) - BYTES as u64 {
            return 0xffff_fffe;
        }
        if irq == 0 || irq > u64::from(u32::MAX) {
            return 0xffff_fffd;
        }
        if self.registered.is_some() {
            return 0xffff_fffc;
        }
        let reply = self.reply.take().unwrap_or(0);
        if reply as u32 != 0 && (reply as u32) >> 28 != 0xa {
            return reply;
        }
        let base = BusAddr(base);
        self.registered = Some(base);
        for (i, p) in self.producers.iter_mut().enumerate() {
            let slot = base.offset((i * SLOT) as u64);
            p.records.clear();
            p.next = self.config.first.clamp(INFO, SLOT) & !3;
            cx.write_u32_le(slot.offset(WRITE as u64), self.config.count);
            cx.write_u32_le(slot.offset(READ as u64), self.config.count);
            cx.write_u32_le(slot.offset(RETURN as u64), 0);
            cx.write_u64_le(slot.offset(START as u64), 0);
            cx.write_u64_le(slot.offset(INITIAL as u64), slot.offset(INFO as u64).0);
        }
        reply
    }
}
impl smccc_model::Endpoint for Model {
    fn input(&mut self, frame: Registers) {
        self.input = frame;
    }
    fn output(&self) -> Registers {
        self.output
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        u32::from(o == COMPLETE.offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, value: u32) {
        if o == ENTER.offset {
            self.output = [0; 8];
            self.output[0] = self.register(cx, value);
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && (self.interrupt)
    }
}
