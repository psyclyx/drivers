//! In-memory IPA 4.11 and GSI 2.11 integration. Register writes deliver
//! firmware requests, drive the real GSI model and execute immediate
//! commands against the simulated DMA bus.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hw::{BusAddr, Reg, time::Instant};
use ipa::Command;
use qcom_ipa::{
    Pipe,
    regs::{
        self, AGGR_FORCE_CLOSE, Causes, FLAVOR_0, HOLB_DROP_IRQ_CLR, HOLB_DROP_IRQ_EN,
        HOLB_DROP_IRQ_INFO, IPA_IRQ_CLR, IPA_IRQ_EN, IPA_IRQ_STTS, IPA_IRQ_UC, IPA_VERSION,
        IRQ_SUSPEND_CLR, IRQ_SUSPEND_EN, IRQ_SUSPEND_INFO, SHARED_MEM_SIZE, STATE_AGGR_ACTIVE, uc,
    },
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::VecDeque;
mod engine;
mod firmware;
pub mod fixture;
pub mod modem;
pub use engine::{Hit, Output};
pub use firmware::Firmware;
/// Firmware event mailbox in this model.
pub const MAILBOX: usize = 0x8000;
/// Local memory window in this model.
pub const SRAM: usize = 0x1_0000;
/// GSI AP aperture in this model.
pub const GSI: usize = 0x2_0000;
/// Synthetic firmware reservation.
pub const RESERVED: usize = 64;
/// Default SRAM bytes after the reservation.
pub const MEMORY: usize = 8192;
/// Initial IPA and GSI geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Reported IPA revision.
    pub version: u32,
    /// Reported transmit and receive layout.
    pub flavor: u32,
    /// Local SRAM bytes after the reservation.
    pub memory: u16,
    /// Initial value of reserved and unused local SRAM bytes.
    pub fill: u8,
    /// GSI AP hardware and command timing.
    pub gsi: qcom_gsi_model::ModelConfig,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x4_0b01,
            flavor: 0x0808_0810,
            memory: MEMORY as u16,
            fill: 0xa5,
            gsi: qcom_gsi_model::ModelConfig::default(),
        }
    }
}
/// Conditions injected into the AP or its embedded microcontroller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Suppress firmware replies.
    Hold(bool),
    /// Queue a firmware response status.
    Status(u8),
    /// Hold aggregation active across force-close requests.
    StallClose(bool),
    /// Suppress tagged fence packets.
    LoseTag(bool),
    /// Inject a count of open coalescing frames.
    Coalescing(u8),
    /// Affect the embedded DMA controller.
    Gsi(qcom_gsi_model::Fault),
    /// Lose the next posted write to this IPA core register.
    Discard(Reg<u32>),
}
/// Combined AP peripheral. Endpoint and channel assignments are supplied
/// independently of register accesses.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    discard: Option<Reg<u32>>,
    registers: Vec<u32>,
    mapping: [Option<u8>; 32],
    ring: Option<(BusAddr, usize)>,
    mailbox: [u32; 2],
    /// Firmware mailbox and its fault configuration.
    pub firmware: Firmware,
    /// Embedded DMA engine, including event corruption and stall controls.
    pub gsi: qcom_gsi_model::Model,
    /// Local bytes including the reservation.
    pub sram: Vec<u8>,
    /// Immediate commands observed in execution order.
    pub commands: Vec<Command>,
    /// Captured outgoing traffic with no connected loopback.
    pub output: VecDeque<Output>,
    /// Forced aggregation close has no effect.
    pub stall_close: bool,
    /// Drop tagged fence packets.
    pub lose_tag: bool,
    /// Diagnostic log of rejected device-side operations.
    pub violations: Vec<&'static str>,
    /// Register writes, including commands.
    pub writes: Vec<(usize, u32)>,
}
impl Model {
    /// Attach DMA channels to the local execution environment.
    pub fn new(pipes: &[Pipe]) -> Self {
        Self::with_config(pipes, ModelConfig::default())
    }
    /// Use a specific advertised hardware profile with the selected AP pipes.
    pub fn with_config(pipes: &[Pipe], cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            presence: Presence::new(GSI + qcom_gsi::regs::BYTES),
            registers: vec![0; regs::BYTES / 4],
            discard: None,
            mapping: [None; 32],
            ring: None,
            mailbox: [0; 2],
            firmware: Firmware::default(),
            gsi: qcom_gsi_model::Model::new(cfg.gsi),
            sram: vec![cfg.fill; RESERVED + usize::from(cfg.memory)],
            commands: Vec::new(),
            output: VecDeque::new(),
            stall_close: false,
            lose_tag: false,
            violations: Vec::new(),
            writes: Vec::new(),
        };
        for p in pipes {
            if p.ee() == 0 {
                m.mapping[usize::from(p.id)] = Some(p.channel);
            }
        }
        m.sram[RESERVED..RESERVED + 128].fill(0);
        m.set(IPA_VERSION, cfg.version);
        m.set(FLAVOR_0, cfg.flavor);
        m.set(
            SHARED_MEM_SIZE,
            ((RESERVED / 8) as u32) << 16 | u32::from(cfg.memory / 8),
        );
        m
    }
    /// Initial hardware configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Apply an error to IPA, the firmware mailbox or the DMA controller.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Hold(on) => self.firmware.hold = on,
            Fault::Discard(reg) => self.discard = Some(reg),
            Fault::Status(status) => self.firmware.status.push_back(status),
            Fault::StallClose(on) => self.stall_close = on,
            Fault::LoseTag(on) => self.lose_tag = on,
            Fault::Coalescing(n) => self.set(regs::STATE_TX_WRAPPER, u32::from(n & 15) << 28),
            Fault::Gsi(f) => self.gsi.inject(f),
        }
    }
    /// Read a modeled register without acknowledging it.
    pub fn get(&self, r: Reg<u32>) -> u32 {
        self.registers[r.offset / 4]
    }
    /// Inject a register value.
    pub fn set(&mut self, r: Reg<u32>, value: u32) {
        self.registers[r.offset / 4] = value;
    }
    /// Latch interrupt causes.
    pub fn raise(&mut self, causes: Causes) {
        self.set(IPA_IRQ_STTS, self.get(IPA_IRQ_STTS) | causes.0);
    }
    /// Signal suspended endpoints and drop events.
    pub fn activity(&mut self, wake: u32, drop: u32) {
        let wake = wake & self.get(IRQ_SUSPEND_EN);
        let drop = drop & self.get(HOLB_DROP_IRQ_EN);
        if wake != 0 {
            self.set(IRQ_SUSPEND_INFO, self.get(IRQ_SUSPEND_INFO) | wake);
            self.raise(Causes::SUSPEND);
        }
        if drop != 0 {
            self.set(HOLB_DROP_IRQ_INFO, self.get(HOLB_DROP_IRQ_INFO) | drop);
            self.raise(Causes::DROP);
        }
    }
    /// Corrupt or advance a firmware event producer.
    pub fn producer(&mut self, at: u32) {
        self.mailbox[1] = at;
    }
    /// Most recent credit returned to the event engine.
    pub const fn credit(&self) -> u32 {
        self.mailbox[0]
    }
    /// Force both IPA and GSI off the bus.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.gsi.vanish();
    }
    fn clear(&mut self, r: Reg<u32>, v: u32) {
        self.set(r, self.get(r) & !v);
    }
    fn write(&mut self, cx: &mut Ctx, r: Reg<u32>, v: u32) {
        self.writes.push((r.offset, v));
        if self.discard == Some(r) {
            self.discard = None;
            return;
        }
        if r == IPA_IRQ_CLR {
            self.clear(IPA_IRQ_STTS, v);
        } else if r == IRQ_SUSPEND_CLR {
            self.clear(IRQ_SUSPEND_INFO, v);
        } else if r == HOLB_DROP_IRQ_CLR {
            self.clear(HOLB_DROP_IRQ_INFO, v);
        } else if r == AGGR_FORCE_CLOSE {
            if !self.stall_close {
                self.clear(STATE_AGGR_ACTIVE, v);
            }
        } else if r == IPA_IRQ_UC {
            self.command(cx);
        } else {
            self.set(r, v);
        }
    }
    fn shared<T>(&self, r: Reg<T>) -> usize {
        self.firmware.control + r.offset
    }
    /// Issue an INIT_COMPLETED interrupt from the firmware.
    pub fn boot(&mut self, version: u16) {
        let off = self.shared(uc::VERSION);
        self.sram[off..off + 2].copy_from_slice(&version.to_le_bytes());
        self.reply(1, 0);
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, offset: usize) -> u32 {
        if (MAILBOX..MAILBOX + 8).contains(&offset) {
            return self.mailbox[(offset - MAILBOX) / 4];
        }
        self.registers.get(offset / 4).copied().unwrap_or(u32::MAX)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        if (MAILBOX..MAILBOX + 8).contains(&offset) {
            self.mailbox[(offset - MAILBOX) / 4] = value;
        } else if offset < regs::BYTES {
            self.write(cx, Reg::new(offset), value);
        } else {
            self.violations.push("invalid IPA aperture");
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        if offset >= GSI {
            return self.gsi.mmio_read(cx, offset - GSI, width);
        }
        if offset >= SRAM {
            let at = offset - SRAM;
            let Some(data) = self.sram.get(at..at + width.bytes()) else {
                return width.mask();
            };
            let mut out = [0; 8];
            out[..data.len()].copy_from_slice(data);
            return u64::from_le_bytes(out);
        }
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        if offset >= GSI {
            self.gsi.mmio_write(cx, offset - GSI, width, value);
            while let Some(transfer) = self.gsi.tx.pop_front() {
                self.consume(cx, transfer);
            }
        } else if offset >= SRAM {
            let at = offset - SRAM;
            if let Some(data) = self.sram.get_mut(at..at + width.bytes()) {
                data.copy_from_slice(&value.to_le_bytes()[..width.bytes()]);
            } else {
                self.violations.push("SRAM write out of bounds");
            }
        } else {
            self.write_dwords(cx, offset, width, value);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.gsi.tick(cx)
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (self.gsi.irq_asserted() || self.get(IPA_IRQ_EN) & self.get(IPA_IRQ_STTS) != 0)
    }
}
