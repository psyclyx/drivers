//! CPU-local buffer model with an ETE source and explicit virtual mapping.
//! Test packets are synthetic. No CPU trace decoder or compressor is needed.
#![forbid(unsafe_code)]
use arm_sysreg::{Register, midr::MIDR_EL1};
use arm_sysreg_model::{Exchange, WRITE};
use coresight_etm_model::{Instruction, Model as Source, ModelConfig as SourceConfig};
use coresight_trbe::{
    Errata,
    regs::{
        ABORT, ADDRESS, ENABLE, FILLED, FLAG, IRQ, STAGE1, STOP, TRBBASER_EL1, TRBIDR_EL1,
        TRBLIMITR_EL1, TRBPTR_EL1, TRBSR_EL1, WRAP,
    },
    wire::SKIP,
};
use hw::{BusAddr, DmaBuffer};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// CPU and initial local buffer registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Per-CPU instruction source and feature registers.
    pub source: SourceConfig,
    /// CPU ID.
    pub midr: u32,
    /// TRBIDR_EL1.
    pub id: u64,
    /// Initial limit and mode.
    pub limit: u64,
    /// Initial syndrome.
    pub status: u64,
}

impl Default for ModelConfig {
    fn default() -> Self {
        let mut source = SourceConfig::ete();
        source.dfr |= 1 << 44;
        Self {
            source,
            midr: 0x410f_d810,
            id: FLAG | 4,
            limit: 0,
            status: 0,
        }
    }
}

/// Hardware events and fault injection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Unexpected PPI with no fault syndrome.
    Spurious,
    /// Replace the status register.
    Status(u64),
    /// Replace the hardware write pointer.
    Pointer(u64),
    /// Simulate a competing buffer base.
    Base(u64),
    /// Drop the next matching register write.
    Ignore(Register),
    /// Trap a matching exchange operation.
    Trap(u32),
    /// Trap a context synchronization after the next enable.
    EnableSync,
    /// Change the reported CPU identity.
    Migrate(u32),
    /// Fill while draining the sink.
    WrapOnDrain,
    /// Reset the CPU-local state on power loss.
    Reset,
}
#[derive(Clone, Copy)]
struct Map {
    va: u64,
    bus: BusAddr,
    bytes: usize,
}
impl Map {
    fn translate(self, addr: u64, bytes: usize) -> Option<BusAddr> {
        let off = addr.checked_sub(self.va)?;
        if off.checked_add(bytes as u64)? > self.bytes as u64 {
            return None;
        }
        Some(BusAddr(self.bus.0.checked_add(off)?))
    }
}

/// Per-CPU source and sink sharing TRFCR_EL1.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    source: Source,
    port: Exchange,
    map: Option<Map>,
    midr: u32,
    limit: u64,
    base: u64,
    pointer: u64,
    status: u64,
    ignore: Option<Register>,
    trap: Option<u32>,
    enable_sync: bool,
    wrap: bool,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// One CPU with an unbound trace region.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(16),
            cfg,
            source: Source::new(cfg.source),
            port: Exchange::default(),
            map: None,
            midr: cfg.midr,
            limit: cfg.limit,
            base: 0,
            pointer: 0,
            status: cfg.status,
            ignore: None,
            trap: None,
            enable_sync: false,
            wrap: false,
        }
    }
    /// Initial hardware settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Attach a simulation address translation for the exact allocation.
    pub fn map(&mut self, va: u64, buf: &impl DmaBuffer) {
        self.map = Some(Map {
            va,
            bus: buf.bus_addr(),
            bytes: buf.len(),
        });
    }
    /// Source and shared trace filter.
    pub const fn source(&self) -> &Source {
        &self.source
    }
    /// Current base, pointer, limit and status words.
    pub const fn words(&self) -> [u64; 4] {
        [self.base, self.pointer, self.limit, self.status]
    }
    /// Disappear on the next access.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Simulate a hardware event.
    pub fn inject(&mut self, event: Fault) {
        match event {
            Fault::Spurious => self.status = IRQ | STOP,
            Fault::Status(status) => self.status = status,
            Fault::Pointer(ptr) => self.pointer = ptr,
            Fault::Base(base) => self.base = base,
            Fault::Ignore(r) => self.ignore = Some(r),
            Fault::Trap(cmd) => self.trap = Some(cmd),
            Fault::EnableSync => self.enable_sync = true,
            Fault::Migrate(midr) => self.midr = midr,
            Fault::WrapOnDrain => self.wrap = true,
            Fault::Reset => {
                let map = self.map;
                *self = Self::new(self.cfg);
                self.map = map;
            }
        }
    }
    /// Feed one synthetic packet if the source would trace the instruction.
    pub fn step(&mut self, cx: &mut Ctx, input: Instruction, packet: &[u8]) -> usize {
        if self.source.step(input).is_some() {
            self.emit(cx, packet)
        } else {
            0
        }
    }
    fn transfer(&mut self, cx: &mut Ctx, va: u64, data: &[u8]) -> bool {
        let Some(bus) = self.map.and_then(|m| m.translate(va, data.len())) else {
            self.status = IRQ | STOP | ABORT | (STAGE1 << 26) | 4;
            return false;
        };
        cx.bus().write(bus, data);
        true
    }
    fn filled(&mut self, cx: &mut Ctx) {
        self.status = IRQ | WRAP | STOP | FILLED;
        self.pointer = self.base;
        let e = Errata::detect(self.midr);
        if e.contains(Errata::OVERWRITE) && self.transfer(cx, self.base, &[0xa5; SKIP]) {
            self.pointer += SKIP as u64;
        }
        if e.contains(Errata::OVERRUN) {
            self.transfer(cx, self.limit & ADDRESS, &[0x5a; 64]);
        }
    }
    /// Append raw synthetic packets to the current fill-mode interval.
    /// Returns bytes accepted, ending at the first fill or abort.
    pub fn emit(&mut self, cx: &mut Ctx, data: &[u8]) -> usize {
        if !self.presence.is_present() || self.limit & ENABLE == 0 || self.status & STOP != 0 {
            return 0;
        }
        let limit = self.limit & ADDRESS;
        if self.pointer < self.base || self.pointer >= limit {
            self.status = IRQ | STOP | ABORT | (STAGE1 << 26) | 4;
            return 0;
        }
        let n = (data.len() as u64).min(limit - self.pointer) as usize;
        if !self.transfer(cx, self.pointer, &data[..n]) {
            return 0;
        }
        self.pointer += n as u64;
        if self.pointer == limit {
            self.filled(cx);
        }
        n
    }
    fn execute(&mut self, cx: &mut Ctx, cmd: u32) {
        if self.trap == Some(cmd) {
            self.trap = None;
            self.port.status = 1;
            return;
        }
        if cmd == arm_sysreg_model::TSB && self.wrap && self.limit & ENABLE != 0 {
            self.wrap = false;
            self.filled(cx);
        }
        let reg = cmd as u16;
        let write = cmd & WRITE != 0;
        if write && self.ignore.is_some_and(|r| r.encoding() == reg) {
            self.ignore = None;
            return;
        }
        if reg == MIDR_EL1.encoding() && !write {
            self.port.data = u64::from(self.midr);
        } else if reg == TRBIDR_EL1.encoding() && !write {
            self.port.data = self.cfg.id;
        } else if reg == TRBLIMITR_EL1.encoding() {
            if write {
                self.limit = self.port.data;
                if self.enable_sync && self.limit & ENABLE != 0 {
                    self.enable_sync = false;
                    self.trap = Some(arm_sysreg_model::ISB);
                }
            } else {
                self.port.data = self.limit;
            }
        } else if reg == TRBSR_EL1.encoding() {
            if write {
                self.status = self.port.data;
            } else {
                self.port.data = self.status;
            }
        } else if reg == TRBBASER_EL1.encoding() || reg == TRBPTR_EL1.encoding() {
            let base = reg == TRBBASER_EL1.encoding();
            let slot = if base {
                &mut self.base
            } else {
                &mut self.pointer
            };
            if write {
                if self.limit & ENABLE != 0 {
                    self.port.status = 1;
                    return;
                }
                *slot = if base {
                    self.port.data & ADDRESS
                } else {
                    self.port.data
                };
            } else {
                self.port.data = *slot;
            }
        } else {
            self.source.instruction(cmd, &mut self.port);
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.port.read(o)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if let Some(cmd) = self.port.write(o, v) {
            self.execute(cx, cmd);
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
        self.presence.is_present() && (self.status & IRQ != 0)
    }
}
