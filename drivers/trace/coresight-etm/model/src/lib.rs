//! ETMv4/ETE device model. MMIO and CPU registers share one trace bank.
//! Synthetic instruction events exercise selection and pause/resume logic.
#![forbid(unsafe_code)]

use arm_sysreg::{ID_AA64DFR0_EL1, trace::TRFCR_EL1};
use arm_sysreg_model::{Exchange, ISB, TSB, WRITE};
use coresight_etm::regs::MAP;
use coresight_etm::regs::{
    ETE, ETMV4, IDLE, PMSTABLE, TRCACVR, TRCCIDCCTLR0, TRCCIDCVR, TRCIDR0, TRCIDR5, TRCOSLSR,
    TRCPDCR, TRCPRGCTLR, TRCSSCSR, TRCSTATR,
};
use coresight_model::Management;
use hw::{Reg, amba::AmbaId, regmap::RegInfo};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

mod sample;
pub use sample::{Instruction, Level, Sample};

/// Offset of the simulated CPU instruction exchange.
pub const CPU: usize = 0x1000;
/// Combined audit map including CPU operations.
pub static AUDIT: [RegInfo; MAP.len() + arm_sysreg_model::MAP.len()] = {
    let mut result = [MAP[0]; MAP.len() + arm_sysreg_model::MAP.len()];
    let mut i = 0;
    while i < result.len() {
        if i < MAP.len() {
            result[i] = MAP[i];
        } else {
            let mut r = arm_sysreg_model::MAP[i - MAP.len()];
            r.offset += CPU;
            result[i] = r;
        }
        i += 1;
    }
    result
};

/// Trace hardware and initial CPU state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Identity, software lock and authorization.
    pub management: coresight_model::ModelConfig,
    /// Identification registers zero through five.
    pub id: [u32; 6],
    /// CPU debug feature register.
    pub dfr: u64,
    /// Initial trace filter.
    pub filter: u64,
    /// OS lock state.
    pub os_lock: u32,
    /// Initial power request.
    pub power: u32,
    /// Initially tracing.
    pub busy: bool,
    /// Reads before status converges.
    pub delay: u8,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            management: coresight_model::ModelConfig {
                pid: AmbaId(0x000b_b95d),
                arch: ETMV4 | (4 << 16),
                kind: 0x13,
                ..Default::default()
            },
            id: [
                0x0600_0ee0,
                0x440,
                4 << 5 | 2 << 10,
                0x9d7f_0004,
                0x2223_2004,
                0x46c7_0810,
            ],
            dfr: 0x10 | (1 << 40),
            filter: 0,
            os_lock: 0,
            power: 0,
            busy: false,
            delay: 1,
        }
    }
}
impl ModelConfig {
    /// ETE with system register access and a dedicated local buffer.
    #[must_use]
    pub fn ete() -> Self {
        let mut cfg = Self::default();
        cfg.management.arch = ETE;
        cfg.management.lock = false;
        cfg.id[1] = 0x500;
        cfg.id[3] &= !(7 << 28);
        cfg.id[5] &= !(63 << 16);
        cfg
    }
}

/// Faults and externally initiated changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Shared claim or lock behavior.
    Management(coresight_model::Fault),
    /// Drop the next write to this logical register.
    Ignore(usize),
    /// Trap the next matching CPU operation (encoding plus exchange flags).
    Trap(u32),
    /// Hold the status register at this value until cleared.
    Status(Option<u32>),
    /// Replace identification data between power cycles.
    Identity([u32; 6]),
    /// Simulate counters lost in a power collapse.
    Reset,
}

/// One CPU trace bank.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    block: Management,
    port: Exchange,
    words: [u32; 1024],
    filter: u64,
    ignored: Option<usize>,
    trap: Option<u32>,
    status: Option<u32>,
    delay: u8,
    isb: u64,
    tsb: u64,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create a quiescent or pre-owned component.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut model = Self {
            presence: Presence::new(CPU + 16),
            cfg,
            block: Management::new(cfg.management),
            port: Exchange::default(),
            words: [0; 1024],
            filter: cfg.filter,
            ignored: None,
            trap: None,
            status: None,
            delay: 0,
            isb: 0,
            tsb: 0,
        };
        model.reset();
        model
    }
    fn reset(&mut self) {
        self.words.fill(0);
        self.words[TRCIDR0.offset / 4..=TRCIDR5.offset / 4].copy_from_slice(&self.cfg.id);
        self.words[TRCOSLSR.offset / 4] = self.cfg.os_lock;
        self.words[TRCPDCR.offset / 4] = self.cfg.power;
        self.words[TRCPRGCTLR.offset / 4] = u32::from(self.cfg.busy);
        self.words[TRCSTATR.offset / 4] = if self.cfg.busy { 0 } else { IDLE | PMSTABLE };
        self.words[TRCSSCSR.offset / 4..TRCSSCSR.offset / 4 + 8].fill(8);
        self.filter = self.cfg.filter;
        self.delay = 0;
    }
    /// Initial hardware descriptors.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// CPU barriers executed (ISB, TSB).
    pub const fn barriers(&self) -> (u64, u64) {
        (self.isb, self.tsb)
    }
    /// Current CPU trace filter.
    pub const fn filter(&self) -> u64 {
        self.filter
    }
    /// Shared identity and claims.
    pub const fn management(&self) -> &Management {
        &self.block
    }
    /// Inspect a trace control register.
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.words[r.offset / 4]
    }
    /// Inspect a comparator or attribute.
    pub fn wide(&self, r: Reg<u64>) -> u64 {
        let index = r.offset / 4;
        u64::from(self.words[index]) | u64::from(self.words[index + 1]) << 32
    }
    /// Inject a one-shot fault or a hardware state change.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Management(f) => self.block.inject(f),
            Fault::Ignore(o) => self.ignored = Some(o),
            Fault::Trap(cmd) => self.trap = Some(cmd),
            Fault::Status(status) => self.status = status,
            Fault::Identity(id) => {
                self.words[TRCIDR0.offset / 4..=TRCIDR5.offset / 4].copy_from_slice(&id);
            }
            Fault::Reset => {
                self.block.reset();
                self.reset();
            }
        }
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn get(&mut self, o: usize) -> u32 {
        if let Some(v) = self.block.read(o) {
            return v;
        }
        if o == TRCSTATR.offset {
            if let Some(v) = self.status {
                return v;
            }
            if self.delay > 0 {
                self.delay -= 1;
            } else {
                self.words[o / 4] = if self.word(TRCPRGCTLR) & 1 == 0 {
                    IDLE | PMSTABLE
                } else {
                    0
                };
            }
        }
        self.words[o / 4]
    }
    fn set(&mut self, o: usize, v: u32) {
        if self.ignored == Some(o) {
            self.ignored = None;
            return;
        }
        if self.block.write(o, v)
            || (TRCIDR0.offset..=TRCIDR5.offset).contains(&o)
            || o == TRCOSLSR.offset
            || o == TRCSTATR.offset
        {
            return;
        }
        if o == TRCPRGCTLR.offset {
            self.delay = self.cfg.delay;
        } else if self.word(TRCPRGCTLR) & 1 != 0 {
            return;
        }
        self.words[o / 4] = v;
    }
    /// Share the source's CPU feature and filter registers with a
    /// second CPU-local unit in a composite model.
    pub fn instruction(&mut self, cmd: u32, io: &mut Exchange) {
        core::mem::swap(&mut self.port, io);
        self.execute(cmd);
        core::mem::swap(&mut self.port, io);
    }
    fn execute(&mut self, cmd: u32) {
        if self.trap == Some(cmd) {
            self.trap = None;
            self.port.status = 1;
            return;
        }
        let code = cmd as u16;
        let write = cmd & WRITE != 0;
        match code {
            _ if cmd == ISB => self.isb += 1,
            _ if cmd == TSB => self.tsb += 1,
            _ if !write && code == ID_AA64DFR0_EL1.encoding() => self.port.data = self.cfg.dfr,
            _ if code == TRFCR_EL1.encoding() && (self.cfg.dfr >> 40) & 15 == 1 => {
                if write {
                    self.filter = self.port.data;
                } else {
                    self.port.data = self.filter;
                }
            }
            _ if code & 0xf800 == 0x8800 && (self.cfg.dfr >> 4) & 15 == 1 => {
                let index = ((code >> 7) & 7) << 7 | ((code & 7) << 4) | ((code >> 3) & 15);
                let o = usize::from(index) * 4;
                let wide = (TRCACVR.offset..0x500).contains(&o)
                    || (TRCCIDCVR.offset..TRCCIDCCTLR0.offset).contains(&o);
                if write {
                    self.set(o, self.port.data as u32);
                    if wide {
                        self.set(o + 4, (self.port.data >> 32) as u32);
                    }
                } else {
                    self.port.data = u64::from(self.get(o));
                    if wide {
                        self.port.data |= u64::from(self.get(o + 4)) << 32;
                    }
                }
            }
            _ => self.port.status = 2,
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o >= CPU {
            self.port.read(o - CPU)
        } else {
            self.get(o)
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if o < CPU {
            self.set(o, v);
        } else if let Some(cmd) = self.port.write(o - CPU, v) {
            self.execute(cmd);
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
        false
    }
}
