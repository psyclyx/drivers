//! CPU-local Arm RAS selector, fault records and W1C status.
#![forbid(unsafe_code)]
use arm_ras::regs as r;
use arm_sysreg::Register;
use arm_sysreg_model::{ESB, Exchange, ISB, WRITE};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Initial hardware banks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Number of records.
    pub records: u16,
    /// Initial control value per bank.
    pub control: u64,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            records: 2,
            control: 0,
        }
    }
}
/// Simulated RAS register contents.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Record {
    /// ERXCTLR.
    pub control: u64,
    /// ERXSTATUS.
    pub status: u64,
    /// ERXADDR.
    pub address: u64,
    /// ERXMISC0 and ERXMISC1.
    pub misc: [u64; 2],
}

/// Model fault controls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Injection {
    /// Fail the next read of a register.
    RejectRead(Register),
    /// Fail the next write before applying it.
    RejectWrite(Register),
    /// Drop controls at CPU power down.
    PowerLoss,
    /// Lose the control frame.
    Gone,
}
/// Ordered register traffic, including synchronous traps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Operation {
    /// MRS.
    Read(u16),
    /// MSR.
    Write(u16, u64),
    /// Instruction synchronization.
    Isb,
    /// Error synchronization.
    Esb,
}
/// A selected bank becomes accessible only after an ISB.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    exchange: Exchange,
    fault: Option<Injection>,
    selected: Option<usize>,
    staged: Option<usize>,
    pending: Option<(usize, Record)>,
    /// Hardware error records with independent control words.
    pub records: Vec<Record>,
    /// Executed instructions in order.
    pub log: Vec<Operation>,
}
impl Model {
    /// Construct an independent bank for the selected CPU.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(16),
            cfg,
            exchange: Exchange::default(),
            fault: None,
            selected: None,
            staged: None,
            pending: None,
            records: vec![
                Record {
                    control: cfg.control,
                    ..Record::default()
                };
                usize::from(cfg.records)
            ],
            log: Vec::new(),
        }
    }
    /// Initial bank properties.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Disconnect.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Reject a specific access or simulate an idle transition.
    pub fn inject(&mut self, f: Injection) {
        match f {
            Injection::PowerLoss => {
                for record in &mut self.records {
                    record.control = 0;
                }
                self.selected = None;
                self.staged = None;
            }
            Injection::Gone => self.vanish(),
            other => self.fault = Some(other),
        }
    }
    /// Raise an error with the supplied syndrome, address and details.
    /// A second pending error sets the overflow indication.
    pub fn raise(&mut self, index: usize, status: u64, address: u64, misc: [u64; 2]) {
        let r = &mut self.records[index];
        let overflow = (r.status >> 30 & 1) << 27;
        r.status = status | overflow | (1 << 30);
        r.address = address;
        r.misc = misc;
    }
    /// Defer one hardware error until the next error barrier.
    pub fn defer(&mut self, index: usize, record: Record) {
        self.pending = Some((index, record));
    }
    fn register(&mut self, id: u16, write: bool) -> bool {
        let value = self.exchange.data;
        if id == r::ERRIDR_EL1.encoding() && !write {
            self.exchange.data = u64::from(self.cfg.records);
            return true;
        }
        if id == r::ERRSELR_EL1.encoding() && write {
            if value >= u64::from(self.cfg.records) {
                return false;
            }
            self.staged = Some(value as usize);
            self.selected = None;
            return true;
        }
        let Some(bank) = self.selected.and_then(|i| self.records.get_mut(i)) else {
            return false;
        };
        if id == r::ERXSTATUS_EL1.encoding() {
            if write {
                if value & (1 << 30) != 0 {
                    bank.status = 0;
                }
            } else {
                self.exchange.data = bank.status;
            }
            return true;
        }
        if id == r::ERXADDR_EL1.encoding() && !write && bank.status & (1 << 31) != 0 {
            self.exchange.data = bank.address;
            return true;
        }
        let reg = if id == r::ERXCTLR_EL1.encoding() {
            &mut bank.control
        } else if id == r::ERXMISC0_EL1.encoding() {
            &mut bank.misc[0]
        } else if id == r::ERXMISC1_EL1.encoding() {
            &mut bank.misc[1]
        } else {
            return false;
        };
        if write {
            *reg = value;
        } else {
            self.exchange.data = *reg;
        }
        true
    }
    fn execute(&mut self, cmd: u32) {
        match cmd {
            ESB => {
                self.log.push(Operation::Esb);
                if let Some((i, r)) = self.pending.take() {
                    self.raise(i, r.status, r.address, r.misc);
                }
            }
            ISB => {
                self.log.push(Operation::Isb);
                if let Some(next) = self.staged.take() {
                    self.selected = Some(next);
                }
            }
            _ => {
                let id = cmd as u16;
                let write = cmd & WRITE != 0;
                self.log.push(if write {
                    Operation::Write(id, self.exchange.data)
                } else {
                    Operation::Read(id)
                });
                if matches!(self.fault,Some(Injection::RejectRead(r)) if !write&&r.encoding()==id)
                    || matches!(self.fault,Some(Injection::RejectWrite(r)) if write&&r.encoding()==id)
                {
                    self.fault = None;
                    self.exchange.status = 1;
                } else if !self.register(id, write) {
                    self.exchange.status = 2;
                }
            }
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _cx: &mut Ctx, o: usize) -> u32 {
        self.exchange.read(o)
    }
    fn write_dword(&mut self, _cx: &mut Ctx, o: usize, v: u32) {
        if let Some(cmd) = self.exchange.write(o, v) {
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
        self.presence.is_present() && (self.records.iter().any(|r| r.status & (1 << 30) != 0))
    }
}
