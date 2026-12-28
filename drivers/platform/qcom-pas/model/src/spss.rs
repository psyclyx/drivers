//! The SP2SOC page of a secure processor.
use qcom_pas::spss::{CAUSE, CLEAR, MASK, READY, ROM, ROM_DONE, SP2SOC, STATUS};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Bytes of the register window.
pub const WINDOW: usize = 0x2000;

/// Latched signals behind a mask. Everything is masked out of reset.
pub struct SecureProcessor {
    presence: Presence,
    regs: BTreeMap<usize, u32>,
}
impl Default for SecureProcessor {
    fn default() -> Self {
        Self {
            presence: Presence::new(WINDOW),
            regs: BTreeMap::from([(MASK.offset, u32::MAX)]),
        }
    }
}
impl SecureProcessor {
    /// Raw register value.
    #[must_use]
    pub fn reg(&self, offset: usize) -> u32 {
        self.regs.get(&offset).copied().unwrap_or(0)
    }
    /// Set a register from the processor's side.
    pub fn set(&mut self, offset: usize, value: u32) {
        assert!(SP2SOC.iter().any(|r| r.offset <= offset));
        self.regs.insert(offset, value);
    }
    /// The boot ROM ends with this status.
    pub fn rom(&mut self, status: u32) {
        self.set(ROM.offset, status);
        self.set(STATUS.offset, self.reg(STATUS.offset) | ROM_DONE);
    }
    /// Software reports readiness, or an error with a nonzero cause.
    pub fn report(&mut self, cause: u32) {
        self.set(CAUSE.offset, cause);
        self.set(STATUS.offset, self.reg(STATUS.offset) | READY);
    }
}
impl DwordRegs for SecureProcessor {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.reg(o)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if o == CLEAR.offset {
            self.set(STATUS.offset, self.reg(STATUS.offset) & !v);
        } else if o == MASK.offset {
            self.set(o, v);
        } else {
            panic!("write to {o:#x}");
        }
    }
}
impl Device for SecureProcessor {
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
        self.reg(STATUS.offset) & !self.reg(MASK.offset) != 0
    }
}
