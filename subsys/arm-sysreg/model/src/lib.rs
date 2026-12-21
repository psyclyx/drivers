//! Simulated MRS, MSR and ISB exchanges. The MMIO port is a test
//! adapter. Real callers implement [Access] directly on system registers.
#![forbid(unsafe_code)]
use arm_sysreg::{Access, ErrorSync, Register, TraceSync};
use hw::{Kind, Mmio};
hw::regs! {
    /// Test register access port.
    pub map MAP {
        /// Least significant word.
        DATA_LO: u32 = 0x0, unordered;
        /// Most significant word.
        DATA_HI: u32 = 0x4, unordered;
        /// System register encoding and operation.
        EXECUTE: u32 = 0x8, unordered;
        /// Operation result.
        STATUS: u32 = 0xc, unordered;
    }
}
/// MSR operation.
pub const WRITE: u32 = 1 << 16;
/// Instruction barrier.
pub const ISB: u32 = 1 << 17;
/// System register proxy over an instrumentable model window.
#[derive(Clone)]
pub struct Port<M>(pub M);
impl<M: Mmio> Port<M> {
    fn status(&self) -> Result<(), Kind> {
        match self.0.read(STATUS) {
            0 => Ok(()),
            u32::MAX => Err(Kind::Gone),
            1 => Err(Kind::Device),
            _ => Err(Kind::Unsupported),
        }
    }
}
impl<M: Mmio> Access for Port<M> {
    type Error = Kind;
    fn read(&self, r: Register) -> Result<u64, Kind> {
        self.0.write(EXECUTE, u32::from(r.encoding()));
        let low = self.0.read(DATA_LO);
        let high = self.0.read(DATA_HI);
        self.status()?;
        Ok(u64::from(low) | u64::from(high) << 32)
    }
    fn write(&self, r: Register, data: u64) -> Result<(), Kind> {
        self.0.write(DATA_LO, data as u32);
        self.0.write(DATA_HI, (data >> 32) as u32);
        self.0.write(EXECUTE, u32::from(r.encoding()) | WRITE);
        self.status()
    }
    fn isb(&self) -> Result<(), Kind> {
        self.0.write(EXECUTE, ISB);
        self.status()
    }
}

/// Trace synchronization barrier.
pub const TSB: u32 = 1 << 19;
impl<M: Mmio> TraceSync for Port<M> {
    fn tsb_csync(&self) -> Result<(), Kind> {
        self.0.write(EXECUTE, TSB);
        self.status()
    }
}
/// Error synchronization barrier.
pub const ESB: u32 = 1 << 18;
impl<M: Mmio> ErrorSync for Port<M> {
    fn esb(&self) -> Result<(), Kind> {
        self.0.write(EXECUTE, ESB);
        self.status()
    }
}
/// Model-side data and status latches. The device executes a command
/// only on the EXECUTE write.
#[derive(Default, Debug)]
pub struct Exchange {
    /// Full-width argument or return register.
    pub data: u64,
    /// Zero for success, one for a fault, two for unsupported.
    pub status: u32,
}
impl Exchange {
    /// Read an instrumented port register.
    pub const fn read(&self, offset: usize) -> u32 {
        if offset == DATA_LO.offset {
            self.data as u32
        } else if offset == DATA_HI.offset {
            (self.data >> 32) as u32
        } else if offset == STATUS.offset {
            self.status
        } else {
            u32::MAX
        }
    }
    /// Latch a word and return any command for immediate execution.
    pub fn write(&mut self, offset: usize, value: u32) -> Option<u32> {
        if offset == DATA_LO.offset {
            self.data = (self.data & !0xffff_ffff) | u64::from(value);
        } else if offset == DATA_HI.offset {
            self.data = (self.data & 0xffff_ffff) | (u64::from(value) << 32);
        } else if offset == EXECUTE.offset {
            self.status = 0;
            return Some(value);
        }
        None
    }
}
