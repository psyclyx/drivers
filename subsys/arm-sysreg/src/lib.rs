//! AArch64 system register transport for processor-local devices.
//!
//! The host executes each sequence on one CPU, enforces register
//! ownership and converts traps to transport errors. An all-ones
//! counter, syndrome, address or payload can be valid.
//! Encodings follow Linux arch/arm64/include/asm/sysreg.h.
#![no_std]
#![forbid(unsafe_code)]
pub mod midr;
pub mod trace;
/// Diagnostic name.
pub const DEVICE: &str = "arm-sysreg";

/// Architectural debug feature register. Shared by PMUs and trace units.
pub const ID_AA64DFR0_EL1: Register = Register::s3(0, 0, 5, 0).unwrap();

/// MRS/MSR system register identifier in instruction bits 20 to 5.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Register(u16);
impl Register {
    /// Encode an S3 system register. Reject a field that spills into
    /// another field before any instruction is issued.
    #[inline]
    #[must_use]
    pub const fn s3(op1: u16, crn: u16, crm: u16, op2: u16) -> Option<Self> {
        Self::fields(3, op1, crn, crm, op2)
    }
    /// Encode an S2 system register, including the CPU trace registers.
    #[inline]
    #[must_use]
    pub const fn s2(op1: u16, crn: u16, crm: u16, op2: u16) -> Option<Self> {
        Self::fields(2, op1, crn, crm, op2)
    }
    const fn fields(op0: u16, op1: u16, crn: u16, crm: u16, op2: u16) -> Option<Self> {
        if op1 > 7 || crn > 15 || crm > 15 || op2 > 7 {
            return None;
        }
        Some(Self(op0 << 14 | op1 << 11 | crn << 7 | crm << 3 | op2))
    }
    /// Packed op0, op1, CRn, CRm and op2.
    #[inline]
    #[must_use]
    pub const fn encoding(self) -> u16 {
        self.0
    }
}
use hw::error::BusError;
/// A system register transport. All-ones data is valid as payload.
/// Report loss of access through the transport error.
pub trait Access {
    /// Unavailable bank or trap.
    type Error: BusError;
    /// Read a system register.
    fn read(&self, reg: Register) -> core::result::Result<u64, Self::Error>;
    /// Write one register.
    fn write(&self, reg: Register, value: u64) -> core::result::Result<(), Self::Error>;
    /// Instruction synchronization barrier.
    fn isb(&self) -> core::result::Result<(), Self::Error>;
}

/// Access on a processor supporting the RAS error synchronization
/// barrier. The caller implements ESB as HINT #16.
pub trait ErrorSync: Access {
    /// Synchronize pending system errors before inspecting error records.
    fn esb(&self) -> core::result::Result<(), Self::Error>;
}

/// Processor-local trace synchronization. The host implements TSB CSYNC,
/// including any required repeat on affected cores.
pub trait TraceSync: Access {
    /// Complete preceding trace generation.
    fn tsb_csync(&self) -> core::result::Result<(), Self::Error>;
}
#[cfg(kani)]
mod proofs;
