//! What the hardware's exception codes mean to an embedder.

use crate::regs::{access_type, exception};
use gpu::{Access, Cause};

/// The cause behind an exception type, from any of the fault registers or
/// the firmware's `CS_FAULT` and `CS_FATAL`. `va` is the address reported
/// with it, if any.
#[must_use]
pub(crate) const fn cause(code: u8, va: u64, access: Access) -> Cause {
    match code {
        // Bad address, permission or attribute in the page tables.
        0xc0..=0xef => Cause::Translation { va, access },
        exception::GPU_BUS_FAULT..=exception::GPU_CACHEABILITY_FAULT => Cause::Bus,
        // The stream did not get what another group held.
        exception::CSF_RES_EVICTION_TIMEOUT => Cause::Hang,
        exception::CSF_FW_INTERNAL_ERROR | exception::CS_UNRECOVERABLE => Cause::Firmware,
        exception::INSTR_INVALID_PC..=exception::OOM => Cause::Execution,
        _ => Cause::Command,
    }
}

/// The access field of a fault status register.
#[must_use]
pub(crate) const fn access(field: u32) -> Access {
    match field {
        access_type::EXECUTE => Access::Execute,
        access_type::READ => Access::Read,
        access_type::WRITE => Access::Write,
        // An atomic reads and writes.
        _ => Access::Unknown,
    }
}
