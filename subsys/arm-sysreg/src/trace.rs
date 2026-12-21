//! AArch64 self-hosted trace filter shared by sources and local sinks.
//! linux: arch/arm64/include/asm/sysreg.h, coresight-self-hosted-trace.h.
use crate::{Access, Register};
/// Trace filter control for the calling OS.
pub const TRFCR_EL1: Register = Register::s3(0, 1, 2, 1).unwrap();
/// Trace at nonsecure EL0.
pub const E0TRE: u64 = 1;
/// Trace at the host OS exception level.
pub const EX_TRE: u64 = 2;
/// Instructions covered by the self-hosted filter.
pub const ENABLES: u64 = EX_TRE | E0TRE;
/// Timestamp source field.
pub const TS_MASK: u64 = 3 << 5;
/// Physical count timestamp source.
pub const TS_PHYSICAL: u64 = 3 << 5;
/// Remove the trace enables, preserving timestamp selection and all
/// unrelated fields. linux: cpu_prohibit_trace.
#[must_use]
pub const fn paused(current: u64) -> u64 {
    current & !ENABLES
}
/// Change the filter and synchronize before proceeding. Retain the
/// previous control word in the owner until restoration succeeds.
pub fn write<A: Access + ?Sized>(port: &A, value: u64) -> core::result::Result<(), A::Error> {
    port.write(TRFCR_EL1, value)?;
    port.isb()
}
