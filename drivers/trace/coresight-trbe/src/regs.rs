//! AArch64 buffer registers. linux: arch/arm64/include/asm/sysreg.h.
use arm_sysreg::Register;
/// Limit, modes and enable.
pub const TRBLIMITR_EL1: Register = Register::s3(0, 9, 11, 0).unwrap();
/// Write pointer.
pub const TRBPTR_EL1: Register = Register::s3(0, 9, 11, 1).unwrap();
/// Buffer base.
pub const TRBBASER_EL1: Register = Register::s3(0, 9, 11, 2).unwrap();
/// Syndrome and stop status.
pub const TRBSR_EL1: Register = Register::s3(0, 9, 11, 3).unwrap();
/// Memory attributes.
pub const TRBMAR_EL1: Register = Register::s3(0, 9, 11, 4).unwrap();
/// Trigger configuration.
pub const TRBTRG_EL1: Register = Register::s3(0, 9, 11, 6).unwrap();
/// Implementation features.
pub const TRBIDR_EL1: Register = Register::s3(0, 9, 11, 7).unwrap();
/// Base and limit addresses.
pub const ADDRESS: u64 = !0xfff;
/// Enable local buffer.
pub const ENABLE: u64 = 1;
/// Ignore external trigger.
pub const IGNORE: u64 = 3 << 3;
/// Disable virtual addressing.
pub const NVM: u64 = 1 << 5;
/// Fill mode selector.
pub const FILL_MODE: u64 = 3 << 1;
/// Owned by a higher level.
pub const PROG: u64 = 1 << 4;
/// Access and dirty flag update.
pub const FLAG: u64 = 1 << 5;
/// Pending interrupt.
pub const IRQ: u64 = 1 << 22;
/// Triggered.
pub const TRIGGER: u64 = 1 << 21;
/// Buffer wrapped.
pub const WRAP: u64 = 1 << 20;
/// Aborted.
pub const ABORT: u64 = 1 << 18;
/// Capture stopped.
pub const STOP: u64 = 1 << 17;
/// Stage-one translation fault.
pub const STAGE1: u64 = 36;
/// Stage-two translation fault.
pub const STAGE2: u64 = 37;
/// Filled stop class.
pub const FILLED: u64 = 1;
