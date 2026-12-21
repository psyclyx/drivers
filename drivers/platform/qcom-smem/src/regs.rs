//! linux: qcom_hwspinlock.c. Map only the selected TCSR slot using
//! the platform-provided offset and stride. Releasing publishes memory.
hw::regs! {
/// Single hardware mutex.
pub map TCSR{
/// Write a nonzero host ID to claim and zero to release.
OWNER:u32=0;
}
}
