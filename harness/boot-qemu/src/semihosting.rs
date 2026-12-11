//! Arm semihosting, used only to make QEMU exit with a status code.
//!
//! `hlt #0xf000` is the AArch64 semihosting trap. With
//! `-semihosting-config enable=on,target=native`, QEMU services `SYS_EXIT`
//! (0x18) by terminating with the subcode from the parameter block as its
//! process exit status, which is what lets a shell script tell PASS from
//! FAIL. Without semihosting enabled the instruction is UNDEFINED and we
//! land in the exception handler; the guard below stops that recursing.

use core::arch::asm;
use core::sync::atomic::{AtomicBool, Ordering};

/// Semihosting operation number for `SYS_EXIT`.
const SYS_EXIT: u32 = 0x18;
/// `ADP_Stopped_ApplicationExit`: the "normal exit" reason code.
const ADP_STOPPED_APPLICATION_EXIT: u64 = 0x20026;

/// Exit status for a run where every scenario passed or was skipped.
pub const EXIT_PASS: u32 = 0;
/// Exit status for a run with at least one failed scenario, or a panic.
pub const EXIT_FAIL: u32 = 1;
/// Exit status when the CPU took an exception.
pub const EXIT_EXCEPTION: u32 = 2;

static EXITING: AtomicBool = AtomicBool::new(false);

/// Terminate QEMU with `code` as its exit status. Never returns; if
/// semihosting is unavailable the core parks in `wfe`.
pub fn exit(code: u32) -> ! {
    if !EXITING.swap(true, Ordering::SeqCst) {
        let block: [u64; 2] = [ADP_STOPPED_APPLICATION_EXIT, u64::from(code)];
        // SAFETY: a semihosting call with a valid, live parameter block. The
        // host either terminates the machine or raises an UNDEFINED
        // exception; neither touches memory we own.
        unsafe {
            asm!(
                "hlt #0xf000",
                in("w0") SYS_EXIT,
                in("x1") block.as_ptr(),
                options(nostack, readonly),
            );
        }
    }
    loop {
        // SAFETY: `wfe` has no side effects beyond waiting for an event.
        unsafe { asm!("wfe", options(nomem, nostack)) };
    }
}
