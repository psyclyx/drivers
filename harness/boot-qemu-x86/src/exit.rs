//! Making QEMU exit with a status code: the `isa-debug-exit` device.
//!
//! With `-device isa-debug-exit,iobase=0xf4,iosize=0x4`, a dword written to
//! port `0xf4` terminates QEMU with exit status `(value << 1) | 1`
//! (`hw/misc/debugexit.c`). We write 0x10 / 0x11 / 0x12 and
//! `scripts/qemu-run-x86.sh` maps QEMU's 33 / 35 / 37 back to PASS / FAIL /
//! EXCEPTION; small values are avoided because QEMU itself exits 1 when it
//! cannot start. A QEMU exit status of 0 means the guest never reached this
//! code (a triple fault under `-no-reboot`, for instance), which the script
//! reports as a failure.

use hal_baremetal::X86PortIo;
use halos::pure::drivers::hw::PortIo;

/// `isa-debug-exit` port.
const DEBUG_EXIT_PORT: u16 = 0xf4;

/// Exit status for a run where every scenario passed or was skipped
/// (QEMU exits 33). Not 0: QEMU would then exit 1, which is also what it
/// returns when it fails to start.
pub const EXIT_PASS: u32 = 0x10;
/// Exit status for a run with at least one failed scenario, or a panic
/// (QEMU exits 35).
pub const EXIT_FAIL: u32 = 0x11;
/// Exit status when the CPU took an exception (QEMU exits 37).
pub const EXIT_EXCEPTION: u32 = 0x12;

/// Terminate QEMU with `code` (as the script sees it). Never returns; if
/// the device is absent the CPU halts.
pub fn exit(code: u32) -> ! {
    // SAFETY: ring 0 with no other code touching port 0xf4; the device
    // terminates the machine on the write.
    let ports = unsafe { X86PortIo::new() };
    ports.outl(DEBUG_EXIT_PORT, code);
    loop {
        // SAFETY: `hlt` with interrupts disabled parks the CPU for good.
        unsafe { core::arch::asm!("hlt", options(nomem, nostack)) };
    }
}
