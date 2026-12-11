//! The TSC as a nanosecond clock, calibrated once at boot.
//!
//! `rdtsc` counts at a rate nothing tells us directly, so [`calibrate`]
//! measures it against a reference whose rate is known: the HPET main
//! counter (its period is in the capabilities register; Linux
//! `hpet_enable()`), or if there is no HPET the 8254 PIT channel 2 in
//! one-shot mode (Linux `pit_calibrate_tsc()`). The result lives in a
//! static so [`now_ns`] is a plain `fn` for `BusyWaitHal::new`.
//!
//! Register offsets follow `arch/x86/include/asm/hpet.h` and
//! `include/linux/i8253.h`.

use core::arch::asm;
use core::sync::atomic::{AtomicU64, Ordering};

use hal_baremetal::{VolatileMmio, X86PortIo};
use pure_hw::{Mmio, PortIo, Reg};

/// Where the HPET lives on q35 (`HPET_DEFAULT_BASE`, QEMU `hw/timer/hpet.c`).
pub const HPET_BASE: usize = 0xfed0_0000;
const HPET_LEN: usize = 0x400;
/// `HPET_ID`: general capabilities, period in femtoseconds in bits 63:32.
const HPET_CAP: Reg<u64> = Reg::new(0x000);
/// `HPET_CFG`.
const HPET_CFG: Reg<u64> = Reg::new(0x010);
/// `HPET_CFG_ENABLE`.
const HPET_CFG_ENABLE: u64 = 1;
/// `HPET_COUNTER`.
const HPET_COUNTER: Reg<u64> = Reg::new(0x0f0);

/// `PIT_CH2`, `PIT_MODE`, the NMI status/control port with the gate.
const PIT_CH2: u16 = 0x42;
const PIT_MODE: u16 = 0x43;
const NMI_SC: u16 = 0x61;
/// `PIT_TICK_RATE`.
const PIT_TICK_RATE: u64 = 1_193_182;

/// How long to calibrate for.
const CAL_MS: u64 = 50;

/// Which reference the calibration used.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reference {
    /// HPET main counter with the given period in femtoseconds.
    Hpet {
        /// `HPET_ID` bits 63:32.
        period_fs: u32,
    },
    /// 8254 channel 2 at 1.193182 MHz.
    Pit,
}

static TSC_HZ: AtomicU64 = AtomicU64::new(0);

/// Raw TSC. `lfence` keeps the read from being reordered before earlier
/// loads on an out-of-order core (Linux `rdtsc_ordered()`).
#[inline]
pub fn ticks() -> u64 {
    let lo: u32;
    let hi: u32;
    // SAFETY: rdtsc has no side effects and is permitted at CPL 0.
    unsafe {
        asm!("lfence", "rdtsc", out("eax") lo, out("edx") hi, options(nomem, nostack, preserves_flags));
    }
    (u64::from(hi) << 32) | u64::from(lo)
}

/// Calibrated TSC frequency in Hz (zero before [`calibrate`]).
pub fn frequency_hz() -> u64 {
    TSC_HZ.load(Ordering::Relaxed)
}

/// Monotonic nanoseconds since boot. The 128-bit intermediate means no
/// overflow for any realistic frequency or uptime.
pub fn now_ns() -> u64 {
    let f = frequency_hz().max(1);
    (u128::from(ticks()) * 1_000_000_000 / u128::from(f)) as u64
}

/// Measure the TSC rate and store it. Returns the reference used.
pub fn calibrate() -> Reference {
    // SAFETY: the HPET block is at this address on every q35, mapped
    // uncached by the boot page tables, and touched only here.
    let hpet = unsafe { VolatileMmio::new(HPET_BASE as *mut u8, HPET_LEN) };
    let cap = hpet.read(HPET_CAP);
    let period_fs = (cap >> 32) as u32;
    // A sane period is 1e5..1e8 fs (10 GHz..10 MHz); 0 or all ones means no HPET.
    if (100_000..=100_000_000).contains(&period_fs) {
        let hz = calibrate_hpet(&hpet, period_fs);
        TSC_HZ.store(hz, Ordering::Relaxed);
        Reference::Hpet { period_fs }
    } else {
        let hz = calibrate_pit();
        TSC_HZ.store(hz, Ordering::Relaxed);
        Reference::Pit
    }
}

/// TSC ticks per second measured over `CAL_MS` of HPET main counter.
fn calibrate_hpet(hpet: &VolatileMmio, period_fs: u32) -> u64 {
    let cfg = hpet.read(HPET_CFG);
    if cfg & HPET_CFG_ENABLE == 0 {
        hpet.write(HPET_CFG, cfg | HPET_CFG_ENABLE);
    }
    // Counter ticks in CAL_MS: CAL_MS * 1e12 fs / period.
    let span = (CAL_MS * 1_000_000_000_000) / u64::from(period_fs);
    let c0 = hpet.read(HPET_COUNTER);
    let t0 = ticks();
    let mut c1 = c0;
    while c1.wrapping_sub(c0) < span {
        core::hint::spin_loop();
        c1 = hpet.read(HPET_COUNTER);
    }
    let t1 = ticks();
    let elapsed_fs = u128::from(c1.wrapping_sub(c0)) * u128::from(period_fs);
    (u128::from(t1 - t0) * 1_000_000_000_000_000 / elapsed_fs) as u64
}

/// `pit_calibrate_tsc()`: channel 2, mode 0, gate from port 0x61, count
/// for `CAL_MS`, wait for OUT to go high.
fn calibrate_pit() -> u64 {
    // SAFETY: ring 0; the PIT and port 0x61 are touched only here at boot.
    let io = unsafe { X86PortIo::new() };
    // Gate high, speaker off.
    io.outb(NMI_SC, (io.inb(NMI_SC) & !0x02) | 0x01);
    // Channel 2, access lobyte/hibyte, mode 0 (interrupt on terminal count), binary.
    io.outb(PIT_MODE, 0xb0);
    let latch = (PIT_TICK_RATE * CAL_MS / 1000) as u16;
    io.outb(PIT_CH2, latch as u8);
    io.outb(PIT_CH2, (latch >> 8) as u8);
    let t0 = ticks();
    while io.inb(NMI_SC) & 0x20 == 0 {
        core::hint::spin_loop();
    }
    let t1 = ticks();
    (t1 - t0) * PIT_TICK_RATE / u64::from(latch)
}
