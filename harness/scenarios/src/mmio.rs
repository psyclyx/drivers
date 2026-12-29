//! The scenarios' register blocks, counted.
//!
//! Every register block a scenario hands a driver is a [`Mapped`]: a
//! `VolatileMmio` inside a [`probe::Traced`](halos::pure::drivers::probe::Traced) whose sink is the run's one
//! [`probe::Tally`](halos::pure::drivers::probe::Tally) ([`REGS`]), tagged with the device's name
//! ([`bus::bar`](crate::bus::bar) picks it from the function's id; a
//! platform block names it at [`map`]). On x86 every port window goes
//! through [`Ports`] ([`Ctx::ports_for`](crate::Ctx::ports_for)) the same
//! way. [`crate::metrics::summary`] prints, per device, its register reads
//! and writes over the whole run and its busiest registers.
//!
//! The ECAM (configuration space), the consoles and the clock calibration
//! are not counted: they are the harness's, not a scenario's.
//!
//! Cost: one table bump per access (FNV over the tag and offset, usually
//! one probe, two `Cell` copies), nanoseconds against the microseconds a
//! trapped MMIO access costs under QEMU. Observation only.

use hal_baremetal::VolatileMmio;
use halos::pure::drivers::hw::Instant;
use halos::pure::drivers::probe::{Record, Sink, Tally, Traced};

/// Distinct `(device, register)` pairs kept; accesses to more are
/// counted as untracked and reported.
pub const REG_SLOTS: usize = 2048;

/// The run's register counts.
pub struct RegTally(Tally<REG_SLOTS>);

// SAFETY: the harness runs on one CPU and every counted access happens on
// the scenario context: the interrupt stubs (apic.rs, the boot crates'
// vectors) touch no counted block. `Tally` only copies values in and out
// of its `Cell`s, never holding a reference across a call.
unsafe impl Sync for RegTally {}

/// The one table every [`Mapped`] and [`Ports`] records into.
pub static REGS: RegTally = RegTally(Tally::new());

impl RegTally {
    /// The counts so far.
    pub fn tally(&self) -> &Tally<REG_SLOTS> {
        &self.0
    }
}

impl Sink for RegTally {
    #[inline]
    fn record(&self, at: Instant, r: &Record) {
        self.0.record(at, r);
    }
}

/// A register block as the scenarios hand it to drivers: counted.
pub type Mapped = Traced<VolatileMmio, &'static RegTally>;

/// Count `regs`' accesses under `tag` (the driver's `DEVICE` name, so the
/// summary lines up with its waits).
pub const fn counted(tag: &'static str, regs: VolatileMmio) -> Mapped {
    Traced::new(regs, tag, &REGS)
}

/// The I/O port space as the x86 scenarios hand it to drivers: counted
/// under the device's tag, by absolute port number.
#[cfg(target_arch = "x86_64")]
pub type Ports = Traced<hal_baremetal::X86PortIo, &'static RegTally>;

/// Map the register block of `len` bytes at `base`, counted under `tag`.
///
/// # Safety
///
/// As [`VolatileMmio::new`]: `base..base + len` is a device's register
/// block, mapped as device memory, and not accessed through any other
/// path while the result lives.
pub const unsafe fn map(tag: &'static str, base: *mut u8, len: usize) -> Mapped {
    // SAFETY: forwarded from our own contract.
    counted(tag, unsafe { VolatileMmio::new(base, len) })
}
