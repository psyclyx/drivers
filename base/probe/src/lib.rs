//! # halos-probe (`probe`)
//!
//! Observation for every driver in this workspace without any driver
//! code: wrap an effect, get records; run pure analysers over them.
//!
//! * **Adapters** ([`Traced`], [`TracedDma`], [`TracedHal`]) wrap the `hw`
//!   effect traits (`Mmio` and `PortIo`, `DmaBuffer`, `Hal`) and emit one
//!   [`Record`] per access, fence, DMA access or sync, sleep, event and log
//!   line into a caller-chosen [`Sink`]. Wrapping is a type change where
//!   the embedder constructs the driver; nothing changes anywhere else, and
//!   without wrapping there is no code at all.
//! * **Sinks**: [`CellRing`] (the last `N` records, one context, no
//!   locking), [`Tally`] (per-register read/write counts for a whole run,
//!   no trace kept), [`LogSink`] (each record through the caller's logger),
//!   a tuple of two sinks, or the caller's own.
//! * **Analysers** are pure functions over `&[T: AsRecord]`, run in a test,
//!   a kernel debug shell, or offline over a captured ring:
//!   [`audit::fences`] and [`audit::sync`] (memory ordering and cache
//!   maintenance), [`decode::with`] (register names and fields from a
//!   driver's `hw::regs!` map), [`metrics::Counters`], and [`query`] (the
//!   register-order assertions scenario tests use, now also for real
//!   captures).
//! * **Fault injection** ([`fault`]): [`Faulty`] applies a [`Plan`]
//!   (surprise removal, stuck bits, dropped writes, a flipped bit) to any
//!   register block; [`FaultyHal`] makes the clock jump and sleeps return
//!   early.
//!
//! `hw` itself emits the structured events (every bounded wait, every
//! lifecycle transition, every ignored failure) through `Diag::event`;
//! [`TracedHal`] turns them on and records them.
//!
//! ## Debugging a driver on real hardware
//!
//! ```
//! use hw::{ArrayMmio, Mmio};
//! use probe::{CellRing, Stamped, Traced, audit, decode};
//! # let bar0 = ArrayMmio::<64>::new();   // the kernel's mapping of the BAR
//! # static NVME: hw::RegMap = &[];        // the driver's `hw::regs!` map: `nvme::regs::NVME`
//!
//! // One ring per device context, e.g. in the device's private data.
//! let ring = CellRing::<256>::new();
//! let mmio = Traced::new(&bar0, "nvme0", &ring);   // instead of `&bar0`
//! // ... hand `mmio` to the driver; on a timeout or error:
//! # mmio.write32(0x14, 1);
//! let mut buf = [Stamped::EMPTY; 256];
//! let trace = ring.snapshot(&mut buf);
//! let dump = decode::with(NVME).trace(trace);      // `Display`: one line per access
//! # let _ = dump;
//! for finding in audit::fences(trace, NVME) {
//!     // log `finding` and `decode::with(NVME).span(trace, finding.dma, finding.write)`
//! #   let _ = finding;
//! }
//! ```
//!
//! ## Auditing a driver
//!
//! Every driver crate has a `tests/audit.rs` that runs its bring-up and a
//! round of real work on its model under `sim`, then asserts
//! [`audit::fences`] and [`audit::sync`] find nothing against the crate's
//! `hw::regs!` map (`nvme::regs::NVME`), and that a [`Faulty`] register
//! block with `GoneAfter { accesses: k }`, for every `k` an attach and
//! bring-up make, ends in `Kind::Gone` (or `Ok`) without a panic or a hang.
//! A finding is fixed in the driver; the test is its regression test. The
//! README's "Auditing your driver" has the recipe; `tests/nvme_audit.rs`
//! is the minimal form.
//!
//! `no_std`, no allocation, no `unsafe`; `Cell` only (in [`CellRing`],
//! [`Tally`] and the fault adapters), so nothing here is `Sync`: one ring
//! and one wrapper per context.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

pub mod audit;
pub mod decode;
pub mod fault;
pub mod metrics;
pub mod query;
pub mod record;
pub mod sink;
pub mod traced;

#[cfg(kani)]
mod proofs;

/// The device name [`LogSink`] logs under.
pub const DEVICE: &str = "probe";

pub use fault::{Faulty, FaultyConfig, FaultyHal, Plan, Removal};
pub use record::{AsRecord, Dir, Dma, DmaOp, Io, Record, Stamped, Tag};
pub use sink::{CellRing, LogSink, RegCount, Sink, Tally};
pub use traced::{NoClock, Traced, TracedConfig, TracedDma, TracedHal};
