//! # pure-nvme
//!
//! A pure, verified, `no_std` NVMe over PCIe host driver: the hardware
//! knowledge of Linux `drivers/nvme/host/pci.c` and `core.c`, without the
//! kernel. Every register layout, initialisation ordering, timeout, quirk
//! and recovery decision is taken from Linux (and the NVMe base
//! specification) and cited where it is used; nothing of Linux's structure
//! (blk-mq, workqueues, IRQ plumbing, DMA pools) is.
//!
//! ## What a kernel implements, what it owns
//!
//! The caller implements three traits from `pure-hw`: [`Mmio`](pure_hw::Mmio)
//! over the controller's BAR0, [`DmaBuffer`](pure_hw::DmaBuffer) over memory
//! the device can reach, and [`Hal`](pure_hw::Hal) for the clock, sleeping,
//! barriers and logging. It owns:
//!
//! * one [`Controller`]: the register handle, the admin
//!   queue memory, the controller state machine and every control-path
//!   operation (`async fn`s whose only `Pending` is `Hal::sleep`);
//! * zero or more [`IoQueuePair`]s: each owns its SQ and
//!   CQ memory and a register handle for its doorbells, and is the unit of
//!   exclusive access on the data path (one per CPU, or whatever the
//!   caller's concurrency domain is);
//! * the command id space: the driver never allocates or interprets cids on
//!   the I/O path; the caller's request table does;
//! * all payload memory, PRP list memory and identify buffers, handed in
//!   as `DmaBuffer`s or `BusAddr`s per call.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. Every
//! mutation takes `&mut self`. The caller may:
//!
//! * drive the `Controller` from one task at a time (its `async fn`s hold
//!   `&mut self` across awaits, so the type system enforces this);
//! * use each `IoQueuePair` from one context at a time: typically the CPU
//!   that owns it submits and its IRQ handler (or poll loop) reaps, with the
//!   caller's own exclusion between the two (a spinlock, disabled
//!   interrupts, or a single-threaded executor);
//! * use different `IoQueuePair`s from different CPUs concurrently with no
//!   coordination: they share no state and touch disjoint doorbells.
//!
//! ## Wiring an interrupt handler
//!
//! * MSI-X vector `v` for I/O queue pair `q`: call
//!   `q.completions(&hal)` and drain it. Each item is a `(cid, status,
//!   result)`; dropping the iterator rings the CQ doorbell.
//! * The admin queue's vector (0): call
//!   [`Controller::poll_admin`](ctrl::Controller::poll_admin). It returns
//!   any Asynchronous Event that arrived; completions of synchronous admin
//!   commands are consumed by the awaiting control-path future instead, so
//!   with interrupts the handler's job is to wake that future (by making
//!   the `Hal::sleep` it is in return early).
//! * Shared/pin/MSI interrupts: check [`IoQueuePair::has_completions`](io::IoQueuePair::has_completions)
//!   on each queue (Linux `nvme_irq_check()`) and use [`io::mask_vector`]
//!   / [`io::unmask_vector`] if the platform needs the line masked while
//!   processing.
//!
//! ## Bring-up sequence (what Linux `nvme_reset_work()` does)
//!
//! 1. `Controller::new` with BAR0, admin queue memory, and a
//!    [`Config`] carrying the PCI id's quirks
//!    ([`quirks::pci_quirks`]).
//! 2. `enable().await`: disable, program the admin queue, enable, wait for
//!    ready.
//! 3. `identify_controller(buf).await`: fills the identity, applies
//!    identify-keyed quirks ([`quirks::identify_quirks`]).
//! 4. `set_io_queue_count(n).await`: negotiate queue pairs.
//! 5. `configure_async_events().await`: enable AEN and post one AER.
//! 6. For each pair: `IoQueuePair::new(..., &ctrl.geometry())`, then
//!    `create_io_queue_pair(&mut pair, Some(vector)).await`.
//! 7. `identify_namespace(nsid, buf).await` for each namespace of interest.
//! 8. On the data path: build commands with [`wire::nvm`], data pointers
//!    with [`prp`], then `pair.submit(&hal, &cmd)` and `pair.completions(&hal)`.
//! 9. On `CSTS.CFS` or a timeout: [`Controller::needs_reset`](ctrl::Controller::needs_reset),
//!    then `pair.reset()` for every pair and back to step 2.
//! 10. To stop: `delete_io_queue_pair` for each pair, then `shutdown().await`.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | register map, `Reg` consts and `bitfield!` types |
//! | [`wire`] | SQE/CQE/identify/feature encode and decode, usable alone |
//! | [`prp`] | PRP list and SGL construction |
//! | [`queue`] | SQ and CQ ring state over `DmaBuffer` |
//! | [`ctrl`] | the async control path and controller state machine |
//! | [`io`] | the sync data path |
//! | [`quirks`] | Linux's quirk tables as data |
//! | [`error`] | the error type |

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod io;
pub mod prp;
pub mod queue;
pub mod quirks;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, Health, State};
pub use error::Error;
pub use io::{Completion, IoQueuePair, QueueGeometry};
pub use prp::{PageSize, Prps, Segment};
pub use quirks::{PciId, Quirks};
pub use wire::{Cqe, Sqe, Status};
