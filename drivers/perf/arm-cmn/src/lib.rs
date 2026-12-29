//! # halos-arm-cmn
//!
//! Arm CI-700 coherent interconnect performance monitor. Discovers the
//! mesh through the configuration node and counts cycles, node events,
//! and flits matching a watchpoint. linux: drivers/perf/arm-cmn.c.
//!
//! ## Layers
//!
//! [mesh] walks child tables. [wire] describes selectors and packed
//! counters. [ctrl] owns local and global reservations. [irq] captures
//! overflow status. [Controller] also implements [perf::Counters] for
//! unfiltered class-wide events.
//!
//! ## Who owns what
//!
//! Supply a powered MMIO aperture, exclusive access to its debug and
//! trace PMU, and storage for a fixed number of nodes, trace monitors
//! and measurements. No interrupts, CPU placement or pins are assumed.
//!
//! ## Concurrency contract
//!
//! Use one mutable owner per mesh. Interrupt entry can acknowledge one
//! or all domains through [IrqHandle]. Serialize service with counter
//! changes. Mask and drain the interrupt before a change of ownership.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [Controller::new] | arm_cmn_probe |
//! | Discover | [Controller::start] | arm_cmn_discover, arm_cmn_init_dtcs |
//! | Configure | [Controller::reserve] | arm_cmn_event_add, arm_cmn_event_start |
//! | Sample | [Controller::read] | arm_cmn_event_read |
//! | Overflow | [IrqHandle::take_irq], [Controller::on_irq] | arm_cmn_handle_irq |
//! | Handoff | [Controller::pause], [Controller::resume] | arm_cmn_pmu_disable, arm_cmn_pmu_enable |
//! | Release | [Controller::release] | arm_cmn_event_del |
//! | Stop | [Controller::stop] | arm_cmn_remove |
//! | Recover | Stop then start after restoring power | arm_cmn_probe |
//!
//! ## Wiring it into a kernel
//!
//! Register overflow handlers before enabling the parent interrupt.
//! Pause across a set of reservations for a common start time. Sample
//! at least once per global rollover, or service overflows inside the
//! remaining half period. Pause retains hardware state and requires
//! power. Stop before power loss and open fresh events on restart.
#![no_std]
#![forbid(unsafe_code)]
mod allocation;
pub mod ctrl;
pub mod error;
pub mod irq;
pub mod mesh;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use allocation::Id;
pub use arm_ci::{Kind, NodeInfo};
pub use ctrl::{Config, Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use irq::{Irq, IrqHandle};
pub use mesh::{Detected, Node};
pub use wire::{Direction, Event, Selector, Watchpoint};
/// Diagnostic name.
pub const DEVICE: &str = "arm-cmn";
