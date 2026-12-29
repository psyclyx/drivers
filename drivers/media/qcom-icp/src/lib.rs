//! # halos-qcom-icp
//!
//! Host interface of the Qualcomm camera ICP v2.1 (`qcom,cam-icp_v2_1`), the
//! processor whose firmware runs the offline image pipelines. SM8850 has
//! two: ICP0 drives the IPE, ICP1 the OFE.
//!
//! ## Layers
//!
//! [`wire`] encodes commands and decodes messages, [`queue`] holds the
//! shared memory with its three rings, [`ctrl`] runs the handshake, the
//! sessions and power collapse, [`regs`] names the registers.
//!
//! ## Who owns what
//!
//! The controller owns the shared memory and every configuration and frame
//! buffer that the firmware may still read. Buffers come back in an
//! [`Event`]. What those buffers contain is an interface between the
//! firmware and the camera user space, opaque to the kernel and to this
//! crate. The firmware image is loaded, verified and started by the secure
//! world: drive that with `halos-qcom-pas`.
//!
//! ## Concurrency contract
//!
//! One owner calls [`Controller`]. A cloned [`IrqHandle`] runs in hard
//! interrupt context, and its results go to [`Controller::on_irq`] in
//! order. [`Controller::start`], [`Controller::settle`],
//! [`Controller::suspend`] and [`Controller::resume`] read the status
//! themselves: mask or synchronize the interrupt line around them.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | `cam_icp_v2_component_bind()` |
//! | Boot | [`Controller::start`] | `cam_hfi_init()`, `cam_icp_mgr_send_fw_init()` |
//! | Configure | [`Controller::configure`] | `cam_icp_mgr_send_memory_region_info()`, `hfi_cmd_ubwc_config_ext()` |
//! | Open | [`Controller::open`], [`Controller::set_io`] | `cam_icp_mgr_acquire_hw()` |
//! | Run | [`Controller::submit`], [`Controller::poll`] | `cam_icp_mgr_config_hw()`, `cam_icp_mgr_process_msg()` |
//! | Close | [`Controller::abort`], [`Controller::close`] | `cam_icp_mgr_release_ctx()` |
//! | Sleep | [`Controller::suspend`], [`Controller::resume`] | `cam_icp_mgr_send_pc_prep()`, `cam_hfi_resume()` |
//! | Recover | [`Controller::halted`] | `cam_icp_mgr_trigger_recovery()` |
//!
//! ## Wiring it into a kernel
//!
//! Vote bandwidth and power the camera domain, start the firmware through
//! the secure world, then `start`. Request `submit` per frame and hand
//! interrupts to `on_irq`, then drain `poll`.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "qcom-icp";

pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod queue;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, Event, Flight, Irq, IrqHandle, SessionId, State, Timeouts, Windows};
pub use error::{Error, Fault, Invalid, Result, Vocab, Wait};
pub use wire::{Class, Core, MemoryRegion, Op, Property, Region, Status};
