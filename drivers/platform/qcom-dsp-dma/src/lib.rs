//! # halos-qcom-dsp-dma
//!
//! Qualcomm SMMU data mappings for audio and FastRPC. See
//! techpack/audio/dsp/msm_audio_ion.c and drivers/char/adsprpc.c.
//!
//! ## Layers
//!
//! [`Window`] checks context tags and apertures. [`Controller`] owns
//! dedicated data pages across a chain of domain edits, TLB invalidations
//! and client handoffs. [`Port`] lends a translated [`hw::DmaBuffer`].
//!
//! ## Who owns what
//!
//! Supply an attached [`iommu::Domain`], its invalidation channel, reserved
//! IOVAs and pinned physical pages. The caller authorizes the stream,
//! selects the aperture, owns VM grants and quiesces every remote client.
//! Keep these objects live through all pending invalidations.
//!
//! ## Concurrency contract
//!
//! Serialize mapping changes. Different active tickets may be borrowed
//! together via [`Controller::ports`]. After interruption resume the same
//! operation or withdraw a partial map. Keep the channel pinned until its
//! in-flight request has been reconciled and can safely be repeated.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`], [`Controller::start`] | msm_audio_ion_probe, fastrpc_cb_probe |
//! | Prepare | [`Controller::reserve`] | dma_buf_attach |
//! | Install | [`Controller::map`] | dma_buf_map_attachment |
//! | Use | [`Controller::port`] | msm_audio_ion_get_phys, fastrpc_mmap_create |
//! | Retire | [`Controller::unmap`] | dma_buf_unmap_attachment |
//! | Release | [`Controller::take`], [`Controller::stop`] | dma_buf_detach |
//!
//! ## Wiring it into a kernel
//!
//! Use [`Window::audio`] and [`Port::tagged`] for AVS. With
//! [`Window::fastrpc`] use [`Port::iova`] and the matching client context
//! bank, or [`Port::tagged`] and a client using direct addresses. The DSPs
//! of SM8850 need [`Window::fastrpc_wide`] and a wide bank for that. Never
//! tag twice. Platforms without SMMU translation supply their original
//! bus buffers directly to the service clients.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-dsp-dma";
mod control;
pub mod error;
mod mapping;
#[cfg(kani)]
mod proofs;
pub use control::{Controller, Port, Slot, State, Ticket};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use mapping::{Mapping, Request, Window};
