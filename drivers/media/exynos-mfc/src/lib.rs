//! # halos-exynos-mfc
//!
//! Samsung Multi-Format Codec 16.6 firmware interface.
//!
//! ## Layers
//!
//! [`wire`] defines firmware commands, replies, capability bits and build
//! floors. [`nal`] describes the input and output queue entries. [`surface`]
//! and [`memory`] check raw picture and private codec layouts. [`encoder`],
//! [`params`] and [`picture`] handle sequence and frame controls. [`report`],
//! [`grain`] and [`hdr`] unpack results. [`session`] binds private memory
//! and a pair of [`video`] queues. [`Controller`] owns all hardware work.
//! Optional [`Route`] and [`CacheRoute`] support the local video port and
//! external SSMT partition routing. [`security`] handles firmware and
//! engine protection for an exclusive secure domain.
//!
//! ## Who owns what
//!
//! Supply disjoint 32-bit IOVAs, caller-authenticated firmware,
//! active power, clocks and bus votes. [`Buffers`] outlive the core and
//! [`Storage`] outlives the registered instance. [`Controller::session`]
//! exposes ticket operations on each port. Only ordinary DMA mappings
//! permit CPU reads or writes. Keep input, output, metadata and
//! reference mappings pinned until close or verified reset.
//!
//! Use [`Controller::new_protected`] with [`video::Protected`] leases for
//! a secure session. Pair [`Controller::start_protected`] with
//! [`Controller::stop_protected`] and verify all acknowledgements before
//! reclaiming the mappings. The secure path uses direct commands only.
//!
//! ## Concurrency contract
//!
//! Serialize owner calls. Use [`Controller::execute`] for a direct operation,
//! or pair [`Controller::submit`] with [`Controller::wait`]. For a split IRQ,
//! mask notification, use [`IrqHandle::take_irq`], deliver its result once
//! to [`Controller::on_irq`] and drain [`Controller::poll`] before unmasking.
//! The reply registers remain live until the owner acknowledges them.
//! Synchronize handlers before polling, power transitions or reset.
//!
//! ## Lifecycle
//!
//! | Step | Entry point | Linux |
//! | --- | --- | --- |
//! | Probe | [`Controller::new`] | mfc_core_probe |
//! | Boot | [`Controller::start`] | mfc_core_run_init_hw |
//! | Bind context | [`Controller::register`], [`Request::Open`] | mfc_core_cmd_open_inst |
//! | Sequence | [`Request::Parse`], [`Request::Header`] | mfc_core_cmd_dec_seq_header, mfc_core_cmd_enc_seq_header |
//! | Allocate | [`Instance::plan`], [`Request::Init`] | mfc_core_cmd_dec_init_buffers, mfc_core_cmd_enc_init_buffers |
//! | Direct frames | [`Request::Decode`], [`Request::Encode`] | mfc_core_cmd_dec_one_frame, mfc_core_cmd_enc_one_frame |
//! | Queued frames | [`Controller::start_queue`], [`Controller::enqueue`] | mfc_core_nal_q_start, mfc_core_nal_q_enqueue_in_buf |
//! | Retire | [`Controller::wait_next`], [`Controller::on_irq`] | mfc_core_isr.c, mfc_core_nal_q.c |
//! | Release pictures | [`Request::Drain`], [`Request::Flush`] | mfc_core_run_dec_last_frames, mfc_core_cmd_dpb_flush |
//! | Release instance | [`Request::Close`], [`Controller::detach`] | mfc_core_cmd_close_inst |
//! | Power transitions | [`Controller::suspend`], [`Controller::resume`] | mfc_core_run_sleep, mfc_core_run_wakeup |
//! | Quiesce | [`Controller::stop`] | mfc_core_run_deinit_hw |
//!
//! ## Wiring it into a kernel
//!
//! Allocate one controller per core with enough room for its const-generic
//! tables. Firmware determines sequence minima. Revisit the format and
//! [`Controller::replace_workspace`] after parsing if necessary. Use
//! [`Instance::queue_eligible`] before switching to NAL mode. Consume each
//! [`Completion`] by its returned tickets, since frame order can differ
//! from submission order. Stop all DMA before returning mappings. A failed
//! stop or [`Error::Gone`] requires external isolation.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "exynos-mfc";

pub mod error;
pub mod memory;
pub mod regs;
pub mod surface;
pub mod wire;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use memory::{Options, PictureBytes, Sequence, Stream, Workspace};
pub use surface::{Addresses, Format, Minimum, Packing, Pixel, Plane, Surface};
pub use wire::{Command, Features, Firmware, Reason, Status};

pub mod encoder;
pub mod params;
pub use encoder::{Coding, Encoder, Feed};
pub use params::{Allocation, Cache, Color, Decoder, SbwcLimits, StaticHdr, Tuning};

pub mod grain;
pub use grain::FilmGrain;
pub mod hdr;
pub use hdr::HdrPlus;

pub mod nal;

pub mod picture;
pub use picture::{Changes, Insert, Roi};

pub mod report;
pub use report::{Decoded, Display, Encoded, Kind, Picture};

pub mod session;
pub use session::{Completion, Id, Instance, Layout, Phase, Request, Setup, Storage, Token};

pub mod cache;
pub use cache::{CacheRoute, CacheState, Partitions};

pub mod route;
pub use route::Route;

mod submit;

mod finish;

pub mod queue;
pub use queue::{Counts, QueueBuffers};

mod ctrl;
pub use ctrl::{Buffers, Config, Controller, Released, SessionView, State, Timeouts};

mod irq;
pub use irq::{Irq, IrqHandle};

mod command;

mod boot;

pub mod qos;
pub mod security;

#[cfg(kani)]
mod proofs;
