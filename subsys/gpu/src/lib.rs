//! # halos-gpu
//!
//! What every GPU driver in this workspace says the same way: when work is
//! done ([`Timeline`]), and what went wrong and how far it reaches
//! ([`Fault`]). `docs/gpu-design.md` holds the rules GPU drivers share and
//! the reasons so little is here.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`timeline`] | [`Timeline`], [`Point`]: completion values that wrap, arrive late or lie |
//! | [`fault`] | [`Fault`], [`Cause`], [`Scope`]: plain data for the embedder's policy |
//!
//! ## Who owns what
//!
//! A queue owns its timeline. A [`Point`] is `Copy` and may be kept by
//! anyone. Nothing here owns a register, a buffer or a clock.
//!
//! ## Concurrency contract
//!
//! Plain values: no lock, atomic or interior mutability, and nothing waits.
//!
//! ## Lifecycle
//!
//! None. Bring-up, reset and recovery are each driver's own.
#![no_std]
#![forbid(unsafe_code)]

pub mod fault;
#[cfg(kani)]
mod proofs;
pub mod timeline;

pub use fault::{Access, Cause, Fault, Scope};
pub use timeline::{Counter, Observed, Point, Timeline};
