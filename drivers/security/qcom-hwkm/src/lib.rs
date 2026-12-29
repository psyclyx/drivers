//! # halos-qcom-hwkm
//!
//! Qualcomm HWKM storage key provisioning for UFS and CQHCI.
//!
//! ## Layers
//!
//! [`wire`] describes the wrapped formats and HWKM commands. One
//! [`Master`] serializes transport broadcasts. Each [`Controller`] owns
//! the storage slave and ICE lookup table of a single host.
//!
//! ## Who owns what
//!
//! Use the host's [`qcom_ice::Profile`] to select AES-XTS bindings.
//! Supply three mapped windows, a shared master and one slave plus ICE
//! per host. The caller owns clocks, reset, power and access grants.
//! Provision only idle slots and keep them live until all I/O completes.
//!
//! ## Concurrency contract
//!
//! Serialize transactions on each slave. Borrow the same master when
//! starting either host. The banks use synchronous command mode with
//! bounded polling. Never expose a register trace containing real keys.
//! An interrupted transaction blocks further use until recovery.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | qti_hwkm_probe |
//! | handoff | start | qti_hwkm_ice_init_sequence |
//! | start | start | qti_hwkm_set_tpkey |
//! | configure | program | crypto_qti_program_key |
//! | run | derive_secret | crypto_qti_derive_raw_secret_platform |
//! | stop | evict, stop | crypto_qti_invalidate_key |
//! | recover | recover, after_reset | qti_hwkm_run_transaction, crypto_qti_disable_platform |
//!
//! ## Wiring it into a kernel
//!
//! Enable the key manager and ICE clocks first. Pass a validated [`Wrapped`]
//! object to a program or software derivation request. Escalate an
//! unrecoverable outstanding command to a platform reset. Call
//! `after_reset` only after hardware has discarded the key table.
//! Reprovision after power loss. Clear caller-owned buffers when done.
#![no_std]
#![forbid(unsafe_code)]
mod bank;
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Access, Config, Controller, Detected, Master, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use qcom_ice::{Binding, Profile};
pub use wire::Wrapped;
/// Diagnostic name.
pub const DEVICE: &str = "qcom-hwkm";
