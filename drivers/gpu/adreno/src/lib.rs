//! # pure-adreno
//!
//! Qualcomm Adreno 619 "holi" GPU: an a6xx part without GMU firmware.
#![no_std]
#![forbid(unsafe_code)]
pub mod regs;
/// Diagnostic name.
pub const DEVICE: &str = "adreno";
