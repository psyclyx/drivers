//! On-the-wire structures, usable without the driver (a capture reader,
//! a fuzzer, the model): the Admin Queue command structures this driver
//! uses (the descriptor, return codes and capability records are
//! [`libie`]'s), the packed HMC queue contexts and the
//! LAN Tx/Rx descriptors. Pure encode/decode over bytes.
//!
//! The LAN descriptors ([`tx`], the 16-byte [`rx`]) are the same on ice
//! and iavf; see the README's "Sharing with ice" note.

pub mod aq;
pub mod cmd;
pub mod filter;
pub mod hmc;
pub mod rss;
pub mod rx;
pub mod tx;
