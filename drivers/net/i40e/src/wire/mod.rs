//! On-the-wire structures, usable without the driver (a capture reader,
//! a fuzzer, the model): the Admin Queue descriptor and the command
//! structures this driver uses, the packed HMC queue contexts and the
//! LAN Tx/Rx descriptors. Pure encode/decode over bytes.
//!
//! The Admin Queue descriptor ([`aq`]) and the LAN descriptors ([`tx`],
//! the 16-byte [`rx`]) are the same on ice and iavf (Linux keeps the
//! descriptor in `libie/adminq.h` for that reason); see the README's
//! "What would lift" note.

pub mod aq;
pub mod cmd;
pub mod filter;
pub mod hmc;
pub mod rss;
pub mod rx;
pub mod tx;
