//! On-the-wire data, usable alone: descriptors, SFP module EEPROM fields
//! and the firmware host-interface commands. Pure encode/decode over
//! bytes, no registers, no waiting.
//!
//! * [`tx`]: the advanced Tx data and context descriptors. ixgbe's layout
//!   (`union ixgbe_adv_tx_desc`, `struct ixgbe_adv_tx_context_desc`) is
//!   the one igb and igc use, bit for bit (`DTYP`, `DCMD`, `POPTS`,
//!   `PAYLEN`, `IDX`, `MACLEN`/`IPLEN`, `L4T`, `MSS`/`L4LEN`), so the codec
//!   is `intel_eth::desc::tx`; [`tx::CC`] adds the one ixgbe bit.
//! * [`rx`]: the advanced Rx read and write-back formats share
//!   `intel_eth`'s byte layout; ixgbe's status/error bits and its checksum
//!   verdict are its own ([`rx::RxStatErr`], [`rx::rx_checksum_verdict`]).
//! * [`sfp`]: Linux's classification of an SFF-8472 module (the bytes and
//!   their vocabulary are the `sff` crate's; `ixgbe_identify_sfp_module_generic()`).
//! * [`hostif`]: the shadow-RAM read command firmware answers on X550+.

pub mod hostif;
pub mod rx;
pub mod sfp;

/// The advanced transmit descriptors (`intel_eth::desc::tx`) and ixgbe's
/// additions.
pub mod tx {
    pub use intel_eth::desc::tx::*;

    /// `IXGBE_ADVTXD_CC`: "check context", `olinfo_status` bit 7. Linux
    /// sets it only with SR-IOV (`IXGBE_TX_FLAGS_CC`); this driver never
    /// does, the model accepts it.
    pub const CC: u32 = 0x80;

    /// `IXGBE_ADVTXD_STAT_DD` in `wb.status`.
    pub const ADVTXD_STAT_DD: u32 = STAT_DD;
}

pub use intel_eth::desc::{DESC_SHIFT, DESC_SIZE};
