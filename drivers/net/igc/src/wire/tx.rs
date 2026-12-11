//! Advanced transmit descriptors (Linux `igc_base.h`
//! `union igc_adv_tx_desc`, `struct igc_adv_tx_context_desc`;
//! `igc_main.c` `igc_tx_ctxtdesc()`, `igc_tso()`, `igc_tx_csum()`,
//! `igc_tx_cmd_type()`, `igc_tx_olinfo_status()`, `igc_tx_map()`).
//!
//! `intel-eth`'s codecs, which carry the I225's fields: the context
//! descriptor's launch time (igb's `seqnum_seed`) and Qbv "first" flag,
//! the data descriptor's timestamp register select and second timer. The
//! I225 has no per-ring context index (`idx` stays 0).

pub use intel_eth::desc::tx::*;
