//! On-the-wire structures, pure encode/decode over bytes, usable without
//! the driver (a firmware-file inspector, a fuzzer, a capture decoder).
//!
//! | Module | Linux |
//! |--------|-------|
//! | [`tlv`] | `fw/file.h`, `iwl-drv.c` `iwl_parse_tlv_firmware()` |
//! | [`cmd`] | `fw/api/cmdhdr.h`, `iwl-trans.h` `struct iwl_rx_packet` |
//! | [`alive`] | `fw/api/alive.h`, `mvm/fw.c` `iwl_alive_fn()` |
//! | [`ctxt`] | `fw/api/ctxt-info.h`, `fw/api/ctxt-info-v2.h` |
//! | [`tfd`] | `iwl-fh.h` TFH and gen1 TFDs and byte-count entries, `tx-gen2.c`, `tx.c` |
//! | [`rx`] | `pcie/internal.h` RX descriptors, `iwl-fh.h` `struct iwl_rb_status`, the RX DMA configuration words of `rx.c` |
//! | [`txq`] | `fw/api/txq.h`, `fw/api/datapath.h` queue allocation, `fw/api/tx.h` `SCD_QUEUE_CFG` |
//! | [`paging`] | `fw/paging.c`, `fw/api/paging.h` (9000 firmware paging) |
//! | [`fw_error`] | `fw/dump.c` error tables, `fw/img.c` assert names |

pub mod alive;
pub mod cmd;
pub mod ctxt;
pub mod fw_error;
pub mod paging;
pub mod rx;
pub mod tfd;
pub mod tlv;
pub mod txq;
