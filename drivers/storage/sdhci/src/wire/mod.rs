//! On-the-wire data: SD/MMC commands and responses, ADMA2 descriptors, the
//! card registers (CID, CSD, SCR, SD Status, switch status, EXT_CSD) and
//! the OCR. Pure encode/decode over plain integers and bytes, usable
//! without the driver: a reader of a bus trace or a fuzzer wants these and
//! nothing else.
//!
//! | Module | Contents | Linux |
//! |--------|----------|-------|
//! | [`cmd`] | opcodes, response types and their SDHCI command-register flags, 136-bit response unshifting, R1 card status | `include/linux/mmc/{mmc,sd,core}.h`, `sdhci_send_command`, `sdhci_read_rsp_136` |
//! | [`adma`] | ADMA2 descriptors (32- and 64-bit), table building with 64 KiB chunking and the end-descriptor rule | `sdhci_adma_table_pre`, `sdhci_adma_write_desc` |
//! | [`cid`] | `unstuff_bits`, SD and MMC CID | `mmc_decode_cid` (sd.c, mmc.c) |
//! | [`csd`] | SD CSD v1/v2 and MMC CSD | `mmc_decode_csd` (sd.c, mmc.c) |
//! | [`scr`] | SCR, SD Status, CMD6 switch status | `mmc_decode_scr`, `mmc_read_ssr`, `mmc_read_switch` |
//! | [`ext_csd`] | EXT_CSD fields, card type, partitions, CMD6 argument | `mmc_decode_ext_csd`, `__mmc_switch` |
//! | [`ocr`] | OCR bits, voltage selection, the power-register voltage byte | `mmc_select_voltage`, `sdhci_get_vdd_value` |

pub mod adma;
pub mod cid;
pub mod cmd;
pub mod cqhci;
pub mod csd;
pub mod ext_csd;
pub mod ocr;
pub mod scr;
pub mod tuning;

pub use adma::{AdmaDesc, AdmaLayout, AdmaRules};
pub use cid::{Cid, unstuff_bits};
pub use cmd::{CardStatus, Command, RespType, Response};
pub use csd::Csd;
pub use ext_csd::{ExtCsd, MmcCardType, Partition};
pub use ocr::Ocr;
pub use scr::{Scr, SdStatus, SwitchStatus};

/// Direction of a data transfer, as the card sees it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction {
    /// Card to host (`MMC_DATA_READ`).
    Read,
    /// Host to card (`MMC_DATA_WRITE`).
    Write,
}
