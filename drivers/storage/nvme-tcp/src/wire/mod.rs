//! On-the-wire data of NVMe/TCP: PDU codecs and digests.
//!
//! Pure encode/decode over bytes, usable without the rest of the driver (a
//! capture decoder, a fuzzer, a target). The NVMe structures the PDUs
//! carry (SQE, CQE, Connect, Property Get/Set, identify) are
//! `nvme_spec`'s.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`pdu`] | the common header, ICReq/ICResp, capsules, H2CData/C2HData, R2T, termination requests, length validation |
//! | [`crc32c`] | the CRC32C header and data digests |

pub mod crc32c;
pub mod pdu;

pub use pdu::{DataPdu, Digests, Header, IcReq, IcResp, PduError, R2t, TermReq};
