//! On-the-wire data: NTB framing, the NTB parameter structure, CDC
//! functional descriptors, class requests and notifications. Pure
//! encode/decode over bytes, usable without the driver (a packet-capture
//! reader or a fuzzer wants these alone).

pub mod cdc;
pub mod ntb;
pub mod params;

pub use cdc::{CdcHeader, EtherDesc, NcmDesc, Notification, SpeedChange, parse_cdc_header};
pub use ntb::{Dpe, NdpHeader, NtbFormat, Nth};
pub use params::{NtbInputSize, NtbParameters};
