//! Firmware-managed Wi-Fi Aware discovery on WCN3990.
//!
//! Obtain a request from [`super::Management::nan`], then submit and
//! finish it through the same management owner. Wait for each response
//! before using the allocated session. Discovery windows run in firmware.
//! Only passive subscriptions and solicited unicast replies are selected.
//!
//! linux: qca-wifi-host-cmn/wmi/src/wmi_unified_nan_tlv.c
//! send_nan_req_cmd_tlv and extract_nan_event_rsp_tlv, fw-api/fw/
//! wlan_nan_msg_common_v2.h and wlan_nan_msg.h. The Android legacy
//! qcwcn/wifi_hal/nan_req.cpp maps a new service to handle 0xffff.

mod command;
mod event;
mod state;
pub use command::{Cluster, Operation, Service};
pub use event::{Changes, Event, Limits, Match, Reply, Response};
pub use state::Discovery;
pub(super) use state::Ticket;

use crate::{Result, error::PROTOCOL};
use hw::ByteSource;

/// The two independent service handle spaces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// Answer addressed service requests.
    Publish,
    /// Listen for a named service.
    Subscribe,
}

/// A firmware allocation. Valid while [`Discovery::active`] is true
/// on the same management owner. IDs may be recycled after termination.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Session {
    /// Service type.
    pub kind: Kind,
    /// Nonzero service handle from a successful response.
    pub id: u8,
}

const HEADER: usize = 8;
const VERSION: u16 = 1;
const NAME: u16 = 0;
const INFORMATION: u16 = 4;

// NAN fields are adjacent little-endian (type, length, bytes) records.
// Only the outer WMI byte-array TLV is padded to a multiple of four.
fn take<'a>(bytes: &mut &'a [u8]) -> Result<(u16, &'a [u8])> {
    let (head, tail) = bytes.split_first_chunk::<4>().ok_or(PROTOCOL)?;
    let (v, rest) = tail
        .split_at_checked(usize::from(head.u16_at(2)))
        .ok_or(PROTOCOL)?;
    *bytes = rest;
    Ok((head.u16_at(0), v))
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(5)]
fn packed_field() {
    let data: [u8; 16] = kani::any();
    let n: u8 = kani::any();
    kani::assume(n <= 16);
    let mut b = &data[..usize::from(n)];
    let width = usize::from(data.u16_at(2));
    let result = take(&mut b);
    assert_eq!(result.is_ok(), width + 4 <= usize::from(n));
    if let Ok((ty, value)) = result {
        assert_eq!(ty, data.u16_at(0));
        assert_eq!(width, value.len());
        assert_eq!(value.len() + 4 + b.len(), usize::from(n));
    } else {
        assert_eq!(b.len(), usize::from(n));
    }
}
