//! WCN3990 TX reports.
//! linux: ath10k/htt_rx.c ath10k_htt_rx_tx_compl_ind, ath10k/hw.c,
//! qcacld-3.0/components/pkt_capture/core/src/wlan_pkt_capture_data_txrx.c
//! pkt_capture_tx_get_txcomplete_data_hdr, fw-api/fw/htt.h TX_COMPL_IND.
use crate::{Fault, Result};
use hw::ByteSource;
/// Completion status in the HTT TX_COMPL_IND header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Status {
    /// Target reported successful transmission.
    Ack = 0,
    /// Target dropped the packet.
    Discard = 1,
    /// No acknowledgement from the peer.
    NoAck = 2,
    /// Firmware requested a later retry. The tag has been released.
    Postpone = 3,
    /// Peer removed while the command was outstanding.
    PeerDeleted = 4,
    /// Target congestion.
    Drop = 5,
    /// Host attention required before any resubmission.
    Inspect = 6,
}
/// One completed MSDU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// Firmware descriptor ID.
    pub id: u16,
    /// Completion status.
    pub status: Status,
    /// Traffic identifier when known.
    pub tid: Option<u8>,
    /// Raw WCN3990 ACK signal sample if present.
    pub ack_rssi: Option<u16>,
}

/// One optional PHY completion record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// Low word of the PHY timestamp.
    pub timestamp: u32,
    /// Packed PHY mode and rate fields.
    pub rate: u32,
    /// Frame control.
    pub control: u16,
    /// Sequence control.
    pub sequence: u16,
}
impl Header {
    /// TX retry count.
    #[must_use]
    pub const fn retries(self) -> u8 {
        (self.rate >> 26) as u8
    }
    /// RSSI in dBm.
    #[must_use]
    pub const fn rssi(self) -> i8 {
        ((self.rate >> 9) as u8).cast_signed()
    }
    /// Legacy rate in units of 500 kbps for OFDM and CCK.
    #[must_use]
    pub fn legacy(self) -> Option<u8> {
        let preamble = self.rate & 3;
        if preamble <= 1 {
            super::radio::legacy((self.rate >> 6) as u8, preamble == 1)
        } else {
            None
        }
    }
}
/// Optional fields associated with one MSDU. Retry entries carry
/// their own IDs and are available via [`Completions::retries`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detail {
    /// Basic status and optional ACK RSSI.
    pub completion: Completion,
    /// Optional target TX timestamp.
    pub time: Option<u32>,
    /// Optional 64-bit global TSF at ACK.
    pub tsf: Option<u64>,
    /// PHY and frame header report.
    pub header: Option<Header>,
}

/// A validated array of completions. Odd arrays of IDs and ACK RSSI
/// values are padded to a dword before the next optional section.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completions<'a> {
    ids: &'a [[u8; 2]],
    retries: &'a [[u8; 4]],
    time: Option<&'a [[u8; 4]]>,
    rssi: Option<&'a [[u8; 2]]>,
    tsf: Option<&'a [[u8; 8]]>,
    header: Option<&'a [[u8; 12]]>,
    status: Status,
    tid: Option<u8>,
}
fn array<'a, const N: usize>(
    bytes: &'a [u8],
    at: &mut usize,
    n: usize,
    present: bool,
) -> Result<Option<&'a [[u8; N]]>> {
    if !present {
        return Ok(None);
    }
    let start = at.next_multiple_of(4);
    let end = start + n * N;
    let values = bytes
        .get(start..end)
        .ok_or(Fault::Htt(7))?
        .as_chunks::<N>()
        .0;
    *at = end;
    Ok(Some(values))
}
impl<'a> Completions<'a> {
    /// Parse one HTT TX_COMPL_IND, including the message header.
    /// The optional retry list is terminated by its own continuation bit.
    /// All counted arrays are checked before releasing any mapping.
    pub fn parse(b: &'a [u8]) -> Result<Self> {
        let err = Fault::Htt(7);
        if b.len() < 4 || b[0] != 7 || b[2] == 0 {
            return Err(err.into());
        }
        let status = match b[1] & 7 {
            0 => Status::Ack,
            1 => Status::Discard,
            2 => Status::NoAck,
            3 => Status::Postpone,
            4 => Status::PeerDeleted,
            5 => Status::Drop,
            6 => Status::Inspect,
            _ => return Err(err.into()),
        };
        let tid = (b[1] & 0x80 == 0).then_some((b[1] >> 3) & 15);
        let n = usize::from(b[2]);
        let mut at = 4 + n * 2;
        let ids = b.get(4..at).ok_or(err)?.as_chunks::<2>().0;
        let flags = b[3];
        let retries = if flags & 1 != 0 {
            let start = at.next_multiple_of(4);
            at = start;
            loop {
                let more = b.get(at + 3).ok_or(err)? & 1;
                at += 4;
                if more == 0 {
                    break;
                }
            }
            b[start..at].as_chunks::<4>().0
        } else {
            &[][..]
        };
        let time = array(b, &mut at, n, flags & 2 != 0)?;
        // WCN3990 has no DSRC per-MSDU power prefix. APPEND2
        // follows the timestamps on this transport.
        let rssi = array(b, &mut at, n, flags & 8 != 0)?;
        let tsf = array(b, &mut at, n, flags & 16 != 0)?;
        let header = array(b, &mut at, n, flags & 32 != 0)?;
        Ok(Self {
            ids,
            retries,
            time,
            rssi,
            tsf,
            header,
            status,
            tid,
        })
    }
    /// Retry reports as (MSDU ID, retry count). This list is separate
    /// from the fixed per-ID arrays.
    pub fn retries(self) -> impl ExactSizeIterator<Item = (u16, u8)> + 'a {
        self.retries.iter().map(|v| (v.u16_at(0), v[2]))
    }
    /// Completion records in wire order.
    #[inline]
    pub fn records(self) -> impl ExactSizeIterator<Item = Completion> + 'a {
        self.ids.iter().enumerate().map(move |(i, &id)| Completion {
            id: u16::from_le_bytes(id),
            status: self.status,
            tid: self.tid,
            ack_rssi: self.rssi.map(|values| u16::from_le_bytes(values[i])),
        })
    }
    /// Extended completion records in the same order.
    pub fn details(self) -> impl ExactSizeIterator<Item = Detail> + 'a {
        self.records()
            .enumerate()
            .map(move |(i, completion)| Detail {
                completion,
                time: self.time.map(|v| v[i].u32_at(0)),
                tsf: self.tsf.map(|v| v[i].u64_at(0)),
                header: self.header.map(|v| Header {
                    timestamp: v[i].u32_at(0),
                    rate: v[i].u32_at(4),
                    control: v[i].u16_at(8),
                    sequence: v[i].u16_at(10),
                }),
            })
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;

    // The records of any report of up to 16 bytes, in two parts. The parser
    // returns as many IDs as the count says, all inside the report, and
    // ACK RSSI values for each of them exactly when the flag says so. The
    // second part lists the records of any such IDs and values.
    #[kani::proof]
    #[kani::unwind(3)] // two retry words fill the 16 bytes
    fn completions_are_contained() {
        let mut b: [u8; 16] = kani::any();
        b[0] = 7;
        let len: usize = kani::any();
        kani::assume(len <= 16);
        if let Ok(events) = Completions::parse(&b[..len]) {
            let n = usize::from(b[2]);
            assert_eq!(events.ids.len(), n);
            assert!(4 + 2 * n <= len);
            assert_eq!(events.rssi.is_some(), b[3] & 8 != 0);
            assert!(events.rssi.is_none_or(|v| v.len() == n));
        }
    }

    #[kani::proof]
    #[kani::unwind(7)]
    fn completion_records_match_the_ids() {
        let ids: [[u8; 2]; 6] = kani::any();
        let values: [[u8; 2]; 6] = kani::any();
        let n: usize = kani::any();
        kani::assume(n <= 6);
        let events = Completions {
            ids: &ids[..n],
            retries: &[],
            time: None,
            rssi: kani::any::<bool>().then_some(&values[..n]),
            tsf: None,
            header: None,
            status: Status::Ack,
            tid: None,
        };
        let mut count = 0;
        for c in events.records() {
            count += 1;
            assert_eq!(c.ack_rssi.is_some(), events.rssi.is_some());
        }
        assert_eq!(count, n);
    }
}
