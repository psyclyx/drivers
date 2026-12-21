//! Detailed peer counters and optional rate histograms.
//! linux: wmi-tlv.c ath10k_wmi_tlv_op_pull_peer_stats_info.
//! fw-api/fw/wmi_unified.h wmi_peer_stats_info.
use super::{
    Message, PARAM, PROTOCOL, Result, address, checked_vdev, cmd, mac, single, tag, words,
};
use crate::wmi::{init::INTERFACES, malformed};
use eth::MacAddr;
use hw::ByteSource;
use qca_fw::wmi::{
    Tlvs,
    tag::{ARRAY_STRUCT, ARRAY_UINT32},
};

/// Counters for a single peer or all peers associated with a vdev.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PeerQuery {
    /// Host interface.
    pub vdev: u8,
    /// Select one peer. None selects all on this vdev.
    pub peer: Option<MacAddr>,
    /// Clear accumulated counters after reading.
    pub reset: bool,
}
impl PeerQuery {
    /// WMI_REQUEST_PEER_STATS_INFO_CMDID.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        if self.peer.is_some_and(|p| !p.is_valid()) {
            return Err(PARAM);
        }
        let [lo, hi] = address(self.peer.unwrap_or_default());
        single(
            out,
            cmd::REQUEST_PEER_STATS_INFO,
            tag::REQUEST_PEER_STATS_INFO_CMD,
            &[
                if self.peer.is_some() { 1 } else { 2 },
                checked_vdev(self.vdev)?,
                lo,
                hi,
                self.reset.into(),
            ],
        )
    }
}
/// Counters per peer. Histograms are slices into the enclosing event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Activity<'a> {
    /// Remote station.
    pub address: MacAddr,
    /// MPDU byte totals for TX and RX.
    pub bytes: [u64; 2],
    /// MSDU totals for TX and RX.
    pub packets: [u64; 2],
    /// MPDU retries.
    pub retries: u32,
    /// Unacknowledged MPDUs.
    pub failed: u32,
    /// Last TX and RX PPDU rate codes.
    pub codes: [u32; 2],
    /// Last TX and RX PPDU bitrates in kbps.
    pub kbps: [u32; 2],
    /// Combined RSSI in dBm.
    pub rssi: i32,
    /// Successful MPDUs.
    pub success: u32,
    /// RSSI in dBm for each receive chain.
    pub chains: [i32; 8],
    tx: &'a [u8],
    rx: &'a [u8],
}
impl<'a> Activity<'a> {
    /// Per-rate TX counts in target order.
    pub fn tx_rates(self) -> impl ExactSizeIterator<Item = u32> + 'a {
        self.tx.as_chunks::<4>().0.iter().map(|b| b.u32_at(0))
    }
    /// Per-rate RX counts in target order.
    pub fn rx_rates(self) -> impl ExactSizeIterator<Item = u32> + 'a {
        self.rx.as_chunks::<4>().0.iter().map(|b| b.u32_at(0))
    }
}
/// One fully validated page of WMI_PEER_STATS_INFO_EVENTID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Peers<'a> {
    /// Host interface.
    pub vdev: u8,
    /// Another page follows.
    pub more: bool,
    entries: &'a [u8],
    tx: &'a [u8],
    rx: &'a [u8],
}
fn rates<'a>(b: &mut &'a [u8], count: u32) -> Result<&'a [u8]> {
    let n = super::array_end(0, count, 1, b.len())?;
    let (current, rest) = b.split_at(n);
    *b = rest;
    Ok(current)
}
fn activity<'a>(b: &'a [u8], tx: &mut &'a [u8], rx: &mut &'a [u8]) -> Result<Activity<'a>> {
    if b.len() != 104 && (b.len() < 112 || !b.len().is_multiple_of(4)) {
        return Err(PROTOCOL);
    }
    let [nt, nr] = if b.len() == 104 { [0; 2] } else { words(b, 26) };
    Ok(Activity {
        address: mac(b),
        bytes: [b.u64_at(8), b.u64_at(24)],
        packets: [b.u64_at(16), b.u64_at(32)],
        retries: b.u32_at(40),
        failed: b.u32_at(44),
        codes: words(b, 12),
        kbps: words(b, 14),
        rssi: b.u32_at(64).cast_signed(),
        success: b.u32_at(68),
        chains: words(b, 18).map(u32::cast_signed),
        tx: rates(tx, nt)?,
        rx: rates(rx, nr)?,
    })
}
impl<'a> Peers<'a> {
    pub(in crate::wmi) fn parse(m: Message<'a>) -> Result<Self> {
        let head = m.value(tag::PEER_STATS_INFO_EVENT, 12)?;
        if head.u32_at(0) >= INTERFACES || head.u32_at(8) > 1 {
            return Err(PROTOCOL);
        }
        let peers = m.value(ARRAY_STRUCT, 0)?;
        let mut counts = Tlvs::new(m.body)
            .flatten()
            .filter(|v| v.tag == ARRAY_UINT32)
            .map(|v| v.value);
        let page = Self {
            vdev: head.u32_at(0) as u8,
            more: head.u32_at(8) != 0,
            entries: peers,
            tx: counts.next().unwrap_or_default(),
            rx: counts.next().unwrap_or_default(),
        };
        let (mut tx, mut rx) = (page.tx, page.rx);
        let mut num = 0;
        for tlv in Tlvs::new(peers) {
            let item = tlv.map_err(malformed)?;
            if item.tag != tag::PEER_STATS_INFO {
                return Err(PROTOCOL);
            }
            activity(item.value, &mut tx, &mut rx)?;
            num += 1;
        }
        if num != head.u32_at(4) || !tx.is_empty() || !rx.is_empty() {
            return Err(PROTOCOL);
        }
        Ok(page)
    }
    /// Remote counters in wire order.
    pub fn records(self) -> impl Iterator<Item = Activity<'a>> + 'a {
        let (mut tx, mut rx) = (self.tx, self.rx);
        Tlvs::new(self.entries)
            .flatten()
            .filter_map(move |v| activity(v.value, &mut tx, &mut rx).ok())
    }
}
