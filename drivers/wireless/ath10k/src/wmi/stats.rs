//! Counter requests and validated, borrowed firmware replies.
//! linux: ath10k/wmi-tlv.c ath10k_wmi_tlv_op_pull_fw_stats,
//! Qualcomm wmi_unified_cp_stats_tlv.c extract_all_stats_tlv,
//! fw-api/fw/wmi_unified.h and wlan_defs.h (v1 debug statistics).
//! Beacon reception: wmi_vdev_bcn_recv_stats_fixed_param, service 180.
mod peers;
use super::{
    Message, PARAM, address, checked_vdev,
    ids::{cmd, tag},
    mac, single,
};
use crate::{Fault, Result, error::PROTOCOL};
use eth::MacAddr;
use hw::ByteSource;
pub use peers::{Activity, PeerQuery, Peers};
use qca_fw::wmi::tag::ARRAY_BYTE;

hw::flags! {
    /// WMI request mask. Set PEER alongside EXTENDED for combined reports.
    pub struct Mask(u32) {
        /// Basic peer counters.
        PEER=0,"WMI_REQUEST_PEER_STAT";
        /// AP counters.
        AP=1,"WMI_REQUEST_AP_STAT";
        /// Radio survey and TX/RX debug counters.
        RADIO=2,"WMI_REQUEST_PDEV_STAT";
        /// Per-interface MAC counters.
        INTERFACE=3,"WMI_REQUEST_VDEV_STAT";
        /// Beacon filter statistics.
        FILTER=4,"WMI_REQUEST_BCNFLT_STAT";
        /// MAC management information base counters.
        MIB=7,"WMI_REQUEST_MIB_STAT";
        /// Extended peer counters.
        EXTENDED=10,"WMI_REQUEST_PEER_EXTD_STAT";
        /// Beacon TX counts.
        BEACON=11,"WMI_REQUEST_BCN_STAT";
        /// Reset beacon TX counts.
        CLEAR_BEACON=12,"WMI_REQUEST_BCN_STAT_RESET";
        /// Additional MAC counters.
        MIB_EXTENDED=14,"WMI_REQUEST_MIB_EXTD_STAT";
    }
}
/// One WMI request. A target can split the results over several events.
/// No transaction ID is present, so serialize related queries at the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Query {
    /// Mask of counters.
    pub mask: Mask,
    /// Virtual station or AP.
    pub vdev: u8,
    /// Target radio identifier. Use zero for a single radio.
    pub radio: u32,
    /// Select a single peer or request all.
    pub peer: Option<MacAddr>,
}
impl Query {
    /// WMI_REQUEST_STATS_CMDID.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        if self.mask.is_empty()
            || self.mask.0 & !0x5c9f != 0
            || self.peer.is_some_and(|p| !p.is_valid())
        {
            return Err(PARAM);
        }
        let [lo, hi] = address(self.peer.unwrap_or(MacAddr([255; 6])));
        single(
            out,
            cmd::REQUEST_STATS,
            tag::REQUEST_STATS_CMD,
            &[self.mask.0, checked_vdev(self.vdev)?, lo, hi, self.radio],
        )
    }
}

/// The last beacons of a station's network, as the firmware expected them.
/// The host learns of a receiver that has gone quiet while it sleeps, when
/// no frame arrives that could tell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reception {
    /// Station interface.
    pub vdev: u8,
    /// Beacon times so far. The firmware stops counting at 255.
    pub beacons: u32,
    /// How many of the last 255 it missed.
    pub missed: u32,
    /// A bit for each missed one, the latest in bit 0 of the first word.
    /// Only the lowest `beacons` bits have a meaning.
    pub history: [u32; 8],
}
impl Reception {
    /// VDEV_BCN_RECEPTION_STATS_EVENTID.
    pub(super) fn parse(m: Message<'_>) -> Result<Self> {
        let v = m.value(tag::VDEV_BCN_RECV_STATS_EVENT, 44)?;
        Ok(Self {
            vdev: super::event::vdev(v)?,
            beacons: v.u32_at(4),
            missed: v.u32_at(8),
            history: words(v, 3),
        })
    }
    /// How many it missed since the last one that it received.
    #[must_use]
    pub fn silent(&self) -> u32 {
        let mut n = 0;
        for word in self.history {
            n += word.trailing_ones();
            if word != u32::MAX {
                break;
            }
        }
        n.min(self.beacons)
    }
}

/// Fixed-size tables in the byte array. The outer TLV sequence carries
/// optional extensions separately from these tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(usize)]
pub enum Table {
    /// Radio survey and TX/RX debug counters.
    Radio,
    /// Per-vdev measurements and history.
    Interface,
    /// Peer RSSI and data rates.
    Peer,
    /// Aggregate and BSS beacon filter counters.
    Filter,
    /// Channel sample period and occupancy.
    Channel,
    /// MAC MIB words.
    Mib,
    /// Beacon successes and outages.
    Beacon,
    /// Extended peer counters.
    Extended,
    /// MAC MIB extension.
    MibExtended,
}
const WORDS: [usize; 9] = [45, 41, 5, 6, 5, 39, 3, 11, 15];
const COUNTS: [usize; 9] = [1, 2, 3, 4, 5, 6, 8, 9, 12];

/// Radio counters. The cycle counters wrap at 32 bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Radio {
    /// Channel noise floor.
    pub noise: i32,
    /// Frames transmitted.
    pub sent: u32,
    /// Frames received.
    pub received: u32,
    /// RX_CLEAR cycles.
    pub busy: u32,
    /// Total cycles.
    pub cycles: u32,
    /// PHY errors.
    pub errors: u32,
    /// Channel transmit power.
    pub power: u32,
    /// wlan_dbg_tx_stats_v1.
    pub tx: [u32; 23],
    /// wlan_dbg_rx_stats_v1.
    pub rx: [u32; 14],
}
/// Interface counters and last ten samples.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Interface {
    /// Vdev identifier.
    pub vdev: u32,
    /// Beacon and data SNR.
    pub snr: [i32; 2],
    /// MSDUs by access category.
    pub sent: [u32; 4],
    /// Received frames.
    pub received: u32,
    /// Multiple retries by access category.
    pub retries: [u32; 4],
    /// Failures by access category.
    pub failed: [u32; 4],
    /// RTS failure, RTS success, RX error, RX discard and ACK failure.
    pub counters: [u32; 5],
    /// TX rate history in units of 500 kbps.
    pub rates: [u32; 10],
    /// Beacon RSSI history.
    pub beacons: [i32; 10],
}
/// Basic peer entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Peer {
    /// Remote address.
    pub address: MacAddr,
    /// Beacon RSSI.
    pub rssi: i32,
    /// Last TX rate in kbps.
    pub tx: u32,
    /// Last RX rate in kbps.
    pub rx: u32,
}
/// Extended peer entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Extended {
    /// Remote address.
    pub address: MacAddr,
    /// RX airtime in microseconds.
    pub duration: u64,
    /// Bytes transmitted.
    pub sent: u32,
    /// Bytes received.
    pub received: u32,
    /// Raw TX rate code.
    pub rate: u32,
    /// TX power.
    pub power: i32,
    /// Received multicast and broadcast frames.
    pub multicast: u32,
}
/// One WMI_UPDATE_STATS_EVENTID. All counts and strides were validated on
/// receipt: the packed array holds every record that the counts name.
///
/// Newer firmware appends tables with counts that this header does not
/// know. They are left out.
/// linux: `ath10k_wmi_tlv_op_pull_fw_stats` ignores what follows too.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Statistics<'a> {
    head: &'a [u8],
    data: &'a [u8],
}
pub(crate) fn array_end(start: usize, count: u32, words: usize, limit: usize) -> Result<usize> {
    let bytes = (count as usize)
        .checked_mul(words)
        .and_then(|x| x.checked_mul(4))
        .ok_or(PROTOCOL)?;
    start
        .checked_add(bytes)
        .filter(|&end| end <= limit)
        .ok_or(PROTOCOL)
}
fn words<const N: usize>(b: &[u8], from: usize) -> [u32; N] {
    core::array::from_fn(|i| b.u32_at(4 * (i + from)))
}
impl<'a> Statistics<'a> {
    fn count(self, index: usize) -> u32 {
        let word = COUNTS[index];
        if self.head.len() >= 4 * (word + 1) {
            self.head.u32_at(4 * word)
        } else {
            0
        }
    }
    pub(super) fn parse(m: Message<'a>) -> Result<Self> {
        let s = Self {
            head: m.value(tag::STATS_EVENT, 28)?,
            data: m.value(ARRAY_BYTE, 0)?,
        };
        if !s.head.len().is_multiple_of(4) {
            return Err(PROTOCOL);
        }
        let mut end = 0;
        for (i, &n) in WORDS.iter().enumerate() {
            end = array_end(end, s.count(i), n, usize::MAX)?;
            if end > s.data.len() {
                return Err(Fault::Table(i as u8, end, s.data.len()).into());
            }
        }
        Ok(s)
    }
    /// Reported statistics selector.
    #[must_use]
    pub fn mask(self) -> Mask {
        Mask(self.head.u32_at(0))
    }
    /// Optional target radio ID.
    #[must_use]
    pub fn radio_id(self) -> Option<u32> {
        (self.head.len() >= 32).then(|| self.head.u32_at(28))
    }
    /// Final-event flag on revisions which supply it.
    #[must_use]
    pub fn last(self) -> Option<bool> {
        (self.head.len() >= 48)
            .then(|| self.head.u32_at(44))
            .filter(|v| v >> 31 != 0)
            .map(|v| v & 1 != 0)
    }
    /// One slice per packed record in a table.
    pub fn records(self, table: Table) -> core::slice::ChunksExact<'a, u8> {
        let i = table as usize;
        let start: usize = WORDS[..i]
            .iter()
            .enumerate()
            .map(|(j, n)| 4 * n * self.count(j) as usize)
            .sum();
        let size = 4 * WORDS[i];
        self.data[start..start + size * self.count(i) as usize].chunks_exact(size)
    }
    /// Radio reports in wire order.
    pub fn radios(self) -> impl ExactSizeIterator<Item = Radio> + 'a {
        self.records(Table::Radio).map(|v| Radio {
            noise: v.u32_at(0).cast_signed(),
            sent: v.u32_at(4),
            received: v.u32_at(8),
            busy: v.u32_at(12),
            cycles: v.u32_at(16),
            errors: v.u32_at(20),
            power: v.u32_at(24),
            tx: words(v, 7),
            rx: words(v, 30),
        })
    }
    /// Virtual interfaces in wire order.
    pub fn interfaces(self) -> impl ExactSizeIterator<Item = Interface> + 'a {
        self.records(Table::Interface).map(|v| Interface {
            vdev: v.u32_at(0),
            snr: words(v, 1).map(u32::cast_signed),
            sent: words(v, 3),
            received: v.u32_at(28),
            retries: words(v, 8),
            failed: words(v, 12),
            counters: words(v, 16),
            rates: words(v, 21),
            beacons: words(v, 31).map(u32::cast_signed),
        })
    }
    /// Peers in wire order.
    pub fn peers(self) -> impl ExactSizeIterator<Item = Peer> + 'a {
        self.records(Table::Peer).map(|v| Peer {
            address: mac(v),
            rssi: v.u32_at(8).cast_signed(),
            tx: v.u32_at(12),
            rx: v.u32_at(16),
        })
    }
    /// Match extension entries by address. A target may split the two
    /// peer tables across separate events.
    pub fn extended(self) -> impl ExactSizeIterator<Item = Extended> + 'a {
        self.records(Table::Extended).map(|v| {
            let upper = v.u32_at(32);
            let high = if upper >> 31 != 0 {
                upper & 0x7fff_ffff
            } else {
                0
            };
            Extended {
                address: mac(v),
                duration: u64::from(v.u32_at(8)) | u64::from(high) << 32,
                sent: v.u32_at(12),
                received: v.u32_at(16),
                rate: v.u32_at(20),
                power: v.u32_at(24).cast_signed(),
                multicast: v.u32_at(28),
            }
        })
    }
}
