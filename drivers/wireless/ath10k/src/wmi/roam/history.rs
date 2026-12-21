//! WMI_ROAM_SCAN_STATS_EVENTID. Optional columns are independent and
//! flattened variable-length columns share a separate count per scan.
//! linux: wmi_unified_tlv.c extract_roam_scan_stats_res_evt_tlv.
use super::{
    ARRAY_FIXED_STRUCT, ARRAY_UINT32, ByteSource, MacAddr, Message, PROTOCOL, Result, tag,
};
use crate::wmi::{event::vdev, mac, malformed};
use qca_fw::wmi::Tlvs;

const TYPES: [u16; 13] = [
    ARRAY_UINT32,
    ARRAY_FIXED_STRUCT,
    ARRAY_UINT32,
    ARRAY_UINT32,
    ARRAY_FIXED_STRUCT,
    ARRAY_UINT32,
    ARRAY_FIXED_STRUCT,
    ARRAY_UINT32,
    ARRAY_FIXED_STRUCT,
    ARRAY_FIXED_STRUCT,
    ARRAY_UINT32,
    ARRAY_UINT32,
    ARRAY_UINT32,
];
struct Columns<'a>([&'a [u8]; 13]);
impl<'a> Columns<'a> {
    fn parse(body: &'a [u8], n: usize) -> Result<Self> {
        let mut fields = Self([&[]; 13]);
        let mut total = 0;
        let mut channels = 0;
        for (i, tlv) in Tlvs::new(body).skip(1).take(TYPES.len()).enumerate() {
            let tlv = tlv.map_err(malformed)?;
            if tlv.tag != TYPES[i] {
                return Err(PROTOCOL);
            }
            let width = if tlv.tag == ARRAY_FIXED_STRUCT { 8 } else { 4 };
            let count = match i {
                3 => channels,
                9.. => total,
                _ => n,
            };
            if !tlv.value.is_empty() && tlv.value.len() != width * count {
                return Err(PROTOCOL);
            }
            fields.0[i] = tlv.value;
            if i == 2 {
                channels = fields.sum(2, 50)?;
            } else if i == 7 {
                total = fields.sum(7, 4)?;
            }
        }
        Ok(fields)
    }
    fn sum(&self, col: usize, max: u32) -> Result<usize> {
        self.0[col]
            .as_chunks::<4>()
            .0
            .iter()
            .try_fold(0usize, |total, b| {
                let n = u32::from_le_bytes(*b);
                if n > max {
                    Err(PROTOCOL)
                } else {
                    Ok(total + n as usize)
                }
            })
    }
    fn field<const N: usize>(&self, index: usize, row: usize) -> Option<&'a [u8]> {
        self.0[index].get(row * N..row * N + N)
    }
    fn word(&self, index: usize, row: usize) -> Option<u32> {
        self.field::<4>(index, row).map(|v| v.u32_at(0))
    }
    fn addr(&self, index: usize, row: usize) -> Option<MacAddr> {
        self.field::<8>(index, row).map(mac)
    }
}
/// A candidate from a recorded scan. A missing column is left unknown.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Candidate {
    /// Candidate address.
    pub bssid: Option<MacAddr>,
    /// Firmware score.
    pub score: Option<u32>,
    /// Channel frequency in MHz.
    pub frequency: Option<u32>,
    /// Signal in firmware units.
    pub signal: Option<i32>,
}
/// One roam scan and its matching candidate and frequency rows.
pub struct Entry<'a> {
    /// Scan client ID.
    pub client: Option<u32>,
    /// Firmware clock at scan start.
    pub timestamp: Option<u64>,
    /// Associated address at scan start.
    pub old: Option<MacAddr>,
    /// New address after roaming.
    pub new: Option<MacAddr>,
    /// Handoff outcome.
    pub success: Option<bool>,
    /// Trigger reason and associated value.
    pub trigger: Option<[u32; 2]>,
    /// Number of scanned channels.
    pub channel_count: Option<u32>,
    frequencies: &'a [u8],
    candidates: [Option<Candidate>; 4],
}
impl<'a> Entry<'a> {
    /// Scanned channel frequencies in MHz, when provided.
    pub fn frequencies(&self) -> impl ExactSizeIterator<Item = u32> + 'a {
        self.frequencies
            .as_chunks::<4>()
            .0
            .iter()
            .copied()
            .map(u32::from_le_bytes)
    }
    /// APs discovered by this scan.
    pub fn candidates(&self) -> impl Iterator<Item = Candidate> + '_ {
        self.candidates.iter().flatten().copied()
    }
}
/// Up to five recorded roam scans.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct History<'a> {
    /// Station vdev.
    pub vdev: u8,
    n: usize,
    body: &'a [u8],
}
impl<'a> History<'a> {
    pub(in crate::wmi) fn parse(m: Message<'a>) -> Result<Self> {
        let head = Tlvs::new(m.body)
            .next()
            .ok_or(PROTOCOL)?
            .map_err(malformed)?;
        if head.tag != tag::ROAM_SCAN_STATS_EVENT || head.value.len() < 8 {
            return Err(PROTOCOL);
        }
        let n = head.value.u32_at(4) as usize;
        if n > 5 {
            return Err(PROTOCOL);
        }
        Columns::parse(m.body, n)?;
        Ok(Self {
            vdev: vdev(head.value)?,
            n,
            body: m.body,
        })
    }
    /// Recorded scans in wire order.
    pub fn scans(self) -> impl ExactSizeIterator<Item = Entry<'a>> + 'a {
        // Reconstruct the index only when a caller wants this event. This
        // keeps thirteen fat pointers out of every WMI event.
        let mut arrays = Tlvs::new(self.body).flatten().skip(1);
        let fields = Columns(core::array::from_fn(|_| {
            arrays.next().map_or(&[][..], |tlv| tlv.value)
        }));
        let mut channel = 0;
        let mut candidate = 0;
        (0..self.n).map(move |i| {
            let channel_count = fields.word(2, i);
            let n = channel_count.unwrap_or(0) as usize;
            let frequencies = fields.0[3]
                .get(4 * channel..4 * (channel + n))
                .unwrap_or_default();
            channel += n;
            let count = fields.word(7, i).unwrap_or(0) as usize;
            let candidates = core::array::from_fn(|j| {
                (j < count).then(|| Candidate {
                    bssid: fields.addr(9, candidate + j),
                    score: fields.word(10, candidate + j),
                    frequency: fields.word(11, candidate + j),
                    signal: fields.word(12, candidate + j).map(u32::cast_signed),
                })
            });
            candidate += count;
            Entry {
                client: fields.word(0, i),
                timestamp: fields.field::<8>(1, i).map(|v| v.u64_at(0)),
                old: fields.addr(4, i),
                new: fields.addr(6, i),
                success: fields.word(5, i).map(|v| v != 0),
                trigger: fields.field::<8>(8, i).map(|v| [v.u32_at(0), v.u32_at(4)]),
                channel_count,
                frequencies,
                candidates,
            }
        })
    }
}
