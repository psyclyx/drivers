//! MAP v5 coalescing extension. Consecutive packets of equal total length
//! form one numbered-length object. All six bitmap bytes form one
//! packet-indexed error vector independent of length boundaries.
use crate::{Error, Result, short};
/// Maximum number of length entries.
pub const ENTRIES: usize = 6;
/// Maximum number of packets in a single aggregate.
pub const PACKETS: u8 = 48;
/// One length and packet count in wire order.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Pair {
    /// Complete size of each restored IP packet.
    pub length: u16,
    /// Number of consecutive packets of this size.
    pub packets: u8,
}
/// Device closure and checksum metadata.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Status {
    /// Hardware marks checksums valid.
    pub valid: bool,
    /// Packet-indexed checksum failure bits, least significant bit first.
    pub errors: u64,
    /// Coalescing close type.
    pub reason: u8,
    /// Close value, for example a hardware packet limit.
    pub value: u8,
    /// Virtual channel ID.
    pub channel: u8,
}
/// A structurally checked v5 coalescing extension.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Coalesced {
    status: Status,
    pairs: [Pair; ENTRIES],
    count: u8,
    packets: u8,
}
impl Coalesced {
    /// Bytes between the common MAP header and the shared IP template.
    pub const BYTES: usize = 28;
    /// Extension type in bits 7 to 1.
    pub const TYPE: u8 = 1;
    /// Check entry count, packet count and all field widths.
    pub fn new(status: Status, entries: &[Pair]) -> Result<Self> {
        if entries.is_empty()
            || entries.len() > ENTRIES
            || status.reason >= 16
            || status.value >= 16
            || status.channel >= 16
        {
            return Err(Error::Coalescing);
        }
        let mut packets = 0u8;
        let mut pairs = [Pair::default(); ENTRIES];
        for (i, p) in entries.iter().enumerate() {
            if p.length == 0 || p.packets == 0 || p.packets > PACKETS - packets {
                return Err(Error::Coalescing);
            }
            packets += p.packets;
            pairs[i] = *p;
        }
        if status.errors >> packets != 0 {
            return Err(Error::Coalescing);
        }
        Ok(Self {
            status,
            pairs,
            count: entries.len() as u8,
            packets,
        })
    }
    /// Read the extension without requiring an IP parser.
    pub fn read(bytes: &[u8; Self::BYTES]) -> Result<Self> {
        if bytes[0] != Self::TYPE << 1 {
            return Err(Error::Extension);
        }
        let count = usize::from(bytes[1] >> 4 & 7);
        if !(1..=ENTRIES).contains(&count) {
            return Err(Error::Coalescing);
        }
        let mut entries = [Pair::default(); ENTRIES];
        let mut errors = 0;
        for (i, p) in entries.iter_mut().enumerate() {
            let at = 4 + 4 * i;
            *p = Pair {
                length: short(bytes, at),
                packets: bytes[at + 3],
            };
            if i >= count && p.packets != 0 {
                return Err(Error::Coalescing);
            }
            errors |= u64::from(bytes[at + 2]) << (8 * i);
        }
        Self::new(
            Status {
                valid: bytes[1] & 0x80 != 0,
                errors,
                reason: bytes[2] & 15,
                value: bytes[2] >> 4,
                channel: bytes[3] >> 4,
            },
            &entries[..count],
        )
    }
    /// Encode the fixed-size header with unused lengths cleared.
    pub fn bytes(self) -> [u8; Self::BYTES] {
        let mut bytes = [0; Self::BYTES];
        bytes[0] = Self::TYPE << 1;
        bytes[1] = self.count << 4 | u8::from(self.status.valid) << 7;
        bytes[2] = self.status.reason | self.status.value << 4;
        bytes[3] = self.status.channel << 4;
        for (i, p) in self.pairs.iter().enumerate() {
            let at = 4 + 4 * i;
            bytes[at..at + 2].copy_from_slice(&p.length.to_be_bytes());
            bytes[at + 2] = (self.status.errors >> (8 * i)) as u8;
            bytes[at + 3] = p.packets;
        }
        bytes
    }
    /// Complete closure metadata.
    pub const fn status(self) -> Status {
        self.status
    }
    /// Ordered length groups.
    pub fn entries(&self) -> &[Pair] {
        &self.pairs[..self.count as usize]
    }
    /// Number of IP packets represented by this header.
    pub const fn packets(self) -> u8 {
        self.packets
    }
    /// Linux single-packet checksum erratum. The transport checksum must
    /// be verified separately on these completion modes.
    pub const fn recheck(self) -> bool {
        self.packets == 1
            && (self.status.reason == 4
                || (self.status.reason == 3 && self.status.value >= 1 && self.status.value <= 3))
    }
    /// Check the entire aggregate before delivering any segment. `headers`
    /// is the total IP and transport header length stored once at the front
    /// of the MAP payload. `bytes` excludes MAP headers and padding.
    pub fn segments(self, headers: usize, bytes: usize) -> Result<Segments> {
        if headers == 0 || headers > bytes || bytes > usize::from(u16::MAX) {
            return Err(Error::Geometry);
        }
        let mut total = headers;
        for p in self.entries() {
            let n = usize::from(p.length)
                .checked_sub(headers)
                .ok_or(Error::Geometry)?;
            total += n * usize::from(p.packets);
        }
        if total != bytes {
            return Err(Error::Geometry);
        }
        Ok(Segments {
            coal: self,
            headers: headers as u16,
            index: 0,
            entry: 0,
            in_entry: 0,
            offset: 0,
        })
    }
}
/// One segment within a prevalidated MAP packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Segment {
    /// Zero-based packet number.
    pub index: u8,
    /// Zero-based length entry.
    pub entry: u8,
    /// Complete packet bytes after reconstruction.
    pub length: u16,
    /// Payload start relative to the shared IP header.
    pub start: u16,
    /// Number of transport payload bytes.
    pub data: u16,
    /// Payload bytes preceding this segment, used for TCP sequence numbers.
    pub offset: u16,
    /// The hardware signaled a checksum failure.
    pub error: bool,
    /// Last packet in this aggregate.
    pub last: bool,
}
/// Iterate packet positions without touching payload bytes.
#[derive(Clone, Debug)]
pub struct Segments {
    coal: Coalesced,
    headers: u16,
    index: u8,
    entry: u8,
    in_entry: u8,
    offset: u16,
}
impl Iterator for Segments {
    type Item = Segment;
    fn next(&mut self) -> Option<Self::Item> {
        if self.index >= self.coal.packets {
            return None;
        }
        let p = self.coal.pairs[self.entry as usize];
        let data = p.length - self.headers;
        let result = Segment {
            index: self.index,
            entry: self.entry,
            length: p.length,
            start: self.headers + self.offset,
            data,
            offset: self.offset,
            error: self.coal.status.errors & (1 << self.index) != 0,
            last: self.index + 1 == self.coal.packets,
        };
        self.index += 1;
        self.in_entry += 1;
        self.offset += data;
        if self.in_entry == p.packets {
            self.entry += 1;
            self.in_entry = 0;
        }
        Some(result)
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = usize::from(self.coal.packets - self.index);
        (n, Some(n))
    }
}
impl ExactSizeIterator for Segments {}
impl core::iter::FusedIterator for Segments {}
/// One GRO-compatible run or a single checksum-error packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Run {
    /// Position of the first packet.
    pub first: Segment,
    /// Number of packets with a common payload size.
    pub count: u8,
    /// Total transport payload bytes in the run.
    pub bytes: u16,
    /// The run ends at the last packet in the aggregate.
    pub last: bool,
}
impl Segments {
    /// Consume the next same-length group. Failed packets are isolated
    /// so that a checksum error cannot be hidden by grouping.
    pub fn next_run(&mut self) -> Option<Run> {
        let first = self.next()?;
        let mut run = Run {
            first,
            count: 1,
            bytes: first.data,
            last: first.last,
        };
        if !first.error {
            loop {
                let mut probe = self.clone();
                let Some(item) = probe.next() else {
                    break;
                };
                if item.entry != first.entry || item.error {
                    break;
                }
                run.count += 1;
                run.bytes += item.data;
                run.last = item.last;
                *self = probe;
            }
        }
        Some(run)
    }
}
