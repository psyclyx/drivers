//! IPA 4.x completion and packet records. linux: ipa_status_extract,
//! ipa_endpoint_status_parse and __ipa_parse_frag_pkt.
use crate::{Error, MAX_TAG, MISS, Result};
use hw::ByteSource;
pub mod v5;
/// A status always occupies four doublewords.
pub const SIZE: usize = 32;
/// Status opcode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Opcode {
    /// Normal packet.
    Packet = 1,
    /// New fragmentation rule.
    Fragment = 2,
    /// Dropped packet.
    Dropped = 4,
    /// Suspended packet.
    Suspended = 8,
    /// Hardware log.
    Log = 16,
    /// Decompression record.
    Decompression = 32,
    /// Second-pass packet.
    Second = 64,
}

impl Opcode {
    /// Decode the opcode byte.
    pub fn parse(v: u8) -> Result<Self> {
        Ok(match v {
            1 => Self::Packet,
            2 => Self::Fragment,
            4 => Self::Dropped,
            8 => Self::Suspended,
            16 => Self::Log,
            32 => Self::Decompression,
            64 => Self::Second,
            _ => return Err(Error::Opcode),
        })
    }
    /// This status may carry a packet for its destination.
    pub const fn packet(self) -> bool {
        matches!(
            self,
            Self::Packet | Self::Dropped | Self::Suspended | Self::Second
        )
    }
}
hw::flags! {
    /// Status processing indicators.
    pub struct Mask(u16) {
        /// Fragment processing.
        FRAG_PROCESS = 0, "FRAG_PROCESS";
        /// Filter processing.
        FILTER = 1, "FILT_PROCESS";
        /// Translation processing.
        NAT = 2, "NAT_PROCESS";
        /// Routing.
        ROUTE = 3, "ROUTE_PROCESS";
        /// Valid 48-bit tag.
        TAG = 4, "TAG_VALID";
        /// IP fragment.
        FRAGMENT = 5, "FRAGMENT";
        /// First fragment.
        FIRST = 6, "FIRST_FRAGMENT";
        /// IPv4 packet.
        IPV4 = 7, "V4";
        /// Checksum processing.
        CHECKSUM = 8, "CKSUM_PROCESS";
        /// Aggregation.
        AGGREGATE = 9, "AGGR_PROCESS";
        /// Destination EOT.
        DEST_EOT = 10, "DEST_EOT";
        /// Deaggregation.
        DEAGGREGATE = 11, "DEAGGR_PROCESS";
        /// First deaggregated packet.
        DEAGG_FIRST = 12, "DEAGG_FIRST";
        /// Source EOT.
        SOURCE_EOT = 13, "SRC_EOT";
        /// Previous EOT.
        PREVIOUS_EOT = 14, "PREV_EOT";
        /// Byte limit reached.
        BYTE_LIMIT = 15, "BYTE_LIMIT";
    }
}

/// Pipeline exception.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Exception {
    /// Invalid aggregation.
    Deaggregation,
    /// Unsupported IP type.
    IpType,
    /// Packet length error.
    Length,
    /// Fragment lookup miss.
    FragmentMiss,
    /// Diverted to software.
    SoftwareFilter,
    /// IPv4 translation miss.
    Nat,
    /// IPv6 connection miss.
    Tracking,
    /// Microcontroller exception.
    Microcontroller,
    /// Invalid destination pipe.
    Endpoint,
    /// Header insertion failure.
    Insertion,
    /// Checksum failure.
    Checksum,
    /// Hardware-specific exception.
    Other(u8),
}

hw::bitfield! {
    /// Status word pair zero.
    pub struct Summary(u64) {
        /// Operation.
        OPCODE: [0..8],
        /// Exception code.
        EXCEPTION: [8..16],
        /// Processing flags.
        MASK: [16..32],
        /// Payload bytes.
        LENGTH: [32..48],
        /// Source endpoint.
        SOURCE: [48..53],
        /// Destination endpoint.
        DESTINATION: [56..61],
    }
}

hw::bitfield! {
    /// Status word pair one.
    pub struct Rules(u64) {
        /// Packet metadata.
        METADATA: [0..32],
        /// Filter in SRAM.
        FILTER_LOCAL: [32],
        /// Hashed filter hit.
        FILTER_HASH: [33],
        /// Global filter.
        FILTER_GLOBAL: [34],
        /// Retain header.
        FILTER_RETAIN: [35],
        /// Matched filter.
        FILTER_ID: [36..46],
        /// Route in SRAM.
        ROUTE_LOCAL: [46],
        /// Hashed route hit.
        ROUTE_HASH: [47],
        /// Header processing command.
        UCP: [48],
        /// Routing table index.
        TABLE: [49..54],
        /// Matched route.
        ROUTE_ID: [54..64],
    }
}

hw::bitfield! {
    /// Status word pair two.
    pub struct Tracking(u64) {
        /// Lookup hit.
        HIT: [0],
        /// Table entry.
        INDEX: [1..14],
        /// NAT type.
        KIND: [14..16],
        /// Returned tag.
        TAG: [16..64],
    }
}

hw::bitfield! {
    /// Status word pair three.
    pub struct Timing(u64) {
        /// Sequence number.
        SEQUENCE: [0..8],
        /// Time of day counter.
        TIME: [8..32],
        /// Local header.
        LOCAL: [32],
        /// Header offset.
        OFFSET: [33..43],
        /// Fragment rule hit.
        FRAG_HIT: [43],
        /// Fragment rule index.
        FRAG_RULE: [44..48],
        /// Hardware diagnostic.
        SPECIFIC: [48..64],
    }
}

/// Packet-format status fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet {
    /// Endpoint and packet details.
    pub summary: Summary,
    /// Lookup results.
    pub rules: Rules,
    /// Translation and tag.
    pub tracking: Tracking,
    /// Timing and header information.
    pub timing: Timing,
}

impl Packet {
    /// Create a successful packet status for a simulator or trace fixture.
    pub fn new(source: u8, destination: u8, length: u16, tag: Option<u64>) -> Result<Self> {
        if source >= 32 || destination >= 32 || tag.is_some_and(|v| v > MAX_TAG) {
            return Err(Error::Range);
        }
        let mask = if tag.is_some() { Mask::TAG } else { Mask::NONE };
        let summary = Summary(1)
            .with(Summary::SOURCE, u64::from(source))
            .with(Summary::DESTINATION, u64::from(destination))
            .with(Summary::LENGTH, u64::from(length))
            .with(Summary::MASK, u64::from(mask.0));
        Ok(Self {
            summary,
            rules: Rules(0),
            tracking: Tracking(0).with(Tracking::TAG, tag.unwrap_or_default()),
            timing: Timing(0),
        })
    }
    /// Hardware status bytes.
    pub fn bytes(self) -> [u8; SIZE] {
        let mut out = [0; SIZE];
        for (chunk, word) in out.as_chunks_mut::<8>().0.iter_mut().zip([
            self.summary.0,
            self.rules.0,
            self.tracking.0,
            self.timing.0,
        ]) {
            chunk.copy_from_slice(&word.to_le_bytes());
        }
        out
    }
    /// Processing steps.
    pub const fn mask(self) -> Mask {
        Mask(self.summary.get(Summary::MASK) as u16)
    }
    /// Packet source.
    pub const fn source(self) -> u8 {
        self.summary.get(Summary::SOURCE) as u8
    }
    /// Packet destination.
    pub const fn destination(self) -> u8 {
        self.summary.get(Summary::DESTINATION) as u8
    }
    /// Unpadded packet size.
    pub const fn length(self) -> u16 {
        self.summary.get(Summary::LENGTH) as u16
    }
    /// A processing flag other than TAG_VALID does not signify a tag.
    pub const fn tag(self) -> Option<u64> {
        if self.mask().contains(Mask::TAG) {
            Some(self.tracking.get(Tracking::TAG))
        } else {
            None
        }
    }
    /// Packet processing error if present.
    pub const fn exception(self) -> Option<Exception> {
        Some(match self.summary.get(Summary::EXCEPTION) as u8 {
            0 => return None,
            1 => Exception::Deaggregation,
            4 => Exception::IpType,
            8 => Exception::Length,
            16 => Exception::FragmentMiss,
            32 => Exception::SoftwareFilter,
            64 if self.mask().contains(Mask::IPV4) => Exception::Nat,
            64 => Exception::Tracking,
            128 => Exception::Microcontroller,
            129 => Exception::Endpoint,
            136 => Exception::Insertion,
            229 => Exception::Checksum,
            v => Exception::Other(v),
        })
    }
    /// Hardware reported no routing rule.
    pub const fn missed(self) -> bool {
        self.rules.get(Rules::ROUTE_ID) == MISS as u64
    }
}
/// Fragment-rule installation event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fragment {
    /// Rule index.
    pub rule: u8,
    /// Translation table.
    pub table: bool,
    /// Source pipe.
    pub source: u8,
    /// Exception reported.
    pub exception: bool,
    /// Packet sequence.
    pub sequence: u8,
    /// Source IPv4 address.
    pub source_ip: u32,
    /// Destination IPv4 address.
    pub destination_ip: u32,
    /// Translation mode.
    pub translation: u8,
    /// IP protocol.
    pub protocol: u8,
    /// Fragment ID.
    pub id: u16,
    /// Translated IPv4 address.
    pub translated: u32,
    /// Use SRAM header.
    pub local: bool,
    /// Header offset.
    pub offset: u16,
    /// Destination pipe.
    pub destination: u8,
    /// Checksum difference.
    pub checksum: u16,
    /// Packet metadata.
    pub metadata: u32,
}

impl Fragment {
    fn read(src: &(impl ByteSource + ?Sized), pos: usize) -> Self {
        let first = src.u32_at(pos);
        let aux = src.u16_at(pos + 20);
        Self {
            rule: ((first >> 8) & 15) as u8,
            table: first & (1 << 15) != 0,
            source: ((first >> 16) & 31) as u8,
            exception: first & (1 << 21) != 0,
            sequence: (first >> 24) as u8,
            source_ip: src.u32_at(pos + 4),
            destination_ip: src.u32_at(pos + 8),
            translation: src.u8_at(pos + 12) >> 6,
            protocol: src.u8_at(pos + 13),
            id: src.u16_at(pos + 14),
            translated: src.u32_at(pos + 16),
            local: aux & 1 != 0,
            offset: (aux >> 1) & 0x3ff,
            destination: (aux >> 11) as u8,
            checksum: src.u16_at(pos + 22),
            metadata: src.u32_at(pos + 24),
        }
    }
}
fn status_words(src: &(impl ByteSource + ?Sized), at: usize) -> Result<[u64; 4]> {
    if at > src.len() || src.len() - at < SIZE {
        return Err(Error::Length);
    }
    Ok([0, 8, 16, 24].map(|n| src.u64_at(at + n)))
}
/// One typed status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// Common format including log and decompression opcodes.
    Packet(Opcode, Packet),
    /// New fragment rule.
    Fragment(Fragment),
}
impl Status {
    /// Read a status from a synchronized DMA view or a possibly unaligned slice.
    #[inline]
    pub fn read(src: &(impl ByteSource + ?Sized), at: usize) -> Result<Self> {
        if at > src.len() || src.len() - at < SIZE {
            return Err(Error::Length);
        }
        let op = Opcode::parse(src.u8_at(at))?;
        if op == Opcode::Fragment {
            return Ok(Self::Fragment(Fragment::read(src, at)));
        }
        Ok(Self::Packet(
            op,
            Packet {
                summary: Summary(src.u64_at(at)),
                rules: Rules(src.u64_at(at + 8)),
                tracking: Tracking(src.u64_at(at + 16)),
                timing: Timing(src.u64_at(at + 24)),
            },
        ))
    }
    /// Unpadded payload following this status on the given receiving endpoint.
    pub const fn length(self, endpoint: u8) -> u16 {
        if let Self::Packet(op, packet) = self
            && op.packet()
            && packet.destination() == endpoint
        {
            packet.length()
        } else {
            0
        }
    }
    /// A tag and its source pipe. Check both when matching pipeline fences.
    pub const fn tag(self) -> Option<(u8, u64)> {
        if let Self::Packet(op, packet) = self
            && op.packet()
            && let Some(tag) = packet.tag()
        {
            Some((packet.source(), tag))
        } else {
            None
        }
    }
    /// Apply the AP receive policy to an in-band packet.
    pub const fn deliver(self, endpoint: u8) -> bool {
        if self.length(endpoint) == 0 {
            return false;
        }
        match self {
            Self::Packet(Opcode::Packet | Opcode::Suspended | Opcode::Second, p) => {
                p.tag().is_none()
                    && match p.exception() {
                        None => !p.missed(),
                        Some(Exception::Deaggregation) => false,
                        _ => true,
                    }
            }
            _ => false,
        }
    }
}
/// In-band status stream format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Format {
    /// Receiving endpoint.
    pub endpoint: u8,
    /// Packet-length alignment in bytes.
    pub alignment: u8,
    /// Eight-byte checksum trailer after padded data.
    pub trailer: bool,
}

impl Format {
    /// Payload bound and complete record length in bytes.
    pub const fn span(self, status: Status) -> Result<(usize, usize)> {
        if self.endpoint >= 32 || !self.alignment.is_power_of_two() {
            return Err(Error::Format);
        }
        let n = status.length(self.endpoint) as usize;
        let pad = self.alignment as usize - 1;
        let trailer = if self.trailer && n != 0 { 8 } else { 0 };
        Ok((n, SIZE + ((n + pad) & !pad) + trailer))
    }
    /// Read the next record with checked subranges.
    pub fn split(self, src: &[u8]) -> Result<(Record<'_>, &[u8])> {
        self.record(Status::read(src, 0)?, src)
    }
    /// [`Self::split`] for the IPA 5.5 status layout.
    pub fn split_v5(self, src: &[u8]) -> Result<(Record<'_>, &[u8])> {
        self.record(v5::read(src, 0)?, src)
    }
    fn record(self, status: Status, src: &[u8]) -> Result<(Record<'_>, &[u8])> {
        let (n, total) = self.span(status)?;
        let (record, remaining) = src.split_at_checked(total).ok_or(Error::Length)?;
        let trailer = if self.trailer && n != 0 {
            &record[total - 8..]
        } else {
            &[]
        };
        Ok((
            Record {
                status,
                packet: &record[SIZE..SIZE + n],
                trailer,
            },
            remaining,
        ))
    }
    /// Iterate the full DMA payload until the first error.
    pub const fn records(self, src: &[u8]) -> Records<'_> {
        Records { format: self, src }
    }
}
/// Borrowed record with padding stripped.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record<'a> {
    /// Associated status.
    pub status: Status,
    /// Payload when destined for this endpoint.
    pub packet: &'a [u8],
    /// Optional unparsed checksum trailer.
    pub trailer: &'a [u8],
}
/// In-band status stream iterator.
#[derive(Clone, Debug)]
pub struct Records<'a> {
    format: Format,
    src: &'a [u8],
}
impl<'a> Iterator for Records<'a> {
    type Item = Result<Record<'a>>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.src.is_empty() {
            return None;
        }
        let src = core::mem::take(&mut self.src);
        Some(self.format.split(src).map(|(record, remaining)| {
            self.src = remaining;
            record
        }))
    }
}
