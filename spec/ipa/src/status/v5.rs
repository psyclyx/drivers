//! IPA 5.5 packet status. Endpoint numbers grew to eight bits, which moved
//! the route result and the destination, and a tag has 36 bits.
//!
//! [`read`] returns the common [`Status`], so packet policy and the record
//! stream do not depend on the generation.
//!
//! linux: ipa_status_extract and the downstream ipahal.c,
//! ipa_pkt_status_parse_v5_5 with ipahal_i.h, ipa_gen_pkt_status_hw_v5_5. Linux
//! reads the tag as 48 bits. The top 12 are traffic classes here.
use super::{Fragment, Mask, Opcode, Packet as Legacy, Rules, SIZE, Status, Summary, Timing};
use super::{Tracking, status_words};
use crate::{Error, Result};
use hw::ByteSource;
/// Largest tag this status returns.
pub const MAX_TAG: u64 = (1 << 36) - 1;
hw::bitfield! {
    /// Status word pair zero.
    pub struct Head(u64) {
        /// Operation.
        OPCODE: [0..8],
        /// Exception code.
        EXCEPTION: [8..16],
        /// Processing flags.
        MASK: [16..32],
        /// Payload bytes.
        LENGTH: [32..48],
        /// Source endpoint.
        SOURCE: [48..56],
        /// Route in SRAM.
        ROUTE_LOCAL: [59],
        /// Hashed route hit.
        ROUTE_HASH: [60],
    }
}
hw::bitfield! {
    /// Status word pair one.
    pub struct Lookup(u64) {
        /// Packet metadata, filter flags and filter identifier, as before.
        FILTER: [0..46],
        /// Routing table index.
        TABLE: [46..54],
        /// Matched route.
        ROUTE_ID: [54..64],
    }
}
hw::bitfield! {
    /// Status word pair two.
    pub struct Mark(u64) {
        /// Translation result, as before.
        LOOKUP: [0..16],
        /// Returned tag.
        TAG: [16..52],
        /// Traffic class after policing.
        EGRESS: [52..58],
        /// Traffic class on arrival.
        INGRESS: [58..64],
    }
}
hw::bitfield! {
    /// Status word pair three.
    pub struct Tail(u64) {
        /// Sequence, time, header and fragment results, as before.
        TIMING: [0..48],
        /// Destination endpoint.
        DESTINATION: [48..56],
        /// Hardware diagnostic.
        SPECIFIC: [56..60],
        /// Translation exception suppressed.
        SUPPRESSED: [60],
        /// Traffic policing applied.
        POLICED: [61],
        /// Time to live decremented.
        TTL: [62],
        /// Header processing command.
        UCP: [63],
    }
}
hw::flags! {
    /// Status processing indicators that differ from [`Mask`].
    pub struct Extra(u16) {
        /// An aggregation frame was opened.
        OPENED = 10, "OPENED_FRAME";
        /// Reflective QoS, non-access stratum.
        FLOW_NAS = 14, "RQOS_NAS";
        /// Reflective QoS, access stratum.
        FLOW_AS = 15, "RQOS_AS";
    }
}
/// Packet-format status in the 5.5 layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet {
    /// Endpoint and packet details.
    pub head: Head,
    /// Lookup results.
    pub lookup: Lookup,
    /// Translation, tag and traffic classes.
    pub mark: Mark,
    /// Timing, header and destination.
    pub tail: Tail,
}
impl Packet {
    /// Create a successful packet status for a simulator or trace fixture.
    pub fn new(source: u8, destination: u8, length: u16, tag: Option<u64>) -> Result<Self> {
        if tag.is_some_and(|v| v > MAX_TAG) {
            return Err(Error::Range);
        }
        let mask = if tag.is_some() { Mask::TAG } else { Mask::NONE };
        Ok(Self {
            head: Head(1)
                .with(Head::SOURCE, u64::from(source))
                .with(Head::LENGTH, u64::from(length))
                .with(Head::MASK, u64::from(mask.0)),
            lookup: Lookup(0),
            mark: Mark(0).with(Mark::TAG, tag.unwrap_or_default()),
            tail: Tail(0).with(Tail::DESTINATION, u64::from(destination)),
        })
    }
    /// Read the raw fields without checking the opcode.
    pub fn read(src: &(impl ByteSource + ?Sized), at: usize) -> Result<Self> {
        let [head, lookup, mark, tail] = status_words(src, at)?;
        Ok(Self {
            head: Head(head),
            lookup: Lookup(lookup),
            mark: Mark(mark),
            tail: Tail(tail),
        })
    }
    /// Hardware status bytes.
    pub fn bytes(self) -> [u8; SIZE] {
        let mut out = [0; SIZE];
        let words = [self.head.0, self.lookup.0, self.mark.0, self.tail.0];
        for (chunk, word) in out.as_chunks_mut::<8>().0.iter_mut().zip(words) {
            chunk.copy_from_slice(&word.to_le_bytes());
        }
        out
    }
    /// The fields both generations report. Fails with [`Error::Range`] for an
    /// endpoint or table above 31, which the common record cannot name.
    /// Traffic classes, policing and [`Extra`] stay in this type only.
    pub fn common(self) -> Result<Legacy> {
        let source = self.head.get(Head::SOURCE);
        let destination = self.tail.get(Tail::DESTINATION);
        let table = self.lookup.get(Lookup::TABLE);
        if source >= 32 || destination >= 32 || table >= 32 {
            return Err(Error::Range);
        }
        let extra = u64::from((Extra::OPENED | Extra::FLOW_NAS | Extra::FLOW_AS).0);
        Ok(Legacy {
            summary: Summary(0)
                .with(Summary::OPCODE, self.head.get(Head::OPCODE))
                .with(Summary::EXCEPTION, self.head.get(Head::EXCEPTION))
                .with(Summary::MASK, self.head.get(Head::MASK) & !extra)
                .with(Summary::LENGTH, self.head.get(Head::LENGTH))
                .with(Summary::SOURCE, source)
                .with(Summary::DESTINATION, destination),
            rules: Rules(self.lookup.get(Lookup::FILTER))
                .with(Rules::ROUTE_LOCAL, self.head.get(Head::ROUTE_LOCAL))
                .with(Rules::ROUTE_HASH, self.head.get(Head::ROUTE_HASH))
                .with(Rules::UCP, self.tail.get(Tail::UCP))
                .with(Rules::TABLE, table)
                .with(Rules::ROUTE_ID, self.lookup.get(Lookup::ROUTE_ID)),
            tracking: Tracking(self.mark.get(Mark::LOOKUP))
                .with(Tracking::TAG, self.mark.get(Mark::TAG)),
            timing: Timing(self.tail.get(Tail::TIMING))
                .with(Timing::SPECIFIC, self.tail.get(Tail::SPECIFIC)),
        })
    }
}
fn fragment(w: [u64; 4]) -> Fragment {
    let bits = |i: usize, at: u32, n: u32| (w[i] >> at) & ((1 << n) - 1);
    Fragment {
        rule: bits(0, 8, 4) as u8,
        exception: bits(0, 14, 1) != 0,
        table: bits(0, 15, 1) != 0,
        source: bits(0, 16, 8) as u8,
        sequence: bits(0, 24, 8) as u8,
        source_ip: bits(0, 32, 32) as u32,
        destination_ip: bits(1, 0, 32) as u32,
        translation: bits(1, 38, 2) as u8,
        protocol: bits(1, 40, 8) as u8,
        id: bits(1, 48, 16) as u16,
        translated: bits(2, 0, 32) as u32,
        offset: bits(2, 32, 10) as u16,
        checksum: bits(2, 48, 16) as u16,
        metadata: bits(3, 0, 32) as u32,
        destination: bits(3, 48, 8) as u8,
        local: bits(3, 63, 1) != 0,
    }
}
/// Read a status from a synchronized DMA view or a possibly unaligned slice.
#[inline]
pub fn read(src: &(impl ByteSource + ?Sized), at: usize) -> Result<Status> {
    let words = status_words(src, at)?;
    let op = Opcode::parse(words[0] as u8)?;
    if op == Opcode::Fragment {
        return Ok(Status::Fragment(fragment(words)));
    }
    Ok(Status::Packet(op, Packet::read(src, at)?.common()?))
}
