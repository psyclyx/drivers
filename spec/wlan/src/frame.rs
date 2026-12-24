//! MAC framing, management body and A-MSDU readers.
//! linux: `net/wireless/util.c` ieee80211_hdrlen,
//! ieee80211_data_to_8023_exthdr and ieee80211_amsdu_to_8023s.
use crate::{Elements, Error, Id, Result};
use hw::ByteSource;

/// Frame control in host order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Control(pub u16);
impl Control {
    /// Frame type, zero through three.
    pub const fn kind(self) -> u8 {
        ((self.0 >> 2) & 3) as u8
    }
    /// Subtype within the frame type.
    pub const fn subtype(self) -> u8 {
        ((self.0 >> 4) & 15) as u8
    }
    /// To DS and From DS in bits zero and one.
    pub const fn distribution(self) -> u8 {
        ((self.0 >> 8) & 3) as u8
    }
    /// Data header carries a QoS field.
    pub const fn qos(self) -> bool {
        self.kind() == 2 && self.0 & 0x80 != 0
    }
    /// Frame uses protected payload semantics.
    pub const fn protected(self) -> bool {
        self.0 & 0x4000 != 0
    }
    /// MAC header length including A4, QoS and optional HT control.
    pub const fn length(self) -> usize {
        let ht = if self.0 & 0x8000 != 0 { 4 } else { 0 };
        match self.kind() {
            0 => 24 + ht,
            1 => {
                if self.0 & 0xe0 == 0xc0 {
                    10
                } else {
                    16
                }
            }
            2 => {
                let base = if self.distribution() == 3 { 30 } else { 24 };
                if self.qos() { base + 2 + ht } else { base }
            }
            _ => 4,
        }
    }
}

/// An MPDU without FCS or hardware padding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame<'a> {
    control: Control,
    header: &'a [u8],
    payload: &'a [u8],
}
impl<'a> Frame<'a> {
    /// Check the protocol version and header before accessing fields.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        Self::with_padding(bytes, false)
    }
    /// Handle hardware that pads the MAC header to four bytes before
    /// the payload (radiotap DATAPAD). The returned header excludes
    /// any alignment bytes.
    pub fn with_padding(bytes: &'a [u8], padded: bool) -> Result<Self> {
        if bytes.len() < 2 {
            return Err(Error::Short);
        }
        let control = Control(bytes.u16_at(0));
        if control.0 & 3 != 0 {
            return Err(Error::Unsupported);
        }
        let (header, payload) = bytes
            .split_at_checked(control.length())
            .ok_or(Error::Short)?;
        let payload = if padded && !payload.is_empty() {
            let pad = header.len().next_multiple_of(4) - header.len();
            payload.get(pad..).ok_or(Error::Short)?
        } else {
            payload
        };
        Ok(Self {
            control,
            header,
            payload,
        })
    }
    /// Type, subtype and flags.
    pub const fn control(&self) -> Control {
        self.control
    }
    /// Full MAC header.
    pub const fn header(&self) -> &'a [u8] {
        self.header
    }
    /// Remaining bytes. These may be ciphertext.
    pub const fn payload(&self) -> &'a [u8] {
        self.payload
    }
    /// Sequence number and fragment number.
    pub fn sequence(&self) -> Option<(u16, u8)> {
        if !matches!(self.control.kind(), 0 | 2) {
            return None;
        }
        let seq = self.header.u16_at(22);
        Some((seq >> 4, (seq & 15) as u8))
    }
    /// QoS control word, when present.
    pub fn qos(&self) -> Option<u16> {
        self.control.qos().then(|| {
            self.header.u16_at(if self.control.distribution() == 3 {
                30
            } else {
                24
            })
        })
    }
    /// Destination and source in Ethernet order. This resolves the
    /// address permutations of the four DS combinations.
    pub fn addresses(&self) -> Option<([u8; 6], [u8; 6])> {
        if !matches!(self.control.kind(), 0 | 2) {
            return None;
        }
        let (to, from) = match self.control.distribution() {
            0 => (4, 10),
            1 => (16, 10),
            2 => (4, 16),
            // Only data has a fourth address. Others can claim it all the same.
            _ if self.header.len() < 30 => return None,
            _ => (16, 24),
        };
        Some((self.header.array_at(to), self.header.array_at(from)))
    }
    /// BSSID when the frame represents one basic service set.
    pub fn bssid(&self) -> Option<[u8; 6]> {
        if !matches!(self.control.kind(), 0 | 2) {
            return None;
        }
        let at = match self.control.distribution() {
            0 => 16,
            1 => 4,
            2 => 10,
            _ => return None,
        };
        Some(self.header.array_at(at))
    }
    /// Extract a complete clear data payload. Protected, fragmented
    /// and null-data frames require separate processing.
    pub fn data(&self) -> Result<Data<'a>> {
        if self.control.kind() != 2
            || self.control.0 & 0x4440 != 0
            || self.header.u16_at(22) & 15 != 0
        {
            return Err(Error::Unsupported);
        }
        if self.qos().is_some_and(|q| q & 0x80 != 0) {
            return Ok(Data::Aggregate(Aggregate::new(self.payload)?));
        }
        let (destination, source) = self.addresses().ok_or(Error::Malformed)?;
        Ok(Data::Single(Msdu {
            destination,
            source,
            body: self.payload,
        }))
    }
    /// Parse the fixed part of a beacon or probe response and validate
    /// the complete IE stream.
    pub fn beacon(&self) -> Result<Beacon<'a>> {
        if self.control.kind() != 0
            || !matches!(self.control.subtype(), 5 | 8)
            || self.control.protected()
        {
            return Err(Error::Unsupported);
        }
        let (head, ies) = self.payload.split_first_chunk::<12>().ok_or(Error::Short)?;
        let mut ssid = None;
        for item in Elements::new(ies) {
            let item = item?;
            if item.id() == Id::SSID {
                if item.len() > 32 || ssid.is_some() {
                    return Err(Error::Malformed);
                }
                ssid = item.body();
            }
        }
        Ok(Beacon {
            bssid: self.bssid().ok_or(Error::Malformed)?,
            timestamp: head.u64_at(0),
            interval: head.u16_at(8),
            capabilities: head.u16_at(10),
            ssid,
            ies,
        })
    }
}

/// Beacon and probe response body.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Beacon<'a> {
    /// Basic service set address.
    pub bssid: [u8; 6],
    /// Advertised TSF.
    pub timestamp: u64,
    /// Interval in units of 1024 microseconds.
    pub interval: u16,
    /// Capability flags.
    pub capabilities: u16,
    /// The SSID element, possibly empty.
    pub ssid: Option<&'a [u8]>,
    /// Validated information elements.
    pub ies: &'a [u8],
}

/// A decoded data field.
#[derive(Debug, Clone)]
pub enum Data<'a> {
    /// One MSDU.
    Single(Msdu<'a>),
    /// A validated sequence of A-MSDU subframes.
    Aggregate(Aggregate<'a>),
}

/// Ethernet addresses and an LLC payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Msdu<'a> {
    /// Destination MAC.
    pub destination: [u8; 6],
    /// Source MAC.
    pub source: [u8; 6],
    /// Encapsulated payload.
    pub body: &'a [u8],
}

const RFC1042: [u8; 6] = [0xaa, 0xaa, 3, 0, 0, 0];
const BRIDGE: [u8; 6] = [0xaa, 0xaa, 3, 0, 0, 0xf8];
impl Msdu<'_> {
    /// Convert to Ethernet, retaining non-SNAP LLC and RFC 1042 IPX
    /// and AARP as 802.3 length-framed packets.
    pub fn ethernet(&self, out: &mut [u8]) -> Result<usize> {
        let mut payload = self.body;
        let mut protocol = None;
        if payload.len() >= 8 {
            let code = u16::from_be_bytes([payload[6], payload[7]]);
            if payload[..6] == BRIDGE
                || (payload[..6] == RFC1042 && !matches!(code, 0x8137 | 0x80f3))
            {
                protocol = Some(code);
                payload = &payload[8..];
            }
        }
        let field = match protocol {
            Some(code) => code,
            None => u16::try_from(payload.len()).map_err(|_| Error::Malformed)?,
        };
        let n = 14 + payload.len();
        let dst = out.get_mut(..n).ok_or(Error::Space)?;
        dst[..6].copy_from_slice(&self.destination);
        dst[6..12].copy_from_slice(&self.source);
        dst[12..14].copy_from_slice(&field.to_be_bytes());
        dst[14..].copy_from_slice(payload);
        Ok(n)
    }
}

/// Write a standard LLC/SNAP header for an Ethernet II payload.
pub const fn snap(ethertype: u16) -> [u8; 8] {
    let oui = if matches!(ethertype, 0x8137 | 0x80f3) {
        0xf8
    } else {
        0
    };
    let [hi, lo] = ethertype.to_be_bytes();
    [0xaa, 0xaa, 3, 0, 0, oui, hi, lo]
}

/// A-MSDU subframes. Validate the entire aggregate before delivering
/// any part of it.
#[derive(Debug, Clone)]
pub struct Aggregate<'a>(&'a [u8]);
impl<'a> Aggregate<'a> {
    /// Check lengths, inter-frame padding and unexpected RFC 1042
    /// encapsulation in the destination field.
    pub fn new(bytes: &'a [u8]) -> Result<Self> {
        if bytes.is_empty() {
            return Err(Error::Short);
        }
        let mut current = bytes;
        while !current.is_empty() {
            let (_, next) = subframe(current)?;
            current = next;
        }
        Ok(Self(bytes))
    }
}
fn subframe(bytes: &[u8]) -> Result<(Msdu<'_>, &[u8])> {
    let (head, payload) = bytes.split_first_chunk::<14>().ok_or(Error::Short)?;
    let length = usize::from(u16::from_be_bytes([head[12], head[13]]));
    let destination = head.array_at(0);
    if destination == RFC1042 || length == 0 {
        return Err(Error::Malformed);
    }
    let (body, mut rest) = payload.split_at_checked(length).ok_or(Error::Short)?;
    if !rest.is_empty() {
        let padding = (14 + length).next_multiple_of(4) - (14 + length);
        if rest.len() <= padding {
            return Err(Error::Short);
        }
        rest = &rest[padding..];
    }
    Ok((
        Msdu {
            destination,
            source: head.array_at(6),
            body,
        },
        rest,
    ))
}
impl<'a> Iterator for Aggregate<'a> {
    type Item = Msdu<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        let (part, rest) = subframe(self.0).ok()?;
        self.0 = rest;
        Some(part)
    }
}
impl core::iter::FusedIterator for Aggregate<'_> {}

/// Build an A-MSDU in caller storage. Each successful push adds only
/// the padding needed *before* this subframe, leaving the last one
/// unpadded. A failed push preserves the previous complete aggregate.
///
/// linux: net/mac80211/tx.c ieee80211_amsdu_aggregate.
pub struct AggregateBuilder<'a> {
    dst: &'a mut [u8],
    len: usize,
}
impl<'a> AggregateBuilder<'a> {
    /// Empty aggregate. Supply at most the negotiated maximum length.
    pub const fn new(dst: &'a mut [u8]) -> Self {
        Self { dst, len: 0 }
    }
    /// Encoded bytes, including any inter-frame padding.
    pub fn bytes(&self) -> &[u8] {
        &self.dst[..self.len]
    }
    /// Consume the builder and return the complete aggregate.
    pub fn finish(self) -> Result<&'a [u8]> {
        if self.len == 0 {
            return Err(Error::Short);
        }
        Ok(&self.dst[..self.len])
    }
    /// Append one encapsulated MSDU.
    pub fn push(&mut self, m: Msdu<'_>) -> Result<()> {
        self.append(m.destination, m.source, &[], m.body)
    }
    /// Append one Ethernet II frame, adding the matching LLC/SNAP
    /// encapsulation. Supply destination and source followed by
    /// EtherType and body, without FCS.
    pub fn ethernet(&mut self, packet: &[u8]) -> Result<()> {
        let (head, body) = packet.split_first_chunk::<14>().ok_or(Error::Short)?;
        let ethertype = u16::from_be_bytes([head[12], head[13]]);
        if ethertype < 0x0600 {
            return Err(Error::Unsupported);
        }
        self.append(head.array_at(0), head.array_at(6), &snap(ethertype), body)
    }
    fn append(&mut self, da: [u8; 6], sa: [u8; 6], prefix: &[u8], body: &[u8]) -> Result<()> {
        let n = prefix.len() + body.len();
        let size = u16::try_from(n).map_err(|_| Error::Malformed)?;
        if size == 0 || da == RFC1042 {
            return Err(Error::Malformed);
        }
        let start = self.len.next_multiple_of(4);
        let end = start + 14 + n;
        if end > self.dst.len() {
            return Err(Error::Space);
        }
        self.dst[self.len..start].fill(0);
        let d = &mut self.dst[start..end];
        d[..6].copy_from_slice(&da);
        d[6..12].copy_from_slice(&sa);
        d[12..14].copy_from_slice(&size.to_be_bytes());
        d[14..14 + prefix.len()].copy_from_slice(prefix);
        d[14 + prefix.len()..].copy_from_slice(body);
        self.len = end;
        Ok(())
    }
}
