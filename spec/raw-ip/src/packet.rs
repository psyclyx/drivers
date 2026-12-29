//! Network-order fields on unaligned DMA input.
use crate::{Error, Result};
use hw::ByteSource;
/// IP version nibble.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Version {
    /// Internet Protocol version 4.
    V4 = 4,
    /// Internet Protocol version 6.
    V6 = 6,
}
/// Address pair in network byte order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Addresses {
    /// IPv4 source and destination.
    V4([u8; 4], [u8; 4]),
    /// IPv6 source and destination.
    V6([u8; 16], [u8; 16]),
}
/// IP fragment information.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fragment {
    /// Fragment identification.
    pub id: u32,
    /// Offset relative to the fragmentable data in bytes.
    pub offset: u16,
    /// Additional fragments follow.
    pub more: bool,
}
/// Validated network layer geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet {
    version: Version,
    protocol: u8,
    ip: usize,
    bytes: usize,
    fragment: Option<Fragment>,
    restricted: bool,
}
pub(crate) fn half(src: &(impl ByteSource + ?Sized), at: usize) -> u16 {
    u16::from_be_bytes(src.array_at(at))
}
fn require(have: usize, want: usize) -> Result<()> {
    if have < want {
        Err(Error::Short)
    } else {
        Ok(())
    }
}
// Source routes and the mobile IPv6 Home Address option affect the pseudo-header.
fn options(src: &(impl ByteSource + ?Sized), mut at: usize, end: usize, v4: bool) -> Result<bool> {
    while at < end {
        let kind = src.u8_at(at);
        if kind == 0 && v4 {
            return Ok(false);
        }
        if kind == u8::from(v4) {
            at += 1;
            continue;
        }
        if end - at < 2 {
            return Err(Error::Length);
        }
        let n = usize::from(src.u8_at(at + 1)) + if v4 { 0 } else { 2 };
        if n < 2 || n > end - at {
            return Err(Error::Length);
        }
        if v4 && matches!(kind, 131 | 137) || !v4 && kind == 201 {
            return Ok(true);
        }
        at += n;
    }
    Ok(false)
}
impl Packet {
    /// Read a complete network datagram. Ignores any trailing link-layer padding.
    pub fn parse(src: &(impl ByteSource + ?Sized)) -> Result<Self> {
        Self::read(src, false)
    }
    fn read(src: &(impl ByteSource + ?Sized), template: bool) -> Result<Self> {
        let len = src.len();
        require(len, 1)?;
        match src.u8_at(0) >> 4 {
            4 => {
                require(len, 20)?;
                let ip = usize::from(src.u8_at(0) & 15) * 4;
                if ip < 20 {
                    return Err(Error::Length);
                }
                let bytes = if template {
                    len
                } else {
                    usize::from(half(src, 2))
                };
                if bytes < ip {
                    return Err(Error::Length);
                }
                require(len, bytes)?;
                let flags = half(src, 6);
                let fragment = (flags & 0x3fff != 0).then(|| Fragment {
                    id: u32::from(half(src, 4)),
                    offset: (flags & 0x1fff) << 3,
                    more: flags & 0x2000 != 0,
                });
                Ok(Self {
                    version: Version::V4,
                    protocol: src.u8_at(9),
                    ip,
                    bytes,
                    fragment,
                    restricted: options(src, 20, ip, true)?,
                })
            }
            6 => Self::ipv6(src, template),
            _ => Err(Error::Version),
        }
    }
    fn ipv6(src: &(impl ByteSource + ?Sized), template: bool) -> Result<Self> {
        require(src.len(), 40)?;
        let bytes = if template {
            src.len().min(65535 + 40)
        } else {
            40 + usize::from(half(src, 4))
        };
        require(src.len(), bytes)?;
        let mut packet = Self {
            version: Version::V6,
            protocol: src.u8_at(6),
            ip: 40,
            bytes,
            fragment: None,
            restricted: false,
        };
        loop {
            let at = packet.ip;
            let next = packet.protocol;
            if !matches!(next, 0 | 43 | 44 | 51 | 60) {
                break;
            }
            if bytes - at < 8 {
                return Err(Error::Length);
            }
            packet.protocol = src.u8_at(at);
            let units = usize::from(src.u8_at(at + 1));
            let n = match next {
                44 => 8,
                51 => (units + 2) * 4,
                _ => (units + 1) * 8,
            };
            if n > bytes - at {
                return Err(Error::Length);
            }
            packet.ip += n;
            match next {
                0 if at != 40 => return Err(Error::Extension),
                60 => packet.restricted |= options(src, at + 2, at + n, false)?,
                43 => packet.restricted |= src.u8_at(at + 3) != 0,
                51 => packet.restricted = true,
                44 => {
                    if packet.fragment.is_some() {
                        return Err(Error::Fragment);
                    }
                    let raw = half(src, at + 2);
                    packet.fragment = Some(Fragment {
                        id: u32::from_be_bytes(src.array_at(at + 4)),
                        offset: raw & 0xfff8,
                        more: raw & 1 != 0,
                    });
                    if raw & 0xfff8 != 0 {
                        break;
                    }
                }
                _ => {}
            }
        }
        Ok(packet)
    }
    /// IP version.
    pub const fn version(self) -> Version {
        self.version
    }
    /// Final next header. Non-initial IPv6 fragments report the fragment header's protocol.
    pub const fn protocol(self) -> u8 {
        self.protocol
    }
    /// Network header and option or extension bytes.
    pub const fn ip_len(self) -> usize {
        self.ip
    }
    /// Packet length excluding padding.
    pub const fn total(self) -> usize {
        self.bytes
    }
    /// Fragment information, including atomic IPv6 fragments.
    pub const fn fragment(self) -> Option<Fragment> {
        self.fragment
    }
    /// Reassembly is required before processing the transport.
    pub const fn fragmented(self) -> bool {
        matches!(self.fragment,Some(f) if f.more||f.offset!=0)
    }
    /// Read addresses from the original network header.
    pub fn addresses(self, src: &(impl ByteSource + ?Sized)) -> Result<Addresses> {
        require(src.len(), self.ip)?;
        Ok(match self.version {
            Version::V4 => Addresses::V4(src.array_at(12), src.array_at(16)),
            Version::V6 => Addresses::V6(src.array_at(8), src.array_at(24)),
        })
    }
}
/// Transport protocol number supported for checksum and segmentation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Transport {
    /// Transmission Control Protocol.
    Tcp = 6,
    /// User Datagram Protocol.
    Udp = 17,
}
impl Transport {
    /// Relative checksum offset in the transport header.
    pub const fn checksum(self) -> usize {
        match self {
            Self::Tcp => 16,
            Self::Udp => 6,
        }
    }
}
/// TCP or UDP packet geometry. Offload excludes fragmented datagrams,
/// authenticated payloads and in-flight source routes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Headers {
    packet: Packet,
    transport: Transport,
    length: usize,
}
impl Headers {
    /// Validate complete TCP or UDP boundaries.
    pub fn parse(src: &(impl ByteSource + ?Sized)) -> Result<Self> {
        Self::read(src, false)
    }
    /// Read a header template, ignoring IP and UDP length fields in aggregates.
    pub fn template(src: &(impl ByteSource + ?Sized)) -> Result<Self> {
        Self::read(src, true)
    }
    fn read(src: &(impl ByteSource + ?Sized), template: bool) -> Result<Self> {
        let packet = Packet::read(src, template)?;
        if packet.fragmented() {
            return Err(Error::Fragment);
        }
        if packet.restricted {
            return Err(Error::Extension);
        }
        let remaining = packet.bytes - packet.ip;
        let (transport, length) = match packet.protocol {
            6 => {
                require(remaining, 20)?;
                let n = usize::from(src.u8_at(packet.ip + 12) >> 4) * 4;
                if n < 20 || n > remaining {
                    return Err(Error::Length);
                }
                (Transport::Tcp, n)
            }
            17 => {
                require(remaining, 8)?;
                if !template && usize::from(half(src, packet.ip + 4)) != remaining {
                    return Err(Error::Length);
                }
                (Transport::Udp, 8)
            }
            _ => return Err(Error::Protocol),
        };
        Ok(Self {
            packet,
            transport,
            length,
        })
    }
    /// Network layer information.
    pub const fn packet(self) -> Packet {
        self.packet
    }
    /// IP version.
    pub const fn version(self) -> Version {
        self.packet.version
    }
    /// Transport protocol.
    pub const fn transport(self) -> Transport {
        self.transport
    }
    /// Bytes preceding the transport.
    pub const fn ip_len(self) -> usize {
        self.packet.ip
    }
    /// Bytes in the transport header, including TCP options.
    pub const fn transport_len(self) -> usize {
        self.length
    }
    /// Start of the data payload.
    pub const fn header_len(self) -> usize {
        self.packet.ip + self.length
    }
    /// Transport checksum offset from the start of IP.
    pub const fn checksum(self) -> usize {
        self.ip_len() + self.transport.checksum()
    }
    /// Bytes after both headers. For a template, counts the remainder of
    /// the input bounded by the IPv6 payload limit.
    pub const fn payload_len(self) -> usize {
        self.packet.bytes - self.header_len()
    }
    /// Read source and destination ports from the original packet.
    pub fn ports(self, src: &(impl ByteSource + ?Sized)) -> Result<(u16, u16)> {
        require(src.len(), self.header_len())?;
        Ok((half(src, self.ip_len()), half(src, self.ip_len() + 2)))
    }
    pub(crate) fn size(self, payload: usize) -> Result<usize> {
        let total = self.header_len().checked_add(payload).ok_or(Error::Size)?;
        let max = if self.version() == Version::V6 {
            65535 + 40
        } else {
            65535
        };
        if total > max {
            Err(Error::Size)
        } else {
            Ok(total)
        }
    }
}
/// Recognize a TCP ACK without payload or other control bits. Checksums are
/// independent because transmit offload may be pending.
pub fn is_tcp_ack(src: &(impl ByteSource + ?Sized)) -> bool {
    Headers::parse(src).is_ok_and(|h| bare_tcp(h) && half(src, h.ip_len() + 12) & 0x0fff == 0x10)
}
/// Recognize any TCP packet without payload, whatever its control bits:
/// SYN, FIN and RST too. linux: sm8850 qmi_rmnet.c _qmi_rmnet_is_tcp_ack.
pub fn is_tcp_bare(src: &(impl ByteSource + ?Sized)) -> bool {
    Headers::parse(src).is_ok_and(bare_tcp)
}
fn bare_tcp(h: Headers) -> bool {
    h.transport() == Transport::Tcp && h.payload_len() == 0
}
