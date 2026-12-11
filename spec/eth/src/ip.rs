//! IPv4 headers and the Internet checksum (RFC 791, RFC 1071, RFC 768,
//! RFC 793): what checksum-offload engines compute and what their models
//! and tests must reproduce.

use crate::MacAddr;
use crate::frame::{ETH_HLEN, ETH_P_IP, Header};

/// `IPPROTO_TCP`.
pub const IPPROTO_TCP: u8 = 6;
/// `IPPROTO_UDP`.
pub const IPPROTO_UDP: u8 = 17;
/// An IPv4 header without options.
pub const IPV4_HLEN: usize = 20;
/// A UDP header.
pub const UDP_HLEN: usize = 8;
/// A TCP header without options.
pub const TCP_HLEN: usize = 20;

/// The ones' complement sum (RFC 1071) of `data` as big-endian 16-bit
/// words (an odd final byte padded with zero), added to `seed` and folded
/// to 16 bits. A buffer whose checksum field is right sums to `0xffff`.
#[inline]
#[must_use]
pub const fn ones_sum(data: &[u8], seed: u32) -> u16 {
    let mut s = seed as u64;
    let mut i = 0;
    while i + 1 < data.len() {
        s += ((data[i] as u64) << 8) | data[i + 1] as u64;
        i += 2;
    }
    if i < data.len() {
        s += (data[i] as u64) << 8;
    }
    while s >> 16 != 0 {
        s = (s & 0xffff) + (s >> 16);
    }
    s as u16
}

/// The Internet checksum of `data` (the complement of [`ones_sum`]): the
/// value to store in a zeroed checksum field.
#[inline]
#[must_use]
pub const fn checksum(data: &[u8]) -> u16 {
    !ones_sum(data, 0)
}

/// The folded sum of the IPv4 pseudo-header (source, destination,
/// protocol, L4 length) that seeds a TCP or UDP checksum.
#[inline]
#[must_use]
pub const fn pseudo_sum(src: [u8; 4], dst: [u8; 4], proto: u8, l4_len: u16) -> u16 {
    let p = [
        src[0],
        src[1],
        src[2],
        src[3],
        dst[0],
        dst[1],
        dst[2],
        dst[3],
        0,
        proto,
        (l4_len >> 8) as u8,
        l4_len as u8,
    ];
    ones_sum(&p, 0)
}

/// The TCP/UDP checksum of `segment` (with its checksum field zero) under
/// the IPv4 pseudo-header. A UDP checksum of zero is sent as `0xffff`
/// (RFC 768: zero means "none").
#[inline]
#[must_use]
pub const fn l4_checksum(src: [u8; 4], dst: [u8; 4], proto: u8, segment: &[u8]) -> u16 {
    let seed = pseudo_sum(src, dst, proto, segment.len() as u16);
    let c = !ones_sum(segment, seed as u32);
    if c == 0 && proto == IPPROTO_UDP {
        0xffff
    } else {
        c
    }
}

/// An IPv4 header without options.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ipv4Header {
    /// DSCP and ECN (the old TOS byte).
    pub tos: u8,
    /// Header plus payload, octets.
    pub total_len: u16,
    /// Identification.
    pub id: u16,
    /// Flags (DF, MF) and fragment offset.
    pub frag: u16,
    /// Time to live.
    pub ttl: u8,
    /// `IPPROTO_*`.
    pub proto: u8,
    /// Source address.
    pub src: [u8; 4],
    /// Destination address.
    pub dst: [u8; 4],
}

impl Ipv4Header {
    /// A header for `payload_len` octets of `proto` with TTL 64, no
    /// fragmentation.
    #[inline]
    #[must_use]
    pub const fn new(proto: u8, src: [u8; 4], dst: [u8; 4], payload_len: u16) -> Self {
        Self {
            tos: 0,
            total_len: IPV4_HLEN as u16 + payload_len,
            id: 0,
            frag: 0,
            ttl: 64,
            proto,
            src,
            dst,
        }
    }

    /// The 20 header bytes with the header checksum filled in.
    #[must_use]
    pub fn encode(&self) -> [u8; IPV4_HLEN] {
        let mut b = [0u8; IPV4_HLEN];
        b[0] = 0x45;
        b[1] = self.tos;
        b[2..4].copy_from_slice(&self.total_len.to_be_bytes());
        b[4..6].copy_from_slice(&self.id.to_be_bytes());
        b[6..8].copy_from_slice(&self.frag.to_be_bytes());
        b[8] = self.ttl;
        b[9] = self.proto;
        b[12..16].copy_from_slice(&self.src);
        b[16..20].copy_from_slice(&self.dst);
        let c = checksum(&b);
        b[10..12].copy_from_slice(&c.to_be_bytes());
        b
    }

    /// The header at the start of `b` and its length in octets (with
    /// options), if `b` holds a version-4 header whose IHL fits. The
    /// header checksum is not checked (see [`header_ok`]).
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<(Self, usize)> {
        let h = b.get(..IPV4_HLEN)?;
        let ihl = usize::from(h[0] & 0xf) * 4;
        if h[0] >> 4 != 4 || ihl < IPV4_HLEN || b.len() < ihl {
            return None;
        }
        let be = |i: usize| u16::from_be_bytes([h[i], h[i + 1]]);
        let mut src = [0u8; 4];
        let mut dst = [0u8; 4];
        src.copy_from_slice(&h[12..16]);
        dst.copy_from_slice(&h[16..20]);
        Some((
            Self {
                tos: h[1],
                total_len: be(2),
                id: be(4),
                frag: be(6),
                ttl: h[8],
                proto: h[9],
                src,
                dst,
            },
            ihl,
        ))
    }

    /// Is this a fragment (MF set or a non-zero offset)?
    #[inline]
    #[must_use]
    pub const fn is_fragment(&self) -> bool {
        self.frag & 0x3fff != 0
    }
}

/// Is the IPv4 header checksum of `header` (IHL octets) right?
#[inline]
#[must_use]
pub const fn header_ok(header: &[u8]) -> bool {
    ones_sum(header, 0) == 0xffff
}

/// A UDP header for `payload_len` octets, checksum zero.
#[inline]
#[must_use]
pub const fn udp_header(sport: u16, dport: u16, payload_len: u16) -> [u8; UDP_HLEN] {
    let sp = sport.to_be_bytes();
    let dp = dport.to_be_bytes();
    let len = (UDP_HLEN as u16 + payload_len).to_be_bytes();
    [sp[0], sp[1], dp[0], dp[1], len[0], len[1], 0, 0]
}

/// A TCP header (data offset 5, flags `flags`, window `window`), checksum
/// zero.
#[inline]
#[must_use]
pub const fn tcp_header(
    sport: u16,
    dport: u16,
    seq: u32,
    ack: u32,
    flags: u8,
    window: u16,
) -> [u8; TCP_HLEN] {
    let sp = sport.to_be_bytes();
    let dp = dport.to_be_bytes();
    let sq = seq.to_be_bytes();
    let ak = ack.to_be_bytes();
    let win = window.to_be_bytes();
    [
        sp[0], sp[1], dp[0], dp[1], sq[0], sq[1], sq[2], sq[3], ak[0], ak[1], ak[2], ak[3], 0x50,
        flags, win[0], win[1], 0, 0, 0, 0,
    ]
}

/// The offset of the checksum field in a UDP or TCP header.
#[inline]
#[must_use]
pub const fn l4_checksum_offset(proto: u8) -> Option<usize> {
    match proto {
        IPPROTO_UDP => Some(6),
        IPPROTO_TCP => Some(16),
        _ => None,
    }
}

/// The addressing of an IPv4 frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ipv4Addrs {
    /// Destination MAC.
    pub dst_mac: MacAddr,
    /// Source MAC.
    pub src_mac: MacAddr,
    /// Source IP.
    pub src: [u8; 4],
    /// Destination IP.
    pub dst: [u8; 4],
}

/// Write an Ethernet + IPv4 frame carrying `l4` (a whole UDP or TCP
/// segment, or any other protocol's payload) into `out`, filling the IPv4
/// header checksum and, for UDP and TCP, the L4 checksum. Returns the
/// frame length, or `None` if `out` is too short or `l4` too long.
#[must_use]
pub fn ipv4_frame(out: &mut [u8], a: Ipv4Addrs, proto: u8, l4: &[u8]) -> Option<usize> {
    let start = ETH_HLEN + IPV4_HLEN;
    out.get_mut(start..start.checked_add(l4.len())?)?
        .copy_from_slice(l4);
    finish_in_place(out, a, proto, l4.len())
}

/// Write an Ethernet/IPv4/UDP frame with correct checksums into `out`.
#[must_use]
pub fn udp_frame(
    out: &mut [u8],
    a: Ipv4Addrs,
    sport: u16,
    dport: u16,
    payload: &[u8],
) -> Option<usize> {
    let n = UDP_HLEN + payload.len();
    let start = ETH_HLEN + IPV4_HLEN;
    let seg = out.get_mut(start..start + n)?;
    seg[..UDP_HLEN].copy_from_slice(&udp_header(
        sport,
        dport,
        u16::try_from(payload.len()).ok()?,
    ));
    seg[UDP_HLEN..].copy_from_slice(payload);
    finish_in_place(out, a, IPPROTO_UDP, n)
}

/// Write an Ethernet/IPv4/TCP frame (ACK, window 0xffff, sequence 1) with
/// correct checksums into `out`.
#[must_use]
pub fn tcp_frame(
    out: &mut [u8],
    a: Ipv4Addrs,
    sport: u16,
    dport: u16,
    payload: &[u8],
) -> Option<usize> {
    let n = TCP_HLEN + payload.len();
    let start = ETH_HLEN + IPV4_HLEN;
    let seg = out.get_mut(start..start + n)?;
    seg[..TCP_HLEN].copy_from_slice(&tcp_header(sport, dport, 1, 0, 0x10, 0xffff));
    seg[TCP_HLEN..].copy_from_slice(payload);
    finish_in_place(out, a, IPPROTO_TCP, n)
}

/// Headers and checksums around an L4 segment already at
/// `out[ETH_HLEN + IPV4_HLEN..][..l4_len]`.
fn finish_in_place(out: &mut [u8], a: Ipv4Addrs, proto: u8, l4_len: usize) -> Option<usize> {
    let l4_len16 = u16::try_from(l4_len).ok()?;
    if l4_len + IPV4_HLEN > usize::from(u16::MAX) {
        return None;
    }
    let len = ETH_HLEN + IPV4_HLEN + l4_len;
    let o = out.get_mut(..len)?;
    o[..ETH_HLEN].copy_from_slice(
        &Header {
            dst: a.dst_mac,
            src: a.src_mac,
            ethertype: ETH_P_IP,
        }
        .encode(),
    );
    o[ETH_HLEN..ETH_HLEN + IPV4_HLEN]
        .copy_from_slice(&Ipv4Header::new(proto, a.src, a.dst, l4_len16).encode());
    let seg = &mut o[ETH_HLEN + IPV4_HLEN..];
    if let Some(at) = l4_checksum_offset(proto)
        && seg.len() >= at + 2
    {
        seg[at..at + 2].copy_from_slice(&[0, 0]);
        let c = l4_checksum(a.src, a.dst, proto, seg);
        seg[at..at + 2].copy_from_slice(&c.to_be_bytes());
    }
    Some(len)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;

    fn addrs() -> Ipv4Addrs {
        Ipv4Addrs {
            dst_mac: MacAddr([2, 0, 0, 0, 0, 1]),
            src_mac: MacAddr([2, 0, 0, 0, 0, 2]),
            src: [10, 0, 0, 1],
            dst: [10, 0, 0, 2],
        }
    }

    /// RFC 1071 §3's worked example.
    #[test]
    fn rfc1071_example() {
        let d = [0x00, 0x01, 0xf2, 0x03, 0xf4, 0xf5, 0xf6, 0xf7];
        assert_eq!(ones_sum(&d, 0), 0xddf2);
        assert_eq!(checksum(&d), !0xddf2);
    }

    /// A known header: 45 00 00 73 00 00 40 00 40 11 [b8 61] c0 a8 00 01 c0 a8 00 c7.
    #[test]
    fn wikipedia_header() {
        let h = Ipv4Header {
            tos: 0,
            total_len: 0x73,
            id: 0,
            frag: 0x4000,
            ttl: 64,
            proto: IPPROTO_UDP,
            src: [192, 168, 0, 1],
            dst: [192, 168, 0, 199],
        };
        let b = h.encode();
        assert_eq!(&b[10..12], &[0xb8, 0x61]);
        assert!(header_ok(&b));
        assert_eq!(Ipv4Header::decode(&b), Some((h, 20)));
    }

    proptest! {
        #[test]
        fn udp_and_tcp_frames_verify(payload in prop::collection::vec(any::<u8>(), 0..64),
                                     sport: u16, dport: u16, tcp: bool) {
            let mut out = vec![0u8; 256];
            let n = if tcp {
                tcp_frame(&mut out, addrs(), sport, dport, &payload).unwrap()
            } else {
                udp_frame(&mut out, addrs(), sport, dport, &payload).unwrap()
            };
            let f = &out[..n];
            let (ip, ihl) = Ipv4Header::decode(&f[14..]).unwrap();
            prop_assert!(header_ok(&f[14..14 + ihl]));
            prop_assert_eq!(usize::from(ip.total_len), n - 14);
            let seg = &f[14 + ihl..];
            let seed = pseudo_sum(ip.src, ip.dst, ip.proto, seg.len() as u16);
            prop_assert_eq!(ones_sum(seg, u32::from(seed)), 0xffff);
            prop_assert_eq!(&seg[seg.len() - payload.len()..], &payload[..]);
        }

        #[test]
        fn ipv4_frame_matches_builders(payload in prop::collection::vec(any::<u8>(), 0..32), s: u16, d: u16) {
            let mut seg = udp_header(s, d, payload.len() as u16).to_vec();
            seg.extend_from_slice(&payload);
            let (mut a, mut b) = (vec![0u8; 128], vec![0u8; 128]);
            let n = ipv4_frame(&mut a, addrs(), IPPROTO_UDP, &seg).unwrap();
            let m = udp_frame(&mut b, addrs(), s, d, &payload).unwrap();
            prop_assert_eq!(&a[..n], &b[..m]);
        }

        /// The fold is the RFC 1071 sum: order-independent over words.
        #[test]
        fn ones_sum_commutes(a: [u8; 8], b: [u8; 8]) {
            let mut ab = a.to_vec(); ab.extend_from_slice(&b);
            let mut ba = b.to_vec(); ba.extend_from_slice(&a);
            prop_assert_eq!(ones_sum(&ab, 0), ones_sum(&ba, 0));
        }
    }
}
