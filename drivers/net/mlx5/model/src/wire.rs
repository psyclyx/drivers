//! What the model's wire does with frames, written from the protocols
//! rather than from the driver: header parsing for steering and the RSS
//! hash, and TCP segmentation for LSO sends.

use eth::frame::{ETH_HLEN, ETH_P_8021Q, ETH_P_IP, ETH_P_IPV6, VLAN_HLEN};
use eth::ip::{IPPROTO_TCP, IPPROTO_UDP, checksum, l4_checksum};

/// The header fields steering and hashing look at.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Parsed {
    /// Destination MAC.
    pub dmac: [u8; 6],
    /// The ethertype after at most one 802.1Q tag (the tag is what the
    /// device strips before the classifier looks).
    pub ethertype: u16,
    /// The IP protocol (IPv4) or next header (IPv6), 0 for other frames.
    pub ip_protocol: u8,
    /// Source and destination addresses (4 or 16 bytes each), empty for
    /// non-IP frames.
    pub src: Vec<u8>,
    /// See [`src`](Self::src).
    pub dst: Vec<u8>,
    /// TCP/UDP ports, when the protocol has them.
    pub ports: Option<(u16, u16)>,
}

/// Parse `frame` (shorter than an Ethernet header: only what is there).
#[must_use]
pub fn parse(frame: &[u8]) -> Parsed {
    let mut p = Parsed::default();
    if frame.len() < 6 {
        return p;
    }
    p.dmac.copy_from_slice(&frame[..6]);
    let be16 = |at: usize| {
        frame
            .get(at..at + 2)
            .map_or(0, |b| u16::from_be_bytes([b[0], b[1]]))
    };
    let mut l3 = ETH_HLEN;
    p.ethertype = be16(12);
    if p.ethertype == ETH_P_8021Q {
        p.ethertype = be16(16);
        l3 += VLAN_HLEN;
    }
    let Some(ip) = frame.get(l3..) else { return p };
    let l4 = match p.ethertype {
        ETH_P_IP if ip.len() >= 20 => {
            p.ip_protocol = ip[9];
            p.src = ip[12..16].to_vec();
            p.dst = ip[16..20].to_vec();
            usize::from(ip[0] & 0xf) * 4
        }
        ETH_P_IPV6 if ip.len() >= 40 => {
            p.ip_protocol = ip[6];
            p.src = ip[8..24].to_vec();
            p.dst = ip[24..40].to_vec();
            40
        }
        _ => return p,
    };
    if matches!(p.ip_protocol, IPPROTO_TCP | IPPROTO_UDP)
        && let Some(h) = ip.get(l4..l4 + 4)
    {
        p.ports = Some((
            u16::from_be_bytes([h[0], h[1]]),
            u16::from_be_bytes([h[2], h[3]]),
        ));
    }
    p
}

/// TCP segmentation of an LSO send: `headers` (Ethernet, IPv4, TCP) in
/// front of every `mss`-byte piece of `payload`, with the IPv4 total
/// length, identification and header checksum, the TCP sequence number,
/// the FIN/PSH flags (last segment only) and the TCP checksum fixed. A
/// header that is not Ethernet/IPv4/TCP is copied unchanged.
#[must_use]
pub fn segment(headers: &[u8], payload: &[u8], mss: usize) -> Vec<Vec<u8>> {
    let mss = mss.max(1);
    let pieces: Vec<&[u8]> = if payload.is_empty() {
        vec![payload]
    } else {
        payload.chunks(mss).collect()
    };
    let n = pieces.len();
    let p = parse(headers);
    let tcp4 = p.ethertype == ETH_P_IP && p.ip_protocol == IPPROTO_TCP && headers.len() >= 54;
    let mut out = Vec::with_capacity(n);
    let mut offset = 0u32;
    for (k, piece) in pieces.into_iter().enumerate() {
        let mut f = headers.to_vec();
        f.extend_from_slice(piece);
        if tcp4 {
            let ip = ETH_HLEN;
            let ihl = usize::from(f[ip] & 0xf) * 4;
            let tcp = ip + ihl;
            let total = (f.len() - ip) as u16;
            f[ip + 2..ip + 4].copy_from_slice(&total.to_be_bytes());
            let id = u16::from_be_bytes([f[ip + 4], f[ip + 5]]).wrapping_add(k as u16);
            f[ip + 4..ip + 6].copy_from_slice(&id.to_be_bytes());
            f[ip + 10..ip + 12].fill(0);
            let c = checksum(&f[ip..tcp]);
            f[ip + 10..ip + 12].copy_from_slice(&c.to_be_bytes());
            let seq = u32::from_be_bytes([f[tcp + 4], f[tcp + 5], f[tcp + 6], f[tcp + 7]])
                .wrapping_add(offset);
            f[tcp + 4..tcp + 8].copy_from_slice(&seq.to_be_bytes());
            if k + 1 < n {
                f[tcp + 13] &= !0x09; // FIN | PSH
            }
            f[tcp + 16..tcp + 18].fill(0);
            let src = [f[ip + 12], f[ip + 13], f[ip + 14], f[ip + 15]];
            let dst = [f[ip + 16], f[ip + 17], f[ip + 18], f[ip + 19]];
            let c = l4_checksum(src, dst, IPPROTO_TCP, &f[tcp..]);
            f[tcp + 16..tcp + 18].copy_from_slice(&c.to_be_bytes());
        }
        offset = offset.wrapping_add(piece.len() as u32);
        out.push(f);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use eth::addr::MacAddr;
    use eth::ip::{Ipv4Addrs, tcp_frame};

    #[test]
    fn a_tcp_frame_parses() {
        let a = Ipv4Addrs {
            dst_mac: MacAddr([2, 0, 0, 0, 0, 1]),
            src_mac: MacAddr([2, 0, 0, 0, 0, 2]),
            src: [10, 0, 0, 1],
            dst: [10, 0, 0, 2],
        };
        let mut f = [0u8; 80];
        let n = tcp_frame(&mut f, a, 1000, 80, &[1, 2, 3]).unwrap();
        let p = parse(&f[..n]);
        assert_eq!(
            (p.ethertype, p.ip_protocol, p.ports),
            (ETH_P_IP, IPPROTO_TCP, Some((1000, 80)))
        );
        assert_eq!(p.src, [10, 0, 0, 1]);
        let segs = segment(&f[..54], &[7u8; 2500], 1000);
        assert_eq!(segs.len(), 3);
        assert_eq!(segs[2].len(), 54 + 500);
        // every segment's IPv4 header and TCP checksum verify
        for s in &segs {
            assert_eq!(checksum(&s[14..34]), 0);
            let src = [s[26], s[27], s[28], s[29]];
            let dst = [s[30], s[31], s[32], s[33]];
            assert_eq!(l4_checksum(src, dst, IPPROTO_TCP, &s[34..]), 0);
        }
        assert_eq!(&segs[1][38..42], &1001u32.to_be_bytes());
    }
}
