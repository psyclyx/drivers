//! ARP over QEMU user-mode networking, shared by the network scenarios:
//! the guest is 10.0.2.15, the gateway 10.0.2.2 answers ARP from
//! 52:55:0a:00:02:02.

use core::fmt;

/// QEMU user-net: our address.
pub const OUR_IP: [u8; 4] = [10, 0, 2, 15];
/// QEMU user-net: the gateway.
pub const GATEWAY_IP: [u8; 4] = [10, 0, 2, 2];
/// QEMU user-net: the gateway's MAC.
pub const GATEWAY_MAC: [u8; 6] = [0x52, 0x55, 0x0a, 0x00, 0x02, 0x02];

/// A MAC address formatted `xx:xx:xx:xx:xx:xx`.
pub struct MacFmt(pub [u8; 6]);

impl fmt::Display for MacFmt {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let m = self.0;
        write!(
            f,
            "{:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
            m[0], m[1], m[2], m[3], m[4], m[5]
        )
    }
}

/// An Ethernet ARP request for `target` from `sender`, padded to 60 bytes.
pub fn arp_request(sender_mac: [u8; 6], sender_ip: [u8; 4], target: [u8; 4]) -> [u8; 60] {
    let mut f = [0u8; 60];
    f[..6].copy_from_slice(&[0xff; 6]);
    f[6..12].copy_from_slice(&sender_mac);
    f[12..14].copy_from_slice(&0x0806u16.to_be_bytes());
    f[14..16].copy_from_slice(&1u16.to_be_bytes()); // Ethernet
    f[16..18].copy_from_slice(&0x0800u16.to_be_bytes()); // IPv4
    f[18] = 6;
    f[19] = 4;
    f[20..22].copy_from_slice(&1u16.to_be_bytes()); // request
    f[22..28].copy_from_slice(&sender_mac);
    f[28..32].copy_from_slice(&sender_ip);
    f[38..42].copy_from_slice(&target);
    f
}

/// Sender MAC and IP of an ARP reply to `us` for `our_ip`, if `f` is one.
pub fn arp_reply(f: &[u8], us: [u8; 6], our_ip: [u8; 4]) -> Option<([u8; 6], [u8; 4])> {
    if f.len() < 42 || f[12..14] != 0x0806u16.to_be_bytes() {
        return None;
    }
    if f[14..16] != 1u16.to_be_bytes()
        || f[16..18] != 0x0800u16.to_be_bytes()
        || f[18] != 6
        || f[19] != 4
    {
        return None;
    }
    if f[20..22] != 2u16.to_be_bytes() || f[32..38] != us || f[38..42] != our_ip {
        return None;
    }
    let mut sha = [0u8; 6];
    sha.copy_from_slice(&f[22..28]);
    let mut spa = [0u8; 4];
    spa.copy_from_slice(&f[28..32]);
    Some((sha, spa))
}
