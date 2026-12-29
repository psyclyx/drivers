//! ARP over QEMU user-mode networking, shared by the network scenarios:
//! the guest is 10.0.2.15, the gateway 10.0.2.2 answers ARP from
//! 52:55:0a:00:02:02. The codecs are `eth::arp`'s; this file only names
//! QEMU's addresses and keeps the array-typed signatures the scenarios use.

use core::fmt;
use halos::pure::drivers::eth;

use halos::pure::drivers::eth::MacAddr;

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
        MacAddr(self.0).fmt(f)
    }
}

/// An Ethernet ARP request for `target` from `sender`, padded to 60 bytes.
pub fn arp_request(sender_mac: [u8; 6], sender_ip: [u8; 4], target: [u8; 4]) -> [u8; 60] {
    eth::arp::request_frame(MacAddr(sender_mac), sender_ip, target)
}

/// Sender MAC and IP of an ARP reply to `us` for `our_ip`, if `f` is one.
pub fn arp_reply(f: &[u8], us: [u8; 6], our_ip: [u8; 4]) -> Option<([u8; 6], [u8; 4])> {
    eth::arp::reply_from(f, MacAddr(us), our_ip).map(|(sha, spa)| (sha.0, spa))
}
