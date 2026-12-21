//! Address and keep-alive offload. IP addresses use network byte
//! order inside byte arrays while WMI control words stay little endian.
use super::{Command, PARAM, Result, cmd, tag};
use core::net::{Ipv4Addr, Ipv6Addr};
use eth::MacAddr;

/// Maximum IPv4 addresses. Firmware always expects two tuples.
pub const ARP_LIMIT: usize = 2;
/// Maximum IPv6 tuples including the first two fixed entries.
/// linux: PMO_MAC_NUM_TARGET_IPV6_NS_OFFLOAD_NA.
pub const NS_LIMIT: usize = 16;

/// IPv4 ARP responder. Omit the MAC address to use the vdev MAC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Arp {
    /// Local address to advertise.
    pub local: Ipv4Addr,
    /// Optional requester restriction.
    pub remote: Option<Ipv4Addr>,
    /// Advertised address override.
    pub mac: Option<MacAddr>,
}

fn ipv4(a: Ipv4Addr) -> bool {
    !a.is_unspecified() && !a.is_multicast() && !a.is_broadcast()
}
fn ipv6(a: Ipv6Addr) -> bool {
    !a.is_unspecified() && !a.is_multicast()
}

impl Arp {
    /// Answer all requesters for this address using the vdev MAC.
    #[must_use]
    pub const fn new(local: Ipv4Addr) -> Self {
        Self {
            local,
            remote: None,
            mac: None,
        }
    }
    fn put(self, dst: &mut [u8]) -> Result<()> {
        if !ipv4(self.local) || !self.remote.is_none_or(ipv4) {
            return Err(PARAM);
        }
        dst[4..8].copy_from_slice(&self.local.octets());
        if let Some(remote) = self.remote {
            dst[8..12].copy_from_slice(&remote.octets());
        }
        flags(dst, self.mac, self.remote.is_some(), false)
    }
}

/// Neighbor solicitation responder. One solicitation address may
/// select up to two targets in a single tuple.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Neighbor {
    /// Primary target.
    pub target: Ipv6Addr,
    /// Secondary target when sharing a solicited-node group.
    pub second: Option<Ipv6Addr>,
    /// Solicited-node address.
    pub solicitation: Ipv6Addr,
    /// Optional requester restriction.
    pub remote: Option<Ipv6Addr>,
    /// Advertised address override.
    pub mac: Option<MacAddr>,
    /// Send advertisements for an anycast destination.
    pub anycast: bool,
}
impl Neighbor {
    /// Derive the solicited-node group per RFC 4291 section 2.7.1.
    #[must_use]
    pub fn new(target: Ipv6Addr) -> Self {
        let mut group = [0xff, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0xff, 0, 0, 0];
        group[13..].copy_from_slice(&target.octets()[13..]);
        Self {
            target,
            second: None,
            solicitation: Ipv6Addr::from(group),
            remote: None,
            mac: None,
            anycast: false,
        }
    }
    fn put(self, dst: &mut [u8]) -> Result<()> {
        if !ipv6(self.target)
            || !self.second.is_none_or(ipv6)
            || !self.remote.is_none_or(ipv6)
            || !self.solicitation.is_multicast()
        {
            return Err(PARAM);
        }
        dst[4..20].copy_from_slice(&self.target.octets());
        if let Some(a) = self.second {
            dst[20..36].copy_from_slice(&a.octets());
        }
        dst[36..52].copy_from_slice(&self.solicitation.octets());
        if let Some(a) = self.remote {
            dst[52..68].copy_from_slice(&a.octets());
        }
        flags(dst, self.mac, self.remote.is_some(), self.anycast)
    }
}

fn flags(dst: &mut [u8], mac: Option<MacAddr>, remote: bool, anycast: bool) -> Result<()> {
    if let Some(m) = mac {
        if !m.is_valid() {
            return Err(PARAM);
        }
        let at = dst.len() - 8;
        dst[at..at + 6].copy_from_slice(&m.0);
    }
    dst[0] = 1 | u8::from(mac.is_some()) << 1 | u8::from(remote) << 2 | u8::from(anycast) << 3;
    Ok(())
}

/// Replace the complete ARP/NS table. Empty slices disable the
/// corresponding responder. The total encoding fits a WCN3990 frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Addresses<'a> {
    /// Up to [`ARP_LIMIT`] IPv4 addresses.
    pub arp: &'a [Arp],
    /// Up to [`NS_LIMIT`] IPv6 tuples.
    pub neighbors: &'a [Neighbor],
}
impl Addresses<'_> {
    /// Clear both families.
    pub const NONE: Self = Self {
        arp: &[],
        neighbors: &[],
    };
    // linux: wmi_unified_pmo_tlv.c fill_ns_offload_params_tlv,
    // fill_arp_offload_params_tlv and fill_nsoffload_ext_tlv.
    pub(super) fn encode(self, out: &mut [u8], id: u32) -> Result<usize> {
        if self.arp.len() > ARP_LIMIT || self.neighbors.len() > NS_LIMIT {
            return Err(PARAM);
        }
        let extra = self.neighbors.len().saturating_sub(2);
        let mut w = Command::new(out, cmd::SET_ARP_NS_OFFLOAD)?;
        w.words(tag::SET_ARP_NS_OFFLOAD_CMD, &[0, id, extra as u32])?;
        let mut ns = w.array(160)?;
        for i in 0..2 {
            let tuple = ns.reserve(tag::NS_OFFLOAD_TUPLE, 76)?;
            if let Some(n) = self.neighbors.get(i) {
                n.put(tuple)?;
            }
        }
        let mut arp = w.array(48)?;
        for i in 0..2 {
            let tuple = arp.reserve(tag::ARP_OFFLOAD_TUPLE, 20)?;
            if let Some(a) = self.arp.get(i) {
                a.put(tuple)?;
            }
        }
        if extra != 0 {
            let mut more = w.array(extra * 80)?;
            for n in &self.neighbors[2..] {
                n.put(more.reserve(tag::NS_OFFLOAD_TUPLE, 76)?)?;
            }
        }
        Ok(w.finish())
    }
}

/// Station keep-alive format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Method {
    /// Null data frame.
    Null,
    /// Unsolicited ARP response.
    Response(Ipv4Addr, Ipv4Addr, MacAddr),
    /// Ethernet loopback.
    Loopback,
    /// Gratuitous ARP request.
    Request(Ipv4Addr),
}

/// Periodic station transmission while idle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Keepalive {
    /// Interval in seconds. Zero disables the current keep-alive.
    pub seconds: u32,
    /// Packet format.
    pub method: Method,
}

impl Keepalive {
    /// Disable keep-alive transmission.
    pub const DISABLED: Self = Self {
        seconds: 0,
        method: Method::Null,
    };
    // linux: ath10k_wmi_tlv_op_gen_sta_keepalive. The second TLV is
    // always present even when the selected method has no address fields.
    pub(super) fn encode(self, out: &mut [u8], id: u32) -> Result<usize> {
        let mut arp = [0; 16];
        let method = match self.method {
            Method::Null => 1,
            Method::Response(src, dst, mac) => {
                if !ipv4(src) || dst.is_unspecified() || mac.is_zero() {
                    return Err(PARAM);
                }
                arp[..4].copy_from_slice(&src.octets());
                arp[4..8].copy_from_slice(&dst.octets());
                arp[8..14].copy_from_slice(&mac.0);
                2
            }
            Method::Loopback => 3,
            Method::Request(src) => {
                if !ipv4(src) {
                    return Err(PARAM);
                }
                arp[..4].copy_from_slice(&src.octets());
                arp[4..8].copy_from_slice(&src.octets());
                arp[8..14].fill(255);
                4
            }
        };
        let mut w = Command::new(out, cmd::STA_KEEPALIVE)?;
        w.words(
            tag::STA_KEEPALIVE_CMD,
            &[id, u32::from(self.seconds != 0), method, self.seconds],
        )?;
        w.bytes(tag::STA_KEEPALVE_ARP_RESPONSE, &arp)?;
        Ok(w.finish())
    }
}
