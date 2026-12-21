//! A copyable IP configuration detached from the receive packet.
use crate::{Error, Family, Fault, Result};
use qmi::wds::runtime::{Ipv6, Settings};

/// IPv4 parameters in numeric address order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct V4 {
    /// Local address.
    pub address: Option<u32>,
    /// Default next hop.
    pub gateway: Option<u32>,
    /// Prefix length from a contiguous subnet mask.
    pub prefix: Option<u8>,
    /// Resolver addresses.
    pub dns: [Option<u32>; 2],
}

/// IPv6 parameters in network byte order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct V6 {
    /// Local address if provided by the modem.
    pub address: Option<Ipv6>,
    /// Default next hop.
    pub gateway: Option<Ipv6>,
    /// Resolver addresses.
    pub dns: [Option<[u8; 16]>; 2],
}

/// Packet network parameters for one active family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Network {
    /// IPv4 and optional maximum packet size.
    V4(V4, Option<u16>),
    /// IPv6 and optional maximum packet size.
    V6(V6, Option<u16>),
}

const BAD: Error = Error::Device(Fault::Network);
pub(crate) const fn prefix(mask: u32) -> Option<u8> {
    let ones = mask.leading_ones();
    if mask.count_ones() == ones {
        Some(ones as u8)
    } else {
        None
    }
}
fn v6(v: Option<Ipv6>) -> Result<Option<Ipv6>> {
    if v.is_some_and(|v| v.prefix > 128) {
        return Err(BAD);
    }
    Ok(v)
}
impl Network {
    /// Copy the selected family. A missing address can require DHCP or
    /// router advertisements. No address or MTU is invented.
    pub fn read(family: Family, s: &Settings<'_>) -> Result<Self> {
        if s.family.is_some_and(|f| f != family.code()) {
            return Err(BAD);
        }
        let mtu = s
            .mtu
            .map(|n| u16::try_from(n).map_err(|_| BAD))
            .transpose()?;
        let minimum = match family {
            Family::V4 => 68,
            Family::V6 => 1280,
        };
        if mtu.is_some_and(|m| m < minimum) {
            return Err(BAD);
        }
        Ok(match family {
            Family::V4 => Self::V4(
                V4 {
                    address: s.address,
                    gateway: s.gateway,
                    prefix: s.netmask.map(|mask| prefix(mask).ok_or(BAD)).transpose()?,
                    dns: [s.dns, s.dns_alt],
                },
                mtu,
            ),
            Family::V6 => Self::V6(
                V6 {
                    address: v6(s.address6)?,
                    gateway: v6(s.gateway6)?,
                    dns: [s.dns6, s.dns6_alt],
                },
                mtu,
            ),
        })
    }
    /// Maximum IP packet size reported by the modem.
    pub const fn mtu(&self) -> Option<u16> {
        match self {
            Self::V4(_, v) | Self::V6(_, v) => *v,
        }
    }
    /// Active address family.
    pub const fn family(&self) -> Family {
        match self {
            Self::V4(..) => Family::V4,
            Self::V6(..) => Family::V6,
        }
    }
}
