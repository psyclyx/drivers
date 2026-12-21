//! Virtual BSS and access point parameters.
//! linux: `include/wlioctl.h` wl_interface_create_v2,
//! wl_interface_create_v3, wl_interface_info_v2 and
//! `wl_cfgvif.c` wl_cfgvif_interface_ops.
use super::{channel, security::Settings};
use crate::{Invalid, Result};
use eth::MacAddr;
use hw::ByteSource;
use wlan::{Band, Definition};

/// Firmware virtual interface role.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Role {
    /// Infrastructure station.
    Station = 0,
    /// Infrastructure access point.
    AccessPoint = 1,
    /// Neighbor awareness networking.
    Nan = 3,
    /// Wi-Fi Direct group owner.
    GroupOwner = 4,
    /// Wi-Fi Direct group client.
    GroupClient = 5,
    /// Wi-Fi Direct discovery.
    Discovery = 6,
    /// Active radiotap virtual interface.
    Art = 10,
}
/// Parameters for the `interface_create` query.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Create {
    /// ABI version, 2 or 3.
    pub version: u16,
    /// Firmware role.
    pub role: Role,
    /// Optional requested Ethernet address.
    pub address: Option<MacAddr>,
}
impl Create {
    /// Serialize a v2 or v3 request. DHD leaves the variable-length
    /// header fields zero for the fixed v3 request without TLVs.
    pub fn encode(self, out: &mut [u8; 28]) -> Result<usize> {
        let (len, role, flags, mac) = match self.version {
            2 => (20, 14, 4, 8),
            3 => (28, 6, 8, 12),
            _ => return Err(Invalid::Command.into()),
        };
        out.fill(0);
        out[0] = self.version as u8;
        out[role] = self.role as u8;
        if let Some(address) = self.address {
            if !address.is_valid() {
                return Err(Invalid::Command.into());
            }
            out[flags] = 2;
            out[mac..mac + 6].copy_from_slice(&address.0);
        }
        Ok(len)
    }
}
/// Immediate response to an interface creation query. The IF event
/// confirms the interface index.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Created {
    /// Firmware BSS index.
    pub bss: u8,
    /// Interface index, present with v2 responses.
    pub interface: Option<u8>,
    /// Assigned Ethernet address.
    pub address: MacAddr,
}
impl Created {
    /// Decode either fixed response.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        if bytes.len() < 26 {
            return Err(Invalid::Command.into());
        }
        let result = match bytes.u16_at(0) {
            0 | 1 => Self {
                bss: bytes[24],
                interface: None,
                address: MacAddr(bytes.array_at(2)),
            },
            2 if bytes.len() >= 28 => Self {
                bss: bytes[10],
                interface: Some(bytes[11]),
                address: MacAddr(bytes.array_at(4)),
            },
            _ => return Err(Invalid::Command.into()),
        };
        if result.bss == 0 || result.interface == Some(0) || !result.address.is_valid() {
            return Err(Invalid::Command.into());
        }
        Ok(result)
    }
}

/// Parameters for a single-link infrastructure AP. Apply only after
/// validating channel, regulatory and authentication policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ap<'a> {
    /// Authorized channel and bandwidth.
    pub channel: Definition,
    /// Beacon interval in TUs.
    pub period: u16,
    /// DTIM interval in beacons.
    pub dtim: u8,
    /// Omit the SSID from beacons.
    pub hidden: bool,
    /// Full association RSN IE, or empty for an open BSS.
    pub rsn: &'a [u8],
}
impl Ap<'_> {
    /// Validate and return the parameters needed by firmware. This
    /// helper handles a single selected pairwise cipher and AKM.
    pub fn settings(self) -> Result<(u16, Settings)> {
        if self.period == 0 || self.dtim == 0 {
            return Err(Invalid::Command.into());
        }
        let mut settings = Settings::association(self.rsn)?;
        if self.channel.primary().band() == Band::Ghz6 && settings.mfp != 2 {
            return Err(Invalid::Security.into());
        }
        // The AP advertises SAE through wpa_auth. Its authentication
        // algorithm selector remains open-system.
        settings.auth = 0;
        Ok((channel::encode(self.channel)?, settings))
    }
}
