//! Firmware-managed IEEE 802.11be multi-link station connections.
//!
//! linux: `wl_cfg80211.c` wl_get_mlo_cap, wl_mlo_sta_config and
//! wl_cfg80211_get_mlo_link_status, `wl_cfgvif.c` wl_cfgvif_mlo_update_linkaddr
//! and wl_cfgvif_set_eht_features, `include/{wlioctl,bcmevent}.h`.
use crate::{Invalid, Result};
use eth::MacAddr;
use hw::ByteSource;

mod state;
pub use state::{Link, Peer, Power, Route, Station};

/// Maximum number of local link slots in the DHD ABI.
pub const LINKS: usize = 3;
/// Largest configuration including its XTLV header.
pub const CONFIG_BYTES: usize = 20 + LINKS * 8;
/// Largest station status v2 response, including one peer per link.
pub const STATUS_BYTES: usize = 12 + LINKS * 24;
/// `WL_MLO_CMD_CAP` query with v1 argument.
pub const CAPABILITIES: [u8; 12] = [5, 0, 8, 0, 1, 0, 8, 0, 0, 0, 0, 0];
/// `WL_MLO_CMD_STATUS` query with v2 argument.
pub const STATUS: [u8; 16] = [2, 0, 12, 0, 2, 0, 12, 0, 0, 0, 0, 0, 0, 0, 0, 0];
/// `WL_MLO_CMD_MULTILINK_ACTIVE` query.
pub const ACTIVE: [u8; 4] = [7, 0, 0, 0];
/// `WL_EHT_CMD_FEATURES` query in the separate `eht` iovar.
pub const EHT: [u8; 4] = [2, 0, 0, 0];

/// Host-controlled station EHT flag. Preserve all other feature bits.
#[must_use]
pub const fn station_eht(features: u32, enable: bool) -> u32 {
    if enable { features & !4 } else { features | 4 }
}

/// Supported multi-link operation from `wl_mlo_cap_v1_t`. Limits are
/// actual counts. A zero maximum means that MLO is disabled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capabilities {
    /// Maximum local link count.
    pub maximum: u8,
    /// Simultaneous transmit and receive link limit.
    pub str_links: u8,
    /// Enhanced multi-link single-radio link limit.
    pub emlsr_links: u8,
    /// Capability bitmap. Bit zero indicates one-link eMLSR support.
    pub flags: u8,
}

impl Capabilities {
    /// The response contains just the structure, with no XTLV header.
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() < 8 || data.u16_at(0) != 1 || data.u16_at(2) != 8 {
            return Err(Invalid::Event.into());
        }
        Ok(Self {
            maximum: data[4],
            str_links: data[5],
            emlsr_links: data[6],
            flags: data[7],
        })
    }

    /// Use the station's Ethernet address as its multi-link device (MLD)
    /// identity. Check for conflicts with other interfaces before use.
    pub fn configuration(self, address: MacAddr) -> Result<Config> {
        if !address.is_valid() || self.maximum == 0 || usize::from(self.maximum) > LINKS {
            return Err(Invalid::Command.into());
        }
        Ok(Config {
            address,
            slots: self.maximum,
        })
    }
}

/// Link addresses offered to the radio for automatic network selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    address: MacAddr,
    slots: u8,
}
impl Config {
    /// Multi-link device address.
    pub const fn address(self) -> MacAddr {
        self.address
    }
    /// Number of local address slots.
    pub const fn slots(self) -> u8 {
        self.slots
    }
    /// Derive a link address by local slot. Single-link stations keep
    /// the MLD address. Otherwise set the local bit and advance the
    /// final octet with wraparound.
    pub const fn link_address(self, slot: u8) -> Option<MacAddr> {
        if slot >= self.slots {
            return None;
        }
        let mut addr = self.address;
        if self.slots > 1 {
            addr.0[0] |= 2;
            addr.0[5] = addr.0[5].wrapping_add(slot + 1);
        }
        Some(addr)
    }
    /// Encode `WL_MLO_CMD_CONFIG` for the `mlo` iovar. Disabling uses
    /// the same outer size with zero links and `WL_MLO_MODE_INVALID`.
    pub fn encode(self, enable: bool, dst: &mut [u8]) -> Result<usize> {
        let bytes = 16 + 8 * usize::from(self.slots);
        let out = dst.get_mut(..4 + bytes).ok_or(Invalid::Command)?;
        out.fill(0);
        out[0] = 1;
        out[2] = bytes as u8;
        if enable {
            out[4] = 1;
            out[6] = bytes as u8;
            out[12] = self.slots;
            out[13] = 2; // MLO_AUTO
            out[14..20].copy_from_slice(&self.address.0);
            for (slot, addr) in out[20..].as_chunks_mut::<8>().0.iter_mut().enumerate() {
                let local = self.link_address(slot as u8).ok_or(Invalid::Command)?;
                addr[..6].copy_from_slice(&local.0);
            }
        } else {
            out[13] = 0xff;
        }
        Ok(out.len())
    }
}

/// Beacon and data link selection in multi-link mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Active {
    /// Use the same single link for beacons and data.
    Single = 0,
    /// Process beacons and data on all links.
    All = 1,
    /// Process beacons on one link and data on all links.
    Data = 2,
    /// Process beacons on all links and data on one link.
    Beacons = 3,
}
impl Active {
    /// Decode the returned single-byte policy.
    pub fn parse(raw: u8) -> Result<Self> {
        match raw {
            0 => Ok(Self::Single),
            1 => Ok(Self::All),
            2 => Ok(Self::Data),
            3 => Ok(Self::Beacons),
            _ => Err(Invalid::Event.into()),
        }
    }
    /// Encode the fixed `wl_multink_config_t` including trailing padding.
    pub const fn encode(self) -> [u8; 6] {
        [7, 0, 1, 0, self as u8, 0]
    }
}
