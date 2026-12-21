//! Packet and protocol offloads for a sleeping host.
//! linux: `include/wlioctl.h`, `include/wlioctl_defs.h`,
//! `wl_cfg80211.c` wl_cfg80211_start_mkeep_alive and
//! `brcmfmac/cfg80211.c` brcmf_config_wowl_pattern.
use crate::{Invalid, Result};
use eth::MacAddr;

hw::flags! {
    /// Firmware ARP agent configuration.
    pub struct Arp(u32){
        /// Enable agent.
        AGENT=0,"agent";
        /// Learn IP and MAC mappings from packets.
        SNOOP=1,"snoop";
        /// Respond to local requests.
        HOST_REPLY=2,"host-auto-reply";
        /// Respond to peers during suspend.
        PEER_REPLY=3,"peer-auto-reply";
        /// Update host cache.
        UPDATE=4,"update";
    }
}
hw::flags! {
    /// Wake-on-WLAN request and reason bits.
    pub struct WakeOn(u32){
        /// Magic packet.
        MAGIC=0,"magic";
        /// Configured pattern.
        PATTERN=1,"pattern";
        /// Disassociation or deauthentication.
        DISCONNECT=2,"disconnect";
        /// Retransmit limit.
        RETRY=3,"retransmit";
        /// Missed beacons.
        BEACON=4,"beacon-loss";
        /// Four-way handshake message 1.
        M1=6,"m1";
        /// EAP identity request.
        EAP=7,"eap";
        /// Group rekey failure.
        GTK=10,"gtk-failure";
        /// ARP offload.
        ARP=12,"arp";
        /// Preferred network found.
        NETWORK=16,"network";
        /// Firmware halted.
        HALT=21,"halt";
        /// Unassociated.
        UNASSOCIATED=24,"unassociated";
        /// Bus link lost.
        LINK_DOWN=31,"link-down";
    }
}
/// Wake indication latched by firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Indication {
    /// PCI wake asserted.
    pub pci: bool,
    /// Firmware reason bitmap.
    pub reasons: WakeOn,
}
/// A wake pattern indexed from the beginning of an Ethernet frame.
/// Each mask bit selects a byte in `pattern`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pattern<'a> {
    /// Pattern identifier.
    pub id: u32,
    /// Byte offset in the frame.
    pub offset: u16,
    /// One bit per byte, low bit first.
    pub mask: &'a [u8],
    /// Matching bytes.
    pub pattern: &'a [u8],
}
impl Pattern<'_> {
    /// Write a `wowl_pattern` add request.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        let len = self.pattern.len();
        if len == 0 || len > usize::from(u16::MAX) || self.mask.len() != len.div_ceil(8) {
            return Err(Invalid::Command.into());
        }
        let start = 32 + self.mask.len();
        let out = out.get_mut(..start + len).ok_or(Invalid::Command)?;
        out[..32].fill(0);
        out[..3].copy_from_slice(b"add");
        out[4..8].copy_from_slice(&(self.mask.len() as u32).to_le_bytes());
        out[8..10].copy_from_slice(&self.offset.to_le_bytes());
        out[12..16].copy_from_slice(&((start - 4) as u32).to_le_bytes());
        out[16..20].copy_from_slice(&(len as u32).to_le_bytes());
        out[20..24].copy_from_slice(&self.id.to_le_bytes());
        out[32..start].copy_from_slice(self.mask);
        out[start..].copy_from_slice(self.pattern);
        Ok(out.len())
    }
    /// Clear the entire pattern list.
    pub fn clear() -> [u8; 32] {
        let mut out = [0; 32];
        out[..3].copy_from_slice(b"clr");
        out[12] = 28;
        out
    }
}

/// Multicast subscription list. Reject unicast addresses.
pub fn multicast(list: &[MacAddr], out: &mut [u8]) -> Result<usize> {
    if list.len() > usize::from(u16::MAX) || list.iter().any(|m| !m.is_multicast()) {
        return Err(Invalid::Command.into());
    }
    let out = out.get_mut(..4 + list.len() * 6).ok_or(Invalid::Command)?;
    out[..4].copy_from_slice(&(list.len() as u32).to_le_bytes());
    for (entry, m) in out[4..].as_chunks_mut::<6>().0.iter_mut().zip(list) {
        *entry = m.0;
    }
    Ok(out.len())
}

/// Neighbor discovery address update.
/// linux: `dhd_common.c` dhd_ndo_add_ip_with_type and
/// dhd_ndo_remove_ip_by_type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Neighbor {
    /// Add a host IPv6 address, optionally anycast.
    Add([u8; 16], bool),
    /// Remove a host address.
    Remove([u8; 16]),
    /// Clear the IPv6 table.
    Clear,
}
impl Neighbor {
    /// Encode the v1 `nd_hostip` protocol. Returns the valid prefix length.
    pub fn encode(self, out: &mut [u8; 28]) -> usize {
        out.fill(0);
        out[0] = 1;
        out[2] = match self {
            Self::Add(ip, anycast) => {
                out[8..24].copy_from_slice(&ip);
                out[24] = anycast.into();
                1
            }
            Self::Remove(ip) => {
                out[8..24].copy_from_slice(&ip);
                2
            }
            Self::Clear => 5,
        };
        out[4] = if self == Self::Clear { 8 } else { 28 };
        usize::from(out[4])
    }
}

/// Periodic keep-alive slot. An empty frame selects a null data packet.
/// Use [`Self::stop`] to release the slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KeepAlive<'a> {
    /// Firmware slot.
    pub id: u8,
    /// Period in milliseconds. Zero stops this slot.
    pub period: u32,
    /// Send the first packet immediately.
    pub immediate: bool,
    /// Firmware retry count.
    pub retries: u16,
    /// Full Ethernet header and payload.
    pub frame: &'a [u8],
}
impl KeepAlive<'_> {
    /// A slot cancellation request.
    pub const fn stop(id: u8) -> Self {
        Self {
            id,
            period: 0,
            immediate: false,
            retries: 0,
            frame: &[],
        }
    }
    /// Encode `wl_mkeep_alive_pkt_v2_t`.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        let n = self.frame.len();
        if self.period > 0x7fff_ffff
            || (self.period == 0 && self != Self::stop(self.id))
            || n > usize::from(u16::MAX)
            || (n != 0 && n < 14)
        {
            return Err(Invalid::Command.into());
        }
        let bytes = out.get_mut(..15 + n).ok_or(Invalid::Command)?;
        bytes[..15].fill(0);
        bytes[0] = 2;
        bytes[2] = 15;
        bytes[4..8]
            .copy_from_slice(&(self.period | (u32::from(self.immediate) << 31)).to_le_bytes());
        bytes[8..10].copy_from_slice(&(n as u16).to_le_bytes());
        bytes[10..12].copy_from_slice(&self.retries.to_le_bytes());
        bytes[14] = self.id;
        bytes[15..].copy_from_slice(self.frame);
        Ok(bytes.len())
    }
}
