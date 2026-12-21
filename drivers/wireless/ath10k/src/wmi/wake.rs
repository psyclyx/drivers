//! Wake filters and preferred network offload.
//!
//! linux: ath10k/wow.c `ath10k_wow_convert_8023_to_80211`,
//! ath10k/wmi-tlv.c `ath10k_wmi_tlv_op_gen_wow_add_pattern`,
//! `ath10k_wmi_tlv_op_gen_config_pno_start` and corresponding removals.
use super::{
    Command, PARAM, address, checked_vdev,
    ids::{cmd, tag},
    init::WAKE_FILTERS,
    single,
};
use crate::{Result, htt::Format};
use eth::MacAddr;
use qca_fw::wmi::tag::{ARRAY_BYTE, ARRAY_UINT32};
use wlan::{Band, Channel};

mod report;
pub use report::{Bitmap, ChannelSwitch, Payload, Report};

/// Largest bitmap or bytemask.
pub const PATTERN_BYTES: usize = 148;
/// Maximum target offset.
pub const MAX_OFFSET: usize = 128;

hw::flags! {
    /// WMI wakeup event mask.
    pub struct Triggers(u32){
        /// Missed beacons.
        LOST_BEACON=0,"WOW_BMISS_EVENT";
        /// A better AP was discovered.
        ROAM=1,"WOW_BETTER_AP_EVENT";
        /// Received deauthentication.
        DEAUTH=2,"WOW_DEAUTH_RECVD_EVENT";
        /// Wake-on-LAN magic packet.
        MAGIC=3,"WOW_MAGIC_PKT_RECVD_EVENT";
        /// GTK offload failure.
        GTK_ERROR=4,"WOW_GTK_ERR_EVENT";
        /// Key exchange.
        HANDSHAKE=5,"WOW_FOURWAY_HSHAKE_EVENT";
        /// Received EAPOL.
        EAPOL=6,"WOW_EAPOL_RECVD_EVENT";
        /// Preferred network found.
        NETWORK=7,"WOW_NLO_DETECTED_EVENT";
        /// Peer disassociated.
        DISASSOCIATED=8,"WOW_DISASSOC_RECVD_EVENT";
        /// Bitmap pattern matched.
        PATTERN=9,"WOW_PATTERN_MATCH_EVENT";
        /// Channel switch announcement.
        SWITCH=10,"WOW_CSA_IE_EVENT";
        /// Probe request containing a WPS IE.
        PROBE=11,"WOW_PROBE_REQ_WPS_IE_EVENT";
        /// Incoming authentication.
        AUTH=12,"WOW_AUTH_REQ_EVENT";
        /// Incoming association.
        ASSOC=13,"WOW_ASSOC_REQ_EVENT";
        /// Incoming HTT traffic.
        DATA=14,"WOW_HTT_EVENT";
        /// IPv6 router advertisement matched.
        ROUTER=15,"WOW_RA_MATCH_EVENT";
        /// Radar detected.
        RADAR=21,"WOW_DFS_PHYERR_RADAR_EVENT";
        /// Beacon.
        BEACON=22,"WOW_BEACON_EVENT";
        /// A client was removed.
        KICKOUT=23,"WOW_CLIENT_KICKOUT_EVENT";
        /// Wi-Fi Aware discovery event.
        NAN=24,"WOW_NAN_EVENT";
    }
}
impl Triggers {
    /// Select or remove this group of events.
    pub fn encode(self, out: &mut [u8], vdev: u8, enable: bool) -> Result<usize> {
        if self.is_empty() || self.0 & !(0xe0_ffff | Self::NAN.0) != 0 {
            return Err(PARAM);
        }
        single(
            out,
            cmd::WOW_ENABLE_DISABLE_WAKE_EVENT,
            tag::WOW_ADD_DEL_EVT_CMD,
            &[checked_vdev(vdev)?, enable.into(), self.0],
        )
    }
}

/// A wake filter in Ethernet packet coordinates. The mask has one byte
/// per input byte. For native decapsulation, the destination, source
/// and EtherType move into the three-address header and SNAP fields.
#[derive(Debug, Clone, Copy)]
pub struct Pattern<'a> {
    /// Interface.
    pub vdev: u8,
    /// Target slot.
    pub slot: u8,
    /// Byte offset from the Ethernet destination address.
    pub offset: u8,
    /// Bytes to compare.
    pub bytes: &'a [u8],
    /// Significant bits in each corresponding byte.
    pub mask: &'a [u8],
}

/// Map one Ethernet byte position onto a native three-address MPDU.
#[must_use]
pub const fn native_offset(ethernet: u16) -> u32 {
    ethernet as u32
        + match ethernet {
            0..=5 => 4,
            6..=11 => 10,
            _ => 18,
        }
}
impl Pattern<'_> {
    /// Encode the nested bitmap and the five trailing arrays. Pass the
    /// receive format selected during INIT.
    pub fn encode(self, out: &mut [u8], format: Format) -> Result<usize> {
        let slot = u32::from(self.slot);
        let n = self.bytes.len();
        if slot >= WAKE_FILTERS
            || n == 0
            || n > PATTERN_BYTES
            || self.mask.len() != n
            || !matches!(format, Format::Native | Format::Ethernet)
        {
            return Err(PARAM);
        }
        let pos = |i: usize| {
            let off = usize::from(self.offset) + i;
            if format == Format::Native {
                native_offset(off as u16) as usize
            } else {
                off
            }
        };
        let offset = pos(0);
        let len = pos(n - 1) - offset + 1;
        if offset > MAX_OFFSET || len > PATTERN_BYTES {
            return Err(PARAM);
        }
        let mut w = Command::new(out, cmd::WOW_ADD_WAKE_PATTERN)?;
        w.words(
            tag::WOW_ADD_PATTERN_CMD,
            &[checked_vdev(self.vdev)?, slot, 0],
        )?;
        let mut nested = w.array(316)?;
        let b = nested.reserve(tag::WOW_BITMAP_PATTERN_T, 312)?;
        for i in 0..n {
            let at = pos(i) - offset;
            b[at] = self.bytes[i];
            b[PATTERN_BYTES + at] = self.mask[i];
        }
        b[296..300].copy_from_slice(&(offset as u32).to_le_bytes());
        b[300..304].copy_from_slice(&(len as u32).to_le_bytes());
        b[304..308].copy_from_slice(&(len as u32).to_le_bytes());
        b[308..].copy_from_slice(&slot.to_le_bytes());
        for _ in 0..3 {
            w.array(0)?;
        }
        w.words(ARRAY_UINT32, &[])?;
        w.words(ARRAY_UINT32, &[0])?;
        Ok(w.finish())
    }
}

/// Remove one bitmap pattern.
pub fn remove(out: &mut [u8], vdev: u8, slot: u8) -> Result<usize> {
    let slot = u32::from(slot);
    if slot >= WAKE_FILTERS {
        return Err(PARAM);
    }
    single(
        out,
        cmd::WOW_DEL_WAKE_PATTERN,
        tag::WOW_DEL_PATTERN_CMD,
        &[checked_vdev(vdev)?, slot, 0],
    )
}

/// Preferred-network match.
#[derive(Debug, Clone, Copy)]
pub struct Network<'a> {
    /// Nonempty network name.
    pub ssid: &'a [u8],
    /// Optional minimum signal in dBm.
    pub threshold: Option<i16>,
    /// Hidden network requiring directed probes.
    pub hidden: bool,
}

/// Two-phase preferred network offload.
#[derive(Debug, Clone, Copy)]
pub struct NetworkList<'a> {
    /// Host interface.
    pub vdev: u8,
    /// One to sixteen match sets.
    pub networks: &'a [Network<'a>],
    /// Up to 48 channels.
    pub channels: &'a [Channel],
    /// Passive scan policy.
    pub passive: bool,
    /// Fast scan period in milliseconds.
    pub fast: u32,
    /// Initial fast scan count.
    pub iterations: u32,
    /// Subsequent scan period in milliseconds.
    pub slow: u32,
    /// Delay in seconds.
    pub delay: u32,
    /// Optional private source address and fixed-bit mask.
    pub privacy: Option<(MacAddr, MacAddr)>,
}
impl NetworkList<'_> {
    /// Start network list offload.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        if self.networks.is_empty()
            || self.networks.len() > 16
            || self.channels.len() > 48
            || self.fast == 0
            || self.iterations == 0
            || self.slow < self.fast
            || self.channels.iter().any(|x| x.band() == Band::Ghz6)
        {
            return Err(PARAM);
        }
        let mut hdr = [0u32; 28];
        hdr[0] = 0x42 | u32::from(self.passive) << 8;
        hdr[1] = checked_vdev(self.vdev)?;
        hdr[2] = self.iterations;
        hdr[3] = 40;
        hdr[4] = 110;
        hdr[9] = self.fast;
        hdr[10] = self.slow;
        hdr[11] = self.networks.len() as u32;
        hdr[12] = self.channels.len() as u32;
        hdr[13] = self.delay;
        if let Some((source, mask)) = self.privacy {
            if source.is_multicast() || !mask.is_multicast() {
                return Err(PARAM);
            }
            hdr[0] |= 0xc00;
            hdr[14..16].copy_from_slice(&address(source));
            hdr[16..18].copy_from_slice(&address(mask));
        }
        let mut w = Command::new(out, cmd::NETWORK_LIST_OFFLOAD_CONFIG)?;
        w.words(tag::NLO_CONFIG_CMD, &hdr)?;
        let mut list = w.array(76 * self.networks.len())?;
        for n in self.networks {
            if n.ssid.is_empty() || n.ssid.len() > 32 || self.passive && n.hidden {
                return Err(PARAM);
            }
            let b = list.reserve(ARRAY_BYTE, 72)?;
            b[0] = 1;
            b[4] = n.ssid.len() as u8;
            b[8..8 + n.ssid.len()].copy_from_slice(n.ssid);
            if let Some(dbm) = n.threshold {
                if !(-299..0).contains(&dbm) {
                    return Err(PARAM);
                }
                b[56] = 1;
                b[60..64].copy_from_slice(&i32::from(dbm).to_le_bytes());
            }
            b[64] = 1;
            b[68] = if n.hidden { 2 } else { 0 };
        }
        let channels = w.reserve(ARRAY_UINT32, self.channels.len() * 4)?;
        for (word, ch) in channels
            .as_chunks_mut::<4>()
            .0
            .iter_mut()
            .zip(self.channels)
        {
            *word = u32::from(ch.mhz()).to_le_bytes();
        }
        Ok(w.finish())
    }
}

/// Stop network list offload.
pub fn stop_networks(out: &mut [u8], vdev: u8) -> Result<usize> {
    let mut w = Command::new(out, cmd::NETWORK_LIST_OFFLOAD_CONFIG)?;
    let mut hdr = [0u32; 28];
    hdr[0] = 1;
    hdr[1] = checked_vdev(vdev)?;
    w.words(tag::NLO_CONFIG_CMD, &hdr)?;
    w.array(0)?;
    w.words(ARRAY_UINT32, &[])?;
    Ok(w.finish())
}
