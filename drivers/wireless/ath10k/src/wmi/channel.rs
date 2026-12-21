//! PHY modes, channel geometry and regulatory limits.
//!
//! linux: ath10k_wmi_put_wmi_channel, ath10k_update_channel_list,
//! ath10k_wmi_tlv_op_gen_pdev_set_rd and ath10k_wmi_tlv_op_gen_scan_chan_list.

use super::{
    Command, PARAM,
    ids::{cmd, tag},
    single,
};
use crate::Result;
use wlan::{Band, Definition, Width};

/// Host-selected regulatory controls. Linux obtains these from the
/// current regulatory pair and the device's EEPROM.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Domain {
    /// Current EEPROM domain.
    pub current: u16,
    /// Low- and high-band domain codes.
    pub codes: [u16; 2],
    /// Low- and high-band conformance limits.
    pub limits: [u16; 2],
}
impl Domain {
    /// Encode PDEV_SET_REGDOMAIN for the sole physical interface.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        single(
            out,
            cmd::PDEV_SET_REGDOMAIN,
            tag::PDEV_SET_REGDOMAIN_CMD,
            &[
                0,
                self.current.into(),
                self.codes[0].into(),
                self.codes[1].into(),
                self.limits[0].into(),
                self.limits[1].into(),
            ],
        )
    }
}

/// Transmission family requested for this channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phy {
    /// Legacy 802.11a or b/g.
    Legacy,
    /// High throughput.
    Ht,
    /// Very high throughput.
    Vht,
}
impl Phy {
    /// WMI PHY mode for this family and channel. This generation
    /// supports 2.4 and 5 GHz without puncturing.
    #[must_use]
    pub const fn mode(self, d: Definition) -> Option<u32> {
        use Band::{Ghz2, Ghz5};
        use Width::{Mhz20, Mhz40, Mhz80, Mhz80P80, Mhz160};
        if d.punctured() != 0 {
            return None;
        }
        Some(match (self, d.primary().band(), d.width()) {
            (Self::Legacy, Ghz5, Mhz20) => 0,
            (Self::Legacy, Ghz2, Mhz20) => 1,
            (Self::Ht, Ghz5, Mhz20) => 4,
            (Self::Ht, Ghz2, Mhz20) => 5,
            (Self::Ht, Ghz5, Mhz40) => 6,
            (Self::Ht, Ghz2, Mhz40) => 7,
            (Self::Vht, Ghz5, Mhz20) => 8,
            (Self::Vht, Ghz5, Mhz40) => 9,
            (Self::Vht, Ghz5, Mhz80) => 10,
            (Self::Vht, Ghz2, Mhz20) => 11,
            (Self::Vht, Ghz2, Mhz40) => 12,
            (Self::Vht, Ghz5, Mhz80P80) => 14,
            (Self::Vht, Ghz5, Mhz160) => 15,
            _ => return None,
        })
    }
}

hw::flags! {
    /// Channel restrictions and supported modes.
    pub struct Policy(u32){
        /// A secondary channel above the primary is permitted.
        HT40_PLUS=6,"WMI_CHAN_FLAG_HT40_PLUS";
        /// Passive scanning only.
        PASSIVE=7,"WMI_CHAN_FLAG_PASSIVE";
        /// Ad hoc networking allowed.
        ADHOC=8,"WMI_CHAN_FLAG_ADHOC_ALLOWED";
        /// No AP operation.
        NO_AP=9,"WMI_CHAN_FLAG_AP_DISABLED";
        /// Dynamic frequency selection required.
        DFS=10,"WMI_CHAN_FLAG_DFS";
        /// HT permitted.
        HT=11,"WMI_CHAN_FLAG_ALLOW_HT";
        /// VHT permitted.
        VHT=12,"WMI_CHAN_FLAG_ALLOW_VHT";
        /// Radar restrictions on the other segment.
        DFS_SECOND=15,"WMI_CHAN_FLAG_DFS_CFREQ2";
    }
}

/// A channel and the effective limits supplied by the regulatory owner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Channel {
    /// Validated primary channel, center frequency and width.
    pub definition: Definition,
    /// Active waveform.
    pub phy: Phy,
    /// Allowed modes and usage restrictions.
    pub policy: Policy,
    /// Minimum power in half-dBm.
    pub minimum: u8,
    /// Maximum power in half-dBm.
    pub maximum: u8,
    /// Maximum regulatory power in half-dBm.
    pub regulatory: u8,
    /// Antenna gain cap.
    pub antenna: u8,
}
impl Channel {
    /// Encode the six WMI words. For contiguous 160 MHz the primary
    /// segment center comes first and the 160 MHz center comes second.
    pub fn words(self) -> Result<[u32; 6]> {
        let d = self.definition;
        let phy = self.phy.mode(d).ok_or(PARAM)?;
        let mut policy = self.policy;
        if policy.0 & !0x9fc0 != 0
            || self.minimum > self.maximum
            || self.phy == Phy::Ht && !policy.contains(Policy::HT)
            || self.phy == Phy::Vht && !policy.contains(Policy::VHT)
        {
            return Err(PARAM);
        }
        if policy.intersects(Policy::DFS | Policy::DFS_SECOND) {
            policy = policy.with(Policy::PASSIVE);
        }
        let primary = u32::from(d.primary().mhz());
        let center = u32::from(d.center().mhz());
        let (first, second) = match d.width() {
            Width::Mhz160 => (
                if primary > center {
                    center + 40
                } else {
                    center - 40
                },
                center,
            ),
            Width::Mhz80P80 => (center, u32::from(d.second().ok_or(PARAM)?.mhz())),
            _ => (center, 0),
        };
        if second == 0 && policy.contains(Policy::DFS_SECOND) {
            return Err(PARAM);
        }
        let p = u32::from_le_bytes([self.minimum, self.maximum, self.regulatory, 0]);
        let q = u32::from_le_bytes([self.antenna, self.maximum, 0, 0]);
        Ok([primary, first, second, phy | policy.0, p, q])
    }
    pub(super) fn put(self, w: &mut Command<'_>) -> Result<()> {
        w.words(tag::CHANNEL, &self.words()?)
    }
}

/// Replace the allowed scan list before scanning. Firmware takes
/// legacy single-channel entries with HT/VHT permissions in their flags.
pub fn list(out: &mut [u8], channels: &[Channel]) -> Result<usize> {
    if channels.is_empty() || channels.len() > 64 {
        return Err(PARAM);
    }
    let mut w = Command::new(out, cmd::SCAN_CHAN_LIST)?;
    w.words(tag::SCAN_CHAN_LIST_CMD, &[channels.len() as u32])?;
    let mut items = w.array(channels.len() * 28)?;
    for (i, c) in channels.iter().enumerate() {
        if c.phy != Phy::Legacy
            || channels[..i]
                .iter()
                .any(|x| x.definition.primary() == c.definition.primary())
        {
            return Err(PARAM);
        }
        c.put(&mut items)?;
    }
    Ok(w.finish())
}
