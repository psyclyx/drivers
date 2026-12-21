//! Address selection for firmware-managed scans.
//! linux: `include/wlioctl.h` wl_scanmac_config_t and `wl_cfgscan.c`
//! wl_cfg80211_scan_mac_config.

use crate::{Invalid, Result};
use eth::MacAddr;

hw::flags! {
    /// Firmware scans and address rotation settings for `scanmac`.
    pub struct Scans(u16) {
        /// Scan while disconnected.
        UNASSOCIATED=0,"unassociated";
        /// Firmware roaming scans.
        ROAM=1,"associated-roam";
        /// Preferred-network offload while associated.
        PREFERRED=2,"associated-preferred";
        /// Host-requested scans while associated.
        HOST=3,"associated-host";
        /// Request a fresh address for every probe.
        PER_PROBE=4,"per-probe";
        /// Request a fresh address for every scan channel.
        PER_CHANNEL=5,"per-channel";
    }
}

/// One `WL_SCANMAC_SUBCMD_CONFIG`. Select at least one scan type.
/// Rotation is performed by firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Address {
    /// Base station address or prefix. The address must be unicast.
    pub base: MacAddr,
    /// Set bits are chosen by firmware. The individual/group and
    /// universal/local bits must remain fixed.
    pub random: [u8; 6],
    /// A combination of scan types and optional rotation settings.
    pub scans: Scans,
}

impl Address {
    /// The DHD `WL_USE_RANDOMIZED_SCAN` configuration for disconnected
    /// scans and explicit host scans while associated. Randomize 46
    /// bits of a locally administered unicast address.
    pub const LINUX: Self = Self {
        base: MacAddr([2, 0, 0, 0, 0, 0]),
        random: [0xfc, 0xff, 0xff, 0xff, 0xff, 0xff],
        scans: Scans::UNASSOCIATED.with(Scans::HOST),
    };

    /// Convert a cfg80211-style keep mask. DHD honors only whole-byte
    /// randomization. A partial byte stays fixed. Always preserve the
    /// two address-class bits even if the first byte is selected.
    #[must_use]
    pub fn from_keep_mask(base: MacAddr, keep: [u8; 6], scans: Scans) -> Self {
        let mut random = keep.map(|byte| if byte == 0 { 0xff } else { 0 });
        random[0] &= 0xfc;
        Self {
            base,
            random,
            scans,
        }
    }

    /// Encode the complete `scanmac` argument including the subcommand
    /// header. No enabled bit is changed by this command.
    pub fn encode(self) -> Result<[u8; 20]> {
        if !self.base.is_valid()
            || self.random[0] & 3 != 0
            || !self.scans.intersects(Scans(0xf))
            || self.scans.0 > 0x3f
        {
            return Err(Invalid::Command.into());
        }
        let mut out = [0; 20];
        out[0] = 2;
        out[2] = 16;
        out[4..10].copy_from_slice(&self.base.0);
        out[10..16].copy_from_slice(&self.random);
        out[16..18].copy_from_slice(&self.scans.0.to_le_bytes());
        Ok(out)
    }
}
