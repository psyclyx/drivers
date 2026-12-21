//! Active radiotap configuration as used by the Wondertap v1 provider.
//!
//! linux: `dhd_custom_google.c` dhd_wondertap_ops_init and
//! dhd_wondertap_set_fixed_tx_rate, `wl_android.c` wl_android_art_apply_config,
//! `dhd_linux.c` dhd_set_art_tx_active and dhd_set_art_tx_rate_mask,
//! `include/{bcmwifi_rspec,wlioctl,bcmevent}.h`.
use super::event::{Event, Interface, Kind};
use crate::{Invalid, Result};
use eth::MacAddr;
use wlan::{Band, Width};
use wondertap::{Capabilities, Guard, Preamble, Profile};

/// Firmware ART role in WLC_E_IF indications.
pub const ROLE: u8 = 5;
/// Wondertap v1.4, rate adaptation and A-MSDU.
pub const CAPABILITIES: Capabilities = Capabilities {
    version: 4,
    layout: 0,
    bits: 0x41,
    switch_us: 0,
};

/// WL_ART_CONFIG_VER_1 nested in a 32-bit aligned WL_ART_CMD_CONFIG
/// XTLV. The channel is configured separately.
pub fn filter(bssid: MacAddr) -> Result<[u8; 16]> {
    if !bssid.is_valid() {
        return Err(Invalid::Command.into());
    }
    let mut out = [0; 16];
    out[0] = 2;
    out[2] = 12;
    out[4] = 1;
    out[8..14].copy_from_slice(&bssid.0);
    Ok(out)
}
/// WL_ART_CMD_TXACTIVE.
#[must_use]
pub const fn active(enable: bool) -> [u8; 8] {
    [1, 0, 1, 0, enable as u8, 0, 0, 0]
}
/// WL_ART_CMD_CONN_SELECT, maximum preamble for firmware rate selection.
#[must_use]
pub const fn maximum(rate: Preamble) -> [u8; 8] {
    [3, 0, 1, 0, rate as u8, 0, 0, 0]
}

/// Fixed rate iovar and ratespec. Follow the provider default of
/// automatic bandwidth when the requested width matches the channel.
/// Narrower widths and explicit guard intervals use the corresponding
/// WL_RSPEC fields.
pub fn fixed(profile: Profile) -> Result<(&'static str, u32)> {
    profile.validate().map_err(|_| Invalid::Command)?;
    if profile.adaptive() {
        return Err(Invalid::Command.into());
    }
    let rate = profile.rate;
    let (name, mut word) = match profile.channel.primary().band() {
        Band::Ghz2 => ("2g_rate", 0u32),
        Band::Ghz5 => ("5g_rate", 0x0040_0000),
        Band::Ghz6 => return Err(Invalid::Channel.into()),
    };
    word |= (rate.preamble as u32) << 24 | u32::from(rate.mcs);
    if rate.preamble != Preamble::Ht {
        word |= u32::from(rate.streams) << 4;
    }
    if rate.width != profile.channel.width() {
        word |= match rate.width {
            Width::Mhz20 => 1 << 16,
            Width::Mhz40 => 2 << 16,
            Width::Mhz80 => 3 << 16,
            Width::Mhz160 => 4 << 16,
            _ => return Err(Invalid::Channel.into()),
        };
    }
    word |= match rate.guard {
        Guard::Short => 1 << 23,
        Guard::Ns1600 => 2 << 10,
        Guard::Ns3200 => 3 << 10,
        Guard::Auto | Guard::Ns800 => 0,
    };
    Ok((name, word))
}
/// Successful firmware notification belonging to the ART role.
/// Parse only from a successful synchronized event completion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Notice {
    change: Interface,
    address: MacAddr,
}
impl Notice {
    /// Decode an IF event for creation or removal. Other events are
    /// returned as `None`.
    pub fn parse(event: Event<'_>) -> Result<Option<Self>> {
        if event.kind != Kind::IF {
            return Ok(None);
        }
        let change = event.interface_change()?;
        if change.role != ROLE || !matches!(change.operation, 1 | 2) {
            return Ok(None);
        }
        if event.status != 0
            || change.interface == 0
            || change.bss == 0
            || event.interface != change.interface
            || event.bss != change.bss
        {
            return Err(Invalid::Event.into());
        }
        Ok(Some(Self {
            change,
            address: event.peer,
        }))
    }
    /// Interface operation and indices.
    #[must_use]
    pub const fn change(self) -> Interface {
        self.change
    }
    /// Firmware address carried in the enclosing event.
    #[must_use]
    pub const fn address(self) -> MacAddr {
        self.address
    }
}
