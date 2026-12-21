//! Wonder v1 profile and capability negotiation.
//! linux: `wonder/main.c` wonder_ver_match_table, `include/wonder/wondertap.h`,
//! `wonder/nl80211_ven_cmd.c` wonder_tx_rate_sanity_check.
use crate::{Invalid, Result, Unsupported};
use eth::MacAddr;
use wlan::{Band, Definition, Width};

/// Host API version 1.6.5.
pub const HOST: u8 = 10;

/// Version indices for 1.4, 1.5, 1.6.1 through 1.6.3 (aliases),
/// 1.6.4 and 1.6.5.
#[must_use]
pub const fn compatible(version: u8) -> bool {
    matches!(version, 4 | 6 | 8..=HOST)
}

hw::flags! {
    /// Low bits of capability version zero.
    pub struct Features(u32){
        /// Dynamic preamble ceiling.
        RATE_ADAPTATION = 0,"rate_adaptation";
        /// Simultaneous infrastructure station.
        STATION = 1,"sta_coexist";
        /// Simultaneous access point.
        AP = 2,"sap_coexist";
        /// Simultaneous peer-to-peer.
        P2P = 3,"p2p_coexist";
        /// Simultaneous neighbor awareness.
        NAN = 4,"nan_coexist";
        /// Simultaneous ranging.
        RANGING = 5,"ranging_coexist";
        /// Hardware accepts host-formed A-MSDUs.
        AMSDU = 6,"amsdu_aggregation";
        /// Firmware can aggregate MPDUs.
        AMPDU = 7,"ampdu_aggregation";
        /// Channel change on a live virtual interface.
        CHANNEL = 8,"dynamic_freq";
        /// Fixed rate change on a live interface.
        FIXED = 9,"dynamic_fixed_tx_rate";
        /// Management retry limit supported.
        MGMT_RETRY = 10,"custom_mgmt_retry_limit";
        /// Data retry limit supported.
        DATA_RETRY = 11,"custom_data_retry_limit";
        /// Device frame filters.
        FRAME_FILTER = 12,"frame_type_filter";
        /// Timed channel switches.
        HOPPING = 13,"channel_hopping";
        /// High band simultaneous operation.
        HBS = 14,"hbs_support";
    }
}
/// Provider's immutable report during one binding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capabilities {
    /// Interface version.
    pub version: u8,
    /// Layout of `bits`.
    pub layout: u32,
    /// Raw capability word.
    pub bits: u32,
    /// Worst-case channel switch time in microseconds, zero if unknown.
    pub switch_us: u32,
}
impl Capabilities {
    /// Features for layout zero. Ignore reserved bits.
    pub fn features(self) -> Result<Features> {
        if !compatible(self.version) {
            return Err(Unsupported::Version(self.version).into());
        }
        if self.layout != 0 {
            return Err(Unsupported::Layout(self.layout).into());
        }
        Ok(Features(self.bits & 0x7fff))
    }
    /// Maximum spatial streams reported in bits 18 through 15.
    pub fn streams(self) -> Result<Option<u8>> {
        self.features()?;
        let streams = ((self.bits >> 15) & 15) as u8;
        Ok((streams != 0).then_some(streams))
    }
    /// Intersect optional features and verify the fixed rate used
    /// when adaptation is unavailable.
    pub fn select(self, mut profile: Profile) -> Result<Profile> {
        let features = self.features()?;
        profile.validate()?;
        profile.features = Features(profile.features.0 & features.0);
        self.check_rate(profile)?;
        Ok(profile)
    }
    pub(crate) fn check_rate(self, profile: Profile) -> Result<()> {
        if !profile.adaptive() && self.streams()?.is_some_and(|n| profile.rate.streams > n) {
            return Err(Unsupported::Streams.into());
        }
        Ok(())
    }
}

/// Fixed-rate modulation. Values also encode the adaptive preamble limit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Preamble {
    /// IEEE 802.11n.
    Ht = 1,
    /// IEEE 802.11ac.
    Vht = 2,
    /// IEEE 802.11ax.
    He = 3,
}
/// Guard interval selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Guard {
    /// Provider default.
    Auto = 0,
    /// 400 ns (HT and VHT).
    Short = 1,
    /// 800 ns.
    Ns800 = 2,
    /// 1600 ns (HE).
    Ns1600 = 3,
    /// 3200 ns (HE).
    Ns3200 = 4,
}
/// Rate cached before opening and used as the preamble ceiling
/// when rate adaptation is negotiated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fixed {
    /// Modulation family.
    pub preamble: Preamble,
    /// Nominal transmit bandwidth.
    pub width: Width,
    /// Guard time.
    pub guard: Guard,
    /// Spatial streams, starting at one.
    pub streams: u8,
    /// Modulation and coding index. HT includes the stream count.
    pub mcs: u8,
}
impl Fixed {
    /// Check the independent rate fields.
    pub fn validate(self) -> Result<()> {
        let short_ok = matches!(self.guard, Guard::Auto | Guard::Short | Guard::Ns800);
        let valid = !matches!(self.width, Width::Mhz80P80 | Width::Mhz320)
            && (1..=8).contains(&self.streams)
            && match self.preamble {
                Preamble::Ht => {
                    self.width.mhz() <= 40
                        && self.streams <= 4
                        && self.mcs / 8 + 1 == self.streams
                        && short_ok
                }
                Preamble::Vht => self.mcs <= 9 && short_ok,
                Preamble::He => self.mcs <= 11 && self.guard != Guard::Short,
            };
        if !valid {
            return Err(Invalid::Rate.into());
        }
        Ok(())
    }
}
/// Complete, host-authorized initial policy. Keep the address private
/// to this binding. The host supplies fresh randomness.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Profile {
    /// Locally administered unicast address.
    pub mac: MacAddr,
    /// Authorized IBSS identifier.
    pub bssid: MacAddr,
    /// Exact permitted primary and centers.
    pub channel: Definition,
    /// Regulatory domain approved by the host.
    pub country: [u8; 2],
    /// Mandatory cached rate.
    pub rate: Fixed,
    /// Optional [`Features::RATE_ADAPTATION`], [`Features::AMSDU`] and
    /// [`Features::AMPDU`].
    pub features: Features,
}
impl Profile {
    /// Verify all parameters before interacting with the radio.
    pub fn validate(self) -> Result<()> {
        if !self.mac.is_valid()
            || !self.mac.is_local()
            || !self.bssid.is_valid()
            || self.mac == self.bssid
        {
            return Err(Invalid::Address.into());
        }
        if !self.country.iter().all(u8::is_ascii_uppercase) {
            return Err(Invalid::Country.into());
        }
        if self.channel.primary().band() == Band::Ghz6
            || self.channel.punctured() != 0
            || self.channel.second().is_some()
            || self.rate.width.mhz() > self.channel.width().mhz()
        {
            return Err(Invalid::Channel.into());
        }
        let accepted = Features::RATE_ADAPTATION | Features::AMSDU | Features::AMPDU;
        if !accepted.contains(self.features) {
            return Err(Unsupported::Feature.into());
        }
        self.rate.validate()
    }
    /// Whether the rate is a preamble ceiling.
    #[must_use]
    pub const fn adaptive(self) -> bool {
        self.features.contains(Features::RATE_ADAPTATION)
    }
}
