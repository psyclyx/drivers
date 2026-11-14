//! Control verb payloads and their responses (HDA 1.0a §7.3.3; Linux
//! `AC_AMP_*`, `AC_PINCTL_*`, `AC_EAPDBTL_*`, `AC_PWRST_*`, `AC_CONV_*`,
//! `AC_PINSENSE_*`, `AC_UNSOL_*`, `AC_CLIST_*`).

use pure_hw::bitfield;

use super::params::{ConnListLen, PinCaps, vref_cap};

// ---------------------------------------------------------------------------
// Amplifier gain / mute
// ---------------------------------------------------------------------------

/// Payload of `SET_AMP_GAIN_MUTE` (16 bits): which amp(s) and the value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct AmpSet {
    /// Apply to the output amplifier (`AC_AMP_SET_OUTPUT`).
    pub output: bool,
    /// Apply to the input amplifier(s) (`AC_AMP_SET_INPUT`).
    pub input: bool,
    /// Apply to the left channel (`AC_AMP_SET_LEFT`).
    pub left: bool,
    /// Apply to the right channel (`AC_AMP_SET_RIGHT`).
    pub right: bool,
    /// Input index (`AC_AMP_SET_INDEX`), ignored for the output amp.
    pub index: u8,
    /// Mute (`AC_AMP_MUTE`).
    pub mute: bool,
    /// Gain step (`AC_AMP_GAIN`, 7 bits).
    pub gain: u8,
}

impl AmpSet {
    /// Encode (`HDA_COMPOSE_AMP_VAL` + `encode_amp` in Linux build the same
    /// bits).
    #[inline]
    #[must_use]
    pub const fn payload(self) -> u16 {
        ((self.output as u16) << 15)
            | ((self.input as u16) << 14)
            | ((self.left as u16) << 13)
            | ((self.right as u16) << 12)
            | (((self.index & 0xf) as u16) << 8)
            | ((self.mute as u16) << 7)
            | (self.gain & 0x7f) as u16
    }
    /// Decode a payload a codec received.
    #[inline]
    #[must_use]
    pub const fn from_payload(p: u16) -> Self {
        Self {
            output: p & (1 << 15) != 0,
            input: p & (1 << 14) != 0,
            left: p & (1 << 13) != 0,
            right: p & (1 << 12) != 0,
            index: ((p >> 8) & 0xf) as u8,
            mute: p & 0x80 != 0,
            gain: (p & 0x7f) as u8,
        }
    }
    /// Both channels of the output amp.
    #[inline]
    #[must_use]
    pub const fn output_stereo(mute: bool, gain: u8) -> Self {
        Self {
            output: true,
            input: false,
            left: true,
            right: true,
            index: 0,
            mute,
            gain,
        }
    }
    /// Both channels of input amp `index`.
    #[inline]
    #[must_use]
    pub const fn input_stereo(index: u8, mute: bool, gain: u8) -> Self {
        Self {
            output: false,
            input: true,
            left: true,
            right: true,
            index,
            mute,
            gain,
        }
    }
}

/// Payload of `GET_AMP_GAIN_MUTE`: which single amp to read.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct AmpGet {
    /// Output amp (`AC_AMP_GET_OUTPUT`) rather than input.
    pub output: bool,
    /// Left channel (`AC_AMP_GET_LEFT`) rather than right.
    pub left: bool,
    /// Input index (`AC_AMP_GET_INDEX`).
    pub index: u8,
}

impl AmpGet {
    /// Encode.
    #[inline]
    #[must_use]
    pub const fn payload(self) -> u16 {
        ((self.output as u16) << 15) | ((self.left as u16) << 13) | (self.index & 0xf) as u16
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub const fn from_payload(p: u16) -> Self {
        Self {
            output: p & (1 << 15) != 0,
            left: p & (1 << 13) != 0,
            index: (p & 0xf) as u8,
        }
    }
}

bitfield! {
    /// One amplifier's gain/mute byte, as `GET_AMP_GAIN_MUTE` returns it
    /// and `SET_AMP_GAIN_MUTE` carries it.
    pub struct AmpValue(u8) {
        /// Gain step (`AC_AMP_GAIN`).
        GAIN: [0..7],
        /// Muted (`AC_AMP_MUTE`, `HDA_AMP_MUTE`).
        MUTE: [7],
    }
}

// ---------------------------------------------------------------------------
// Pin widget control
// ---------------------------------------------------------------------------

bitfield! {
    /// Pin Widget Control (`AC_PINCTL_*`), 8 bits.
    pub struct PinCtl(u8) {
        /// VREF enable (`AC_PINCTL_VREFEN`); also encoded packet type on
        /// digital pins (`AC_PINCTL_EPT`).
        VREFEN: [0..3],
        /// Input enable (`AC_PINCTL_IN_EN`).
        IN_EN: [5],
        /// Output enable (`AC_PINCTL_OUT_EN`).
        OUT_EN: [6],
        /// Headphone amplifier enable (`AC_PINCTL_HP_EN`).
        HP_EN: [7],
    }
}

/// `AC_PINCTL_VREF_*` codes.
pub mod vref {
    /// Hi-Z.
    pub const HIZ: u8 = 0;
    /// 50%.
    pub const V50: u8 = 1;
    /// Ground.
    pub const GRD: u8 = 2;
    /// 80%.
    pub const V80: u8 = 4;
    /// 100%.
    pub const V100: u8 = 5;
}

impl PinCtl {
    /// `PIN_IN`.
    pub const IN: Self = Self(0x20);
    /// `PIN_OUT`.
    pub const OUT: Self = Self(0x40);
    /// `PIN_HP`: output with the headphone amp.
    pub const HP: Self = Self(0xc0);
    /// `PIN_VREF80`: input with 80% bias (the usual microphone setting).
    pub const VREF80: Self = Self(0x20 | vref::V80);
    /// `PIN_VREF50`.
    pub const VREF50: Self = Self(0x20 | vref::V50);
    /// `PIN_VREFGRD`.
    pub const VREFGRD: Self = Self(0x20 | vref::GRD);
    /// `PIN_VREFHIZ`.
    pub const VREFHIZ: Self = Self(0x20 | vref::HIZ);
    /// `PIN_VREF100`.
    pub const VREF100: Self = Self(0x20 | vref::V100);

    /// `snd_hda_correct_pin_ctl`: drop what the pin cannot do. An output
    /// request on an input-only pin loses `OUT_EN`/`HP_EN`; `HP_EN` goes
    /// without `HP_DRV`; an input request on an output-only pin loses
    /// `IN_EN` and the VREF; an unsupported VREF steps down through
    /// 100 → 80 → 50 → GRD → HIZ until one the pin supports.
    #[must_use]
    pub const fn corrected(self, caps: PinCaps) -> Self {
        // cap_lists[]: (VREF_100, V100), (VREF_80, V80), (VREF_50, V50), (VREF_GRD, GRD)
        const LIST: [(u8, u32); 4] = [
            (vref::V100, vref_cap::V100),
            (vref::V80, vref_cap::V80),
            (vref::V50, vref_cap::V50),
            (vref::GRD, vref_cap::GRD),
        ];
        let mut val = self.0;
        if val == 0 {
            return self;
        }
        if caps.0 == 0 {
            // "don't know what to do..."
            return self;
        }
        if val & 0x40 != 0 {
            if caps.0 & (1 << 4) == 0 {
                val &= !(0x40 | 0x80);
            } else if val & 0x80 != 0 && caps.0 & (1 << 3) == 0 {
                val &= !0x80;
            }
        }
        if val & 0x20 != 0 {
            if caps.0 & (1 << 5) == 0 {
                val &= !(0x20 | 0x07);
            } else {
                let vcap = (caps.0 >> 8) & 0xff;
                let mut v = val & 0x07;
                let mut i = 0;
                while i < LIST.len() {
                    if v == LIST[i].0 && vcap & LIST[i].1 == 0 {
                        v = if i == LIST.len() - 1 {
                            vref::HIZ
                        } else {
                            LIST[i + 1].0
                        };
                    }
                    i += 1;
                }
                val = (val & !0x07) | v;
            }
        }
        Self(val)
    }

    /// `snd_hda_get_default_vref`: the VREF to bias a microphone with, the
    /// strongest the pin offers, in Linux's order 80 → 50 → 100 → GRD → HIZ.
    #[must_use]
    pub const fn default_vref(caps: PinCaps) -> u8 {
        let vcap = (caps.0 >> 8) & 0xff;
        if vcap & vref_cap::V80 != 0 {
            vref::V80
        } else if vcap & vref_cap::V50 != 0 {
            vref::V50
        } else if vcap & vref_cap::V100 != 0 {
            vref::V100
        } else if vcap & vref_cap::GRD != 0 {
            vref::GRD
        } else {
            vref::HIZ
        }
    }
}

// ---------------------------------------------------------------------------
// EAPD / BTL, power, converter, sense, unsolicited
// ---------------------------------------------------------------------------

bitfield! {
    /// EAPD/BTL Enable (`AC_EAPDBTL_*`).
    pub struct EapdBtl(u8) {
        /// Balanced output (`AC_EAPDBTL_BALANCED`).
        BALANCED: [0],
        /// External amplifier power down control: 1 = amplifier on (`AC_EAPDBTL_EAPD`).
        EAPD: [1],
        /// Left/right swap (`AC_EAPDBTL_LR_SWAP`).
        LR_SWAP: [2],
    }
}

/// Power states (`AC_PWRST_D0..D3`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum PowerState {
    /// Fully on.
    D0 = 0,
    /// D1.
    D1 = 1,
    /// D2.
    D2 = 2,
    /// Off.
    D3 = 3,
}

impl PowerState {
    /// From a 4-bit code (values above 3 are clamped to D3, which is how
    /// the actual-state field reads for a powered-down node).
    #[inline]
    #[must_use]
    pub const fn from_code(c: u8) -> Self {
        match c & 0xf {
            0 => Self::D0,
            1 => Self::D1,
            2 => Self::D2,
            _ => Self::D3,
        }
    }
}

bitfield! {
    /// `GET_POWER_STATE` response (`AC_PWRST_SETTING`, `AC_PWRST_ACTUAL`...).
    pub struct PowerStateStatus(u32) {
        /// Requested state.
        SETTING: [0..4],
        /// Actual state.
        ACTUAL: [4..8],
        /// Error (`AC_PWRST_ERROR`): the codec rejected the request.
        ERROR: [8],
        /// Clock stop OK (`AC_PWRST_CLK_STOP_OK`).
        CLK_STOP_OK: [9],
        /// Setting reset (`AC_PWRST_SETTING_RESET`).
        SETTING_RESET: [10],
    }
}

impl PowerStateStatus {
    /// `snd_hdac_check_power_state`: an error counts as "matches"
    /// (Linux stops waiting), otherwise the actual state must equal `target`.
    #[inline]
    #[must_use]
    pub const fn matches(self, target: PowerState) -> bool {
        if self.0 & (1 << 8) != 0 {
            return true;
        }
        ((self.0 >> 4) & 0xf) as u8 == target as u8
    }
    /// The actual state.
    #[inline]
    #[must_use]
    pub const fn actual(self) -> PowerState {
        PowerState::from_code(((self.0 >> 4) & 0xf) as u8)
    }
    /// A response saying `state` is both set and reached.
    #[inline]
    #[must_use]
    pub const fn settled(state: PowerState) -> Self {
        Self((state as u32) | ((state as u32) << 4))
    }
}

/// Converter stream and channel (`SET_CHANNEL_STREAMID` payload,
/// `GET_CONV` response; `AC_CONV_STREAM`, `AC_CONV_CHANNEL`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct ConvStream {
    /// Stream tag, 1..=15 (0 detaches the converter).
    pub stream: u8,
    /// First channel of the stream this converter takes.
    pub channel: u8,
}

impl ConvStream {
    /// Encode: `stream << 4 | channel`.
    #[inline]
    #[must_use]
    pub const fn payload(self) -> u8 {
        ((self.stream & 0xf) << 4) | (self.channel & 0xf)
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub const fn from_payload(p: u8) -> Self {
        Self {
            stream: (p >> 4) & 0xf,
            channel: p & 0xf,
        }
    }
}

bitfield! {
    /// `GET_PIN_SENSE` response (`AC_PINSENSE_*`).
    pub struct PinSense(u32) {
        /// Impedance (`AC_PINSENSE_IMPEDANCE_MASK`).
        IMPEDANCE: [0..31],
        /// Presence detect (`AC_PINSENSE_PRESENCE`).
        PRESENCE: [31],
    }
}

impl PinSense {
    /// ELD valid (`AC_PINSENSE_ELDV`, bit 30, HDMI pins; overlaps the
    /// impedance field on analog pins).
    #[inline]
    #[must_use]
    pub const fn eld_valid(self) -> bool {
        self.0 & (1 << 30) != 0
    }
}

/// `SET_UNSOLICITED_ENABLE` payload (`AC_UNSOL_TAG`, `AC_UNSOL_ENABLED`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct UnsolEnable {
    /// Deliver unsolicited responses.
    pub enabled: bool,
    /// Tag returned in the response (6 bits).
    pub tag: u8,
}

impl UnsolEnable {
    /// Encode.
    #[inline]
    #[must_use]
    pub const fn payload(self) -> u8 {
        ((self.enabled as u8) << 7) | (self.tag & 0x3f)
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub const fn from_payload(p: u8) -> Self {
        Self {
            enabled: p & 0x80 != 0,
            tag: p & 0x3f,
        }
    }
}

// ---------------------------------------------------------------------------
// Connection list entries
// ---------------------------------------------------------------------------

/// How `GET_CONNECT_LIST` responses are laid out, from the connection
/// list length parameter (`snd_hdac_get_connections`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConnListForm {
    /// Bits per entry: 8 (short) or 16 (long).
    pub shift: u8,
    /// Entries per 32-bit response: 4 or 2.
    pub per_word: u8,
    /// Number of entries in the list.
    pub len: u8,
}

/// One connection list entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ConnEntry {
    /// The node id (7 or 15 bits; node ids fit in 7).
    pub nid: u8,
    /// Range flag: this entry closes a range from the previous entry + 1
    /// up to `nid` inclusive.
    pub range: bool,
}

impl ConnListForm {
    /// From `AC_PAR_CONNLIST_LEN`.
    #[inline]
    #[must_use]
    pub const fn from_param(p: ConnListLen) -> Self {
        if p.0 & 0x80 != 0 {
            Self {
                shift: 16,
                per_word: 2,
                len: (p.0 & 0x7f) as u8,
            }
        } else {
            Self {
                shift: 8,
                per_word: 4,
                len: (p.0 & 0x7f) as u8,
            }
        }
    }
    /// The index to pass to `GET_CONNECT_LIST` for entry `i`: Linux reads a
    /// fresh word whenever `i % num_elems == 0`, with payload `i`.
    #[inline]
    #[must_use]
    pub const fn word_index(self, i: u8) -> u8 {
        i - i % self.per_word
    }
    /// Entry `pos` (0-based within the word) of a `GET_CONNECT_LIST` response.
    #[inline]
    #[must_use]
    pub const fn entry(self, word: u32, pos: u8) -> ConnEntry {
        let v = word >> (pos as u32 * self.shift as u32);
        let mask = (1u32 << (self.shift - 1)) - 1;
        ConnEntry {
            nid: (v & mask) as u8,
            range: v & (1 << (self.shift - 1)) != 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn amp_payloads() {
        // snd_hda_codec_amp_stereo(nid, HDA_OUTPUT, 0, 0xff, 0): both channels, output, gain 0
        let s = AmpSet::output_stereo(false, 0);
        assert_eq!(s.payload(), 0xb000);
        let s = AmpSet::input_stereo(2, true, 0x1f);
        assert_eq!(s.payload(), 0x7200 | 0x80 | 0x1f);
        assert_eq!(AmpSet::from_payload(s.payload()), s);
        let g = AmpGet {
            output: true,
            left: true,
            index: 0,
        };
        assert_eq!(g.payload(), 0xa000);
        assert_eq!(AmpGet::from_payload(0x2003).index, 3);
        assert!(AmpValue(0x80).is_set(AmpValue::MUTE));
        assert_eq!(AmpValue(0xca).get(AmpValue::GAIN), 0x4a);
    }

    #[test]
    fn pin_ctl_correction() {
        let out_only = PinCaps(1 << 4);
        assert_eq!(PinCtl::HP.corrected(out_only), PinCtl::OUT);
        assert_eq!(PinCtl::IN.corrected(out_only), PinCtl(0));
        let hp = PinCaps((1 << 4) | (1 << 3));
        assert_eq!(PinCtl::HP.corrected(hp), PinCtl::HP);
        let in_only = PinCaps(1 << 5);
        assert_eq!(PinCtl::HP.corrected(in_only), PinCtl(0));
        assert_eq!(PinCtl::VREF80.corrected(in_only), PinCtl::IN);
        let in80 = PinCaps((1 << 5) | (vref_cap::V80 << 8));
        assert_eq!(PinCtl::VREF80.corrected(in80), PinCtl::VREF80);
        assert_eq!(PinCtl::VREF100.corrected(in80), PinCtl::VREF80);
        let in50grd = PinCaps((1 << 5) | ((vref_cap::V50 | vref_cap::GRD) << 8));
        assert_eq!(PinCtl::VREF80.corrected(in50grd), PinCtl::VREF50);
        assert_eq!(PinCtl::VREF100.corrected(in50grd), PinCtl::VREF50);
        let in_grd = PinCaps((1 << 5) | (vref_cap::GRD << 8));
        assert_eq!(PinCtl::VREF100.corrected(in_grd), PinCtl::VREFGRD);
        let in_none = PinCaps(1 << 5);
        assert_eq!(PinCtl::VREF100.corrected(in_none), PinCtl::VREFHIZ);
        assert_eq!(PinCtl(0).corrected(out_only), PinCtl(0));
        assert_eq!(PinCtl::HP.corrected(PinCaps(0)), PinCtl::HP);
        assert_eq!(PinCtl::default_vref(in80), vref::V80);
        assert_eq!(PinCtl::default_vref(in50grd), vref::V50);
        assert_eq!(
            PinCtl::default_vref(PinCaps(vref_cap::V100 << 8)),
            vref::V100
        );
        assert_eq!(PinCtl::default_vref(in_grd), vref::GRD);
        assert_eq!(PinCtl::default_vref(PinCaps(0)), vref::HIZ);
    }

    #[test]
    fn misc_payloads() {
        assert_eq!(
            ConvStream {
                stream: 1,
                channel: 0
            }
            .payload(),
            0x10
        );
        assert_eq!(
            ConvStream::from_payload(0x52),
            ConvStream {
                stream: 5,
                channel: 2
            }
        );
        assert!(PowerStateStatus::settled(PowerState::D0).matches(PowerState::D0));
        assert!(!PowerStateStatus(0x30).matches(PowerState::D0));
        assert!(PowerStateStatus(0x133).matches(PowerState::D0));
        assert_eq!(PowerStateStatus(0x30).actual(), PowerState::D3);
        assert_eq!(PowerState::from_code(7), PowerState::D3);
        assert!(PinSense(0x8000_0000).is_set(PinSense::PRESENCE));
        assert!(PinSense(0x4000_0000).eld_valid());
        assert_eq!(
            UnsolEnable {
                enabled: true,
                tag: 0x21
            }
            .payload(),
            0xa1
        );
        assert_eq!(
            UnsolEnable::from_payload(0x21),
            UnsolEnable {
                enabled: false,
                tag: 0x21
            }
        );
        assert!(EapdBtl(2).is_set(EapdBtl::EAPD));
    }

    #[test]
    fn conn_list_forms() {
        let short = ConnListForm::from_param(ConnListLen(3));
        assert_eq!((short.shift, short.per_word, short.len), (8, 4, 3));
        assert_eq!(short.word_index(5), 4);
        // Linux example: 0x00030402 means entries 2, 4, then 3 as a range? No:
        // bytes 02 04 03: nids 2, 4, 3.
        assert_eq!(
            short.entry(0x0003_0402, 0),
            ConnEntry {
                nid: 2,
                range: false
            }
        );
        assert_eq!(
            short.entry(0x0003_8402, 1),
            ConnEntry {
                nid: 4,
                range: true
            }
        );
        let long = ConnListForm::from_param(ConnListLen(0x82));
        assert_eq!((long.shift, long.per_word, long.len), (16, 2, 2));
        assert_eq!(
            long.entry(0x8010_0002, 1),
            ConnEntry {
                nid: 0x10,
                range: true
            }
        );
        assert_eq!(
            long.entry(0x8010_0002, 0),
            ConnEntry {
                nid: 2,
                range: false
            }
        );
    }

    proptest! {
        #[test]
        fn amp_set_roundtrip(p: u16) {
            prop_assert_eq!(AmpSet::from_payload(p).payload(), p);
        }
        #[test]
        fn amp_get_roundtrip(p in prop::bits::u16::masked(0xa00f)) {
            prop_assert_eq!(AmpGet::from_payload(p).payload(), p);
        }
        #[test]
        fn conv_roundtrip(p: u8) {
            prop_assert_eq!(ConvStream::from_payload(p).payload(), p);
        }
        #[test]
        fn unsol_roundtrip(p in prop::bits::u8::masked(0xbf)) {
            prop_assert_eq!(UnsolEnable::from_payload(p).payload(), p);
        }
        /// A corrected pin control never asks for something the caps deny.
        #[test]
        fn corrected_is_within_caps(val: u8, caps: u32) {
            let caps = PinCaps(caps);
            let c = PinCtl(val).corrected(caps);
            if caps.0 != 0 && val != 0 {
                if c.is_set(PinCtl::OUT_EN) { prop_assert!(caps.is_set(PinCaps::OUT)); }
                if c.is_set(PinCtl::HP_EN) { prop_assert!(caps.is_set(PinCaps::HP_DRV) || !c.is_set(PinCtl::OUT_EN)); }
                if c.is_set(PinCtl::IN_EN) {
                    prop_assert!(caps.is_set(PinCaps::IN));
                    let v = c.get(PinCtl::VREFEN);
                    let vcap = caps.get(PinCaps::VREF);
                    match v {
                        vref::V100 => prop_assert!(vcap & vref_cap::V100 != 0),
                        vref::V80 => prop_assert!(vcap & vref_cap::V80 != 0),
                        vref::V50 => prop_assert!(vcap & vref_cap::V50 != 0),
                        vref::GRD => prop_assert!(vcap & vref_cap::GRD != 0),
                        _ => {}
                    }
                }
            } else {
                prop_assert_eq!(c, PinCtl(val));
            }
        }
    }
}
