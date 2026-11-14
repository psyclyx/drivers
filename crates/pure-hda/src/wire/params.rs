//! Codec parameter decoders (HDA 1.0a §7.3.4; Linux `AC_PAR_*` results in
//! `include/sound/hda_verbs.h`, `snd_hdac_get_sub_nodes`,
//! `snd_hdac_get_wcaps_type`, `snd_hdac_get_wcaps_channels`).

use pure_hw::bitfield;

bitfield! {
    /// Subordinate Node Count (`AC_PAR_NODE_COUNT`).
    pub struct NodeCount(u32) {
        /// Number of subordinate nodes (Linux masks 15 bits).
        COUNT: [0..15],
        /// First subordinate node id (Linux masks 15 bits).
        START: [16..31],
    }
}

impl NodeCount {
    /// `snd_hdac_get_sub_nodes`: `(start, count)`; an all-ones parameter is
    /// the "no such node" answer and yields `(0, 0)`.
    #[inline]
    #[must_use]
    pub const fn sub_nodes(self) -> (u8, u16) {
        if self.0 == u32::MAX {
            return (0, 0);
        }
        (((self.0 >> 16) & 0x7fff) as u8, (self.0 & 0x7fff) as u16)
    }
}

bitfield! {
    /// Function Group Type (`AC_PAR_FUNCTION_TYPE`).
    pub struct FunctionType(u32) {
        /// Group type (`AC_FGT_TYPE`).
        TYPE: [0..8],
        /// Unsolicited response capable (`AC_FGT_UNSOL_CAP`).
        UNSOL_CAP: [8],
    }
}

/// Function group types (`AC_GRP_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FunctionGroup {
    /// Audio function group (`AC_GRP_AUDIO_FUNCTION`).
    Audio,
    /// Modem function group (`AC_GRP_MODEM_FUNCTION`).
    Modem,
    /// Anything else (vendor-defined, 0x80..).
    Other(u8),
}

impl FunctionType {
    /// The group kind.
    #[inline]
    #[must_use]
    pub const fn group(self) -> FunctionGroup {
        match (self.0 & 0xff) as u8 {
            0x01 => FunctionGroup::Audio,
            0x02 => FunctionGroup::Modem,
            other => FunctionGroup::Other(other),
        }
    }
}

bitfield! {
    /// Audio Function Group Capabilities (`AC_PAR_AUDIO_FG_CAP`).
    pub struct AfgCaps(u32) {
        /// Output delay in samples (`AC_AFG_OUT_DELAY`).
        OUT_DELAY: [0..4],
        /// Input delay in samples (`AC_AFG_IN_DELAY`).
        IN_DELAY: [8..12],
        /// Beep generator present (`AC_AFG_BEEP_GEN`).
        BEEP_GEN: [16],
    }
}

bitfield! {
    /// Audio Widget Capabilities (`AC_PAR_AUDIO_WIDGET_CAP`, `AC_WCAP_*`).
    pub struct WidgetCaps(u32) {
        /// Stereo (`AC_WCAP_STEREO`).
        STEREO: [0],
        /// Input amplifier present (`AC_WCAP_IN_AMP`).
        IN_AMP: [1],
        /// Output amplifier present (`AC_WCAP_OUT_AMP`).
        OUT_AMP: [2],
        /// Amplifier parameters override the function group's (`AC_WCAP_AMP_OVRD`).
        AMP_OVRD: [3],
        /// Format parameters override the function group's (`AC_WCAP_FORMAT_OVRD`).
        FORMAT_OVRD: [4],
        /// Stripe capable (`AC_WCAP_STRIPE`).
        STRIPE: [5],
        /// Processing widget (`AC_WCAP_PROC_WID`).
        PROC_WID: [6],
        /// Unsolicited response capable (`AC_WCAP_UNSOL_CAP`).
        UNSOL_CAP: [7],
        /// Has a connection list (`AC_WCAP_CONN_LIST`).
        CONN_LIST: [8],
        /// Digital (`AC_WCAP_DIGITAL`).
        DIGITAL: [9],
        /// Has power control (`AC_WCAP_POWER`).
        POWER: [10],
        /// Left/right swap (`AC_WCAP_LR_SWAP`).
        LR_SWAP: [11],
        /// Content protection (`AC_WCAP_CP_CAPS`).
        CP_CAPS: [12],
        /// Channel count extension (`AC_WCAP_CHAN_CNT_EXT`).
        CHAN_CNT_EXT: [13..16],
        /// Delay in samples (`AC_WCAP_DELAY`).
        DELAY: [16..20],
        /// Widget type (`AC_WCAP_TYPE`).
        TYPE: [20..24],
    }
}

/// Widget types (`AC_WID_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WidgetType {
    /// Audio output converter (DAC).
    AudioOut,
    /// Audio input converter (ADC).
    AudioIn,
    /// Mixer.
    Mixer,
    /// Selector.
    Selector,
    /// Pin complex.
    Pin,
    /// Power widget.
    Power,
    /// Volume knob.
    VolumeKnob,
    /// Beep generator.
    Beep,
    /// Vendor defined.
    Vendor,
    /// Reserved code.
    Reserved(u8),
}

impl WidgetCaps {
    /// `snd_hdac_get_wcaps_type`: the type code, or `None` for a zero
    /// capability word (Linux returns -1 as "invalid type").
    #[inline]
    #[must_use]
    pub const fn widget_type(self) -> Option<WidgetType> {
        if self.0 == 0 {
            return None;
        }
        Some(match ((self.0 >> 20) & 0xf) as u8 {
            0 => WidgetType::AudioOut,
            1 => WidgetType::AudioIn,
            2 => WidgetType::Mixer,
            3 => WidgetType::Selector,
            4 => WidgetType::Pin,
            5 => WidgetType::Power,
            6 => WidgetType::VolumeKnob,
            7 => WidgetType::Beep,
            0xf => WidgetType::Vendor,
            other => WidgetType::Reserved(other),
        })
    }
    /// `snd_hdac_get_wcaps_channels`: `(CHAN_CNT_EXT + 1) * 2`.
    #[inline]
    #[must_use]
    pub const fn channels(self) -> u32 {
        (((self.0 >> 13) & 7) + 1) * 2
    }
    /// Does this widget type carry audio through it, so a path may pass
    /// (`__parse_nid_path` skips converters and pins as intermediates)?
    #[inline]
    #[must_use]
    pub const fn is_intermediate(self) -> bool {
        matches!(
            self.widget_type(),
            Some(
                WidgetType::Mixer
                    | WidgetType::Selector
                    | WidgetType::Vendor
                    | WidgetType::Reserved(_)
            )
        )
    }
}

bitfield! {
    /// Supported PCM rates and bit depths (`AC_PAR_PCM`, `AC_SUPPCM_*`).
    pub struct PcmCaps(u32) {
        /// Rate bits 0..11 (`AC_SUPPCM_RATES`), see `format::RATE_TABLE`.
        RATES: [0..12],
        /// 8-bit samples.
        BITS_8: [16],
        /// 16-bit samples.
        BITS_16: [17],
        /// 20-bit samples.
        BITS_20: [18],
        /// 24-bit samples.
        BITS_24: [19],
        /// 32-bit samples.
        BITS_32: [20],
    }
}

impl PcmCaps {
    /// `snd_hdac_query_supported_pcm`'s `bps`: the widest bit depth
    /// advertised, or 0.
    #[inline]
    #[must_use]
    pub const fn max_bits(self) -> u8 {
        if self.0 & (1 << 20) != 0 {
            32
        } else if self.0 & (1 << 19) != 0 {
            24
        } else if self.0 & (1 << 18) != 0 {
            20
        } else if self.0 & (1 << 17) != 0 {
            16
        } else if self.0 & (1 << 16) != 0 {
            8
        } else {
            0
        }
    }
}

bitfield! {
    /// Supported stream formats (`AC_PAR_STREAM`, `AC_SUPFMT_*`).
    pub struct StreamCaps(u32) {
        /// PCM.
        PCM: [0],
        /// 32-bit float.
        FLOAT32: [1],
        /// AC-3.
        AC3: [2],
    }
}

bitfield! {
    /// Pin Capabilities (`AC_PAR_PIN_CAP`, `AC_PINCAP_*`).
    pub struct PinCaps(u32) {
        /// Impedance sense capable.
        IMP_SENSE: [0],
        /// Trigger required before a sense read.
        TRIG_REQ: [1],
        /// Presence detect capable.
        PRES_DETECT: [2],
        /// Headphone drive capable.
        HP_DRV: [3],
        /// Output capable.
        OUT: [4],
        /// Input capable.
        IN: [5],
        /// Balanced I/O.
        BALANCE: [6],
        /// HDMI (also Realtek's L/R swap).
        HDMI: [7],
        /// VREF control bits (`AC_PINCAP_VREF`, 0x37 pattern: bits 8,9,10,12,13).
        VREF: [8..16],
        /// EAPD capable.
        EAPD: [16],
        /// DisplayPort.
        DP: [24],
        /// High bit rate.
        HBR: [27],
    }
}

/// `AC_PINCAP_VREF_*` bits within [`PinCaps::VREF`].
pub mod vref_cap {
    /// Hi-Z.
    pub const HIZ: u32 = 1 << 0;
    /// 50%.
    pub const V50: u32 = 1 << 1;
    /// Ground.
    pub const GRD: u32 = 1 << 2;
    /// 80%.
    pub const V80: u32 = 1 << 4;
    /// 100%.
    pub const V100: u32 = 1 << 5;
}

bitfield! {
    /// Amplifier Capabilities (`AC_PAR_AMP_IN_CAP` / `AC_PAR_AMP_OUT_CAP`, `AC_AMPCAP_*`).
    pub struct AmpCaps(u32) {
        /// Step index of 0 dB (`AC_AMPCAP_OFFSET`).
        OFFSET: [0..7],
        /// Number of steps minus one (`AC_AMPCAP_NUM_STEPS`); 0 means a fixed gain.
        NUM_STEPS: [8..15],
        /// Step size in 0.25 dB units minus one (`AC_AMPCAP_STEP_SIZE`).
        STEP_SIZE: [16..23],
        /// Mute capable (`AC_AMPCAP_MUTE`).
        MUTE: [31],
    }
}

impl AmpCaps {
    /// `get_amp_val_to_activate`: the gain/mute byte that activates
    /// (`enable`: 0 dB, unmuted) or deactivates (gain 0, muted if mute
    /// capable) an amp with these capabilities.
    #[inline]
    #[must_use]
    pub const fn activation_value(self, enable: bool) -> u8 {
        let mut val = 0u8;
        if self.0 & (0x7f << 8) != 0 && enable {
            val = (self.0 & 0x7f) as u8;
        }
        if self.0 & (1 << 31) != 0 && !enable {
            val |= 0x80;
        }
        val
    }
    /// Has a volume range (`nid_has_volume`: `NUM_STEPS != 0`)?
    #[inline]
    #[must_use]
    pub const fn has_volume(self) -> bool {
        self.0 & (0x7f << 8) != 0
    }
    /// Can mute (`nid_has_mute`)?
    #[inline]
    #[must_use]
    pub const fn has_mute(self) -> bool {
        self.0 & (1 << 31) != 0
    }
}

bitfield! {
    /// Connection List Length (`AC_PAR_CONNLIST_LEN`, `AC_CLIST_*`).
    pub struct ConnListLen(u32) {
        /// Number of entries.
        LENGTH: [0..7],
        /// Long form: 16-bit entries, two per response.
        LONG: [7],
    }
}

bitfield! {
    /// Supported Power States (`AC_PAR_POWER_STATE`, `AC_PWRST_*SUP`).
    pub struct PowerStateCaps(u32) {
        /// D0.
        D0SUP: [0],
        /// D1.
        D1SUP: [1],
        /// D2.
        D2SUP: [2],
        /// D3.
        D3SUP: [3],
        /// D3cold.
        D3COLDSUP: [4],
        /// S3 D3cold.
        S3D3COLDSUP: [29],
        /// Clock stop.
        CLKSTOP: [30],
        /// Extended power state support (`AC_PWRST_EPSS`).
        EPSS: [31],
    }
}

bitfield! {
    /// Processing Capabilities (`AC_PAR_PROC_CAP`, `AC_PCAP_*`).
    pub struct ProcCaps(u32) {
        /// Benign: can be enabled without changing the audio.
        BENIGN: [0],
        /// Number of coefficients.
        NUM_COEF: [8..16],
    }
}

bitfield! {
    /// GPIO Count (`AC_PAR_GPIO_CAP`, `AC_GPIO_*`).
    pub struct GpioCaps(u32) {
        /// Number of GPIOs.
        IO_COUNT: [0..8],
        /// Number of GPOs.
        O_COUNT: [8..16],
        /// Number of GPIs.
        I_COUNT: [16..24],
        /// Unsolicited response capable.
        UNSOLICITED: [30],
        /// Wake capable.
        WAKE: [31],
    }
}

bitfield! {
    /// Volume Knob Capabilities (`AC_PAR_VOL_KNB_CAP`, `AC_KNBCAP_*`).
    pub struct VolKnobCaps(u32) {
        /// Number of steps.
        NUM_STEPS: [0..7],
        /// Delta: the knob reports changes rather than absolute values.
        DELTA: [7],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn qemu_duplex_values_decode() {
        // Root NODE_COUNT 0x00010001: one function group starting at nid 1.
        assert_eq!(NodeCount(0x0001_0001).sub_nodes(), (1, 1));
        // AFG NODE_COUNT 0x00020004: widgets 2..=5.
        assert_eq!(NodeCount(0x0002_0004).sub_nodes(), (2, 4));
        assert_eq!(NodeCount(u32::MAX).sub_nodes(), (0, 0));
        assert_eq!(FunctionType(1).group(), FunctionGroup::Audio);
        assert_eq!(FunctionType(0x102).group(), FunctionGroup::Modem);
        assert!(FunctionType(0x102).is_set(FunctionType::UNSOL_CAP));
        // QEMU DAC: AUD_OUT | FORMAT_OVRD | AMP_OVRD | OUT_AMP | STEREO
        let dac = WidgetCaps((1 << 4) | (1 << 3) | (1 << 2) | 1); // type 0 = AUD_OUT
        assert_eq!(dac.widget_type(), Some(WidgetType::AudioOut));
        assert_eq!(dac.channels(), 2);
        assert!(!dac.is_intermediate());
        assert_eq!(WidgetCaps(4 << 20).widget_type(), Some(WidgetType::Pin));
        assert_eq!(WidgetCaps(2 << 20).widget_type(), Some(WidgetType::Mixer));
        assert!(WidgetCaps(2 << 20).is_intermediate());
        assert_eq!(
            WidgetCaps(0xf << 20).widget_type(),
            Some(WidgetType::Vendor)
        );
        assert_eq!(WidgetCaps(0).widget_type(), None);
        assert_eq!(WidgetCaps(7 << 13).channels(), 16);
        // QEMU_HDA_AMP_CAPS: MUTE | 0x4a offset | 0x4a steps | step size 3
        let amp = AmpCaps((1 << 31) | 0x4a | (0x4a << 8) | (3 << 16));
        assert_eq!(amp.get(AmpCaps::OFFSET), 0x4a);
        assert_eq!(amp.get(AmpCaps::NUM_STEPS), 0x4a);
        assert!(amp.has_mute() && amp.has_volume());
        assert_eq!(amp.activation_value(true), 0x4a);
        assert_eq!(amp.activation_value(false), 0x80);
        assert_eq!(AmpCaps(0).activation_value(false), 0);
        assert_eq!(AmpCaps(0x4a).activation_value(true), 0);
        let pcm = PcmCaps((1 << 17) | 0x1fc);
        assert_eq!(pcm.max_bits(), 16);
        assert_eq!(PcmCaps(0x1f << 16).max_bits(), 32);
        assert_eq!(PcmCaps(0).max_bits(), 0);
        let c = ConnListLen(0x81);
        assert_eq!(c.get(ConnListLen::LENGTH), 1);
        assert!(c.is_set(ConnListLen::LONG));
        assert!(PowerStateCaps(0x8000_000f).is_set(PowerStateCaps::EPSS));
        assert_eq!(GpioCaps(0x0003_0201).get(GpioCaps::I_COUNT), 3);
        assert_eq!(ProcCaps(0x0000_1001).get(ProcCaps::NUM_COEF), 0x10);
        assert!(VolKnobCaps(0x80).is_set(VolKnobCaps::DELTA));
        assert_eq!(AfgCaps(0x0000_0808).get(AfgCaps::OUT_DELAY), 8);
        assert_eq!(AfgCaps(0x0000_0808).get(AfgCaps::IN_DELAY), 8);
        assert!(StreamCaps(1).is_set(StreamCaps::PCM));
        assert!(PinCaps(0x10).is_set(PinCaps::OUT));
        assert!(PinCaps(0x20).is_set(PinCaps::IN));
    }
}
