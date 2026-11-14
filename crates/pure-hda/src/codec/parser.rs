//! `snd_hda_parse_pin_defcfg` (`sound/hda/common/auto_parser.c`): sort the
//! pins by their default configuration into the outputs, inputs and
//! digital I/O the generic driver builds controls for.
//!
//! Pure over a [`Codec`]: no verbs, no allocation. The headset/headphone
//! microphone heuristics (`HDA_PINCFG_HEADSET_MIC`, `HEADPHONE_MIC`) are
//! not ported (vendor drivers request them).

use super::{AmpDir, Codec};
use crate::wire::{
    JackDevice, PinConfig, PortConnectivity, WidgetCaps, WidgetType, pincfg::location,
};

/// Output pins per group (`AUTO_CFG_MAX_OUTS` = `HDA_MAX_OUTS`).
pub const MAX_OUTS: usize = 5;
/// Input pins (`AUTO_CFG_MAX_INS`).
pub const MAX_INS: usize = 18;

/// Input pin kinds (`AUTO_PIN_*`), in the order inputs are sorted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum InputType {
    /// Microphone.
    Mic = 0,
    /// Line in.
    LineIn = 1,
    /// CD.
    Cd = 2,
    /// Aux.
    Aux = 3,
}

/// What the primary outputs are (`AUTO_PIN_LINE_OUT`, `SPEAKER_OUT`, `HP_OUT`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum OutType {
    /// Line-out jacks.
    LineOut,
    /// Speakers (fixed-function outputs).
    Speaker,
    /// Headphones.
    HpOut,
}

/// One input pin (`struct auto_pin_cfg_item`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct InputPin {
    /// Node id (0 = none).
    pub pin: u8,
    /// Kind.
    pub kind: Option<InputType>,
    /// The pin's input amp has a volume range (`has_boost_on_pin`).
    pub has_boost: bool,
}

/// `struct auto_pin_cfg`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AutoPinConfig {
    /// Primary outputs, "sorted in the order of Front/Surr/CLFE/Side".
    pub line_outs: u8,
    /// Their pins.
    pub line_out_pins: [u8; MAX_OUTS],
    /// Speaker outputs.
    pub speaker_outs: u8,
    /// Their pins.
    pub speaker_pins: [u8; MAX_OUTS],
    /// Headphone outputs.
    pub hp_outs: u8,
    /// Their pins.
    pub hp_pins: [u8; MAX_OUTS],
    /// What the primary outputs are.
    pub line_out_type: OutType,
    /// Inputs found.
    pub num_inputs: u8,
    /// The inputs, sorted by kind.
    pub inputs: [InputPin; MAX_INS],
    /// Digital outputs.
    pub dig_outs: u8,
    /// Their pins.
    pub dig_out_pins: [u8; 2],
    /// Whether each digital output is HDMI (`HDA_PCM_TYPE_HDMI`) rather than S/PDIF.
    pub dig_out_hdmi: [bool; 2],
    /// Digital input pin (0 = none).
    pub dig_in_pin: u8,
    /// The digital input is HDMI.
    pub dig_in_hdmi: bool,
    /// Mono output pin (0 = none).
    pub mono_out_pin: u8,
}

/// `HDA_PINCFG_*` behaviour flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ParseFlags {
    /// Do not move extra headphones to line-outs (`HDA_PINCFG_NO_HP_FIXUP`).
    pub no_hp_fixup: bool,
    /// Do not take speakers/headphones as the primary outputs when there
    /// are no line-outs (`HDA_PINCFG_NO_LO_FIXUP`).
    pub no_lo_fixup: bool,
}

#[derive(Clone, Copy, Default)]
struct OutPin {
    pin: u8,
    seq: u16,
}

/// Stable insertion sort by sequence (`sort_pins_by_sequence`).
fn sort_by_seq(list: &mut [OutPin]) {
    for i in 1..list.len() {
        let mut j = i;
        while j > 0 && list[j - 1].seq > list[j].seq {
            list.swap(j - 1, j);
            j -= 1;
        }
    }
}

/// `reorder_outputs`: ALSA order is front/surr/clfe/side; HDA 6-channel
/// is front/clfe/surr, 8-channel front/clfe/rear/side.
fn reorder_outputs(nums: u8, pins: &mut [u8; MAX_OUTS]) {
    if nums == 3 || nums == 4 {
        pins.swap(1, 2);
    }
}

impl Default for AutoPinConfig {
    fn default() -> Self {
        Self::EMPTY
    }
}

impl AutoPinConfig {
    /// No pins.
    pub const EMPTY: Self = Self {
        line_outs: 0,
        line_out_pins: [0; MAX_OUTS],
        speaker_outs: 0,
        speaker_pins: [0; MAX_OUTS],
        hp_outs: 0,
        hp_pins: [0; MAX_OUTS],
        line_out_type: OutType::LineOut,
        num_inputs: 0,
        inputs: [InputPin {
            pin: 0,
            kind: None,
            has_boost: false,
        }; MAX_INS],
        dig_outs: 0,
        dig_out_pins: [0; 2],
        dig_out_hdmi: [false; 2],
        dig_in_pin: 0,
        dig_in_hdmi: false,
        mono_out_pin: 0,
    };

    /// The primary output pins.
    #[inline]
    #[must_use]
    pub fn line_outs(&self) -> &[u8] {
        &self.line_out_pins[..usize::from(self.line_outs)]
    }
    /// The speaker pins.
    #[inline]
    #[must_use]
    pub fn speakers(&self) -> &[u8] {
        &self.speaker_pins[..usize::from(self.speaker_outs)]
    }
    /// The headphone pins.
    #[inline]
    #[must_use]
    pub fn headphones(&self) -> &[u8] {
        &self.hp_pins[..usize::from(self.hp_outs)]
    }
    /// The inputs.
    #[inline]
    #[must_use]
    pub fn inputs(&self) -> &[InputPin] {
        &self.inputs[..usize::from(self.num_inputs)]
    }
    /// The digital output pins.
    #[inline]
    #[must_use]
    pub fn dig_outs(&self) -> &[u8] {
        &self.dig_out_pins[..usize::from(self.dig_outs)]
    }

    fn add_input<const N: usize>(&mut self, codec: &Codec<N>, nid: u8, kind: InputType) {
        if usize::from(self.num_inputs) < MAX_INS {
            self.inputs[usize::from(self.num_inputs)] = InputPin {
                pin: nid,
                kind: Some(kind),
                has_boost: codec.amp_caps(nid, AmpDir::Input).has_volume(),
            };
            self.num_inputs += 1;
        }
    }

    /// `snd_hda_parse_pin_defcfg(codec, cfg, ignore_nids, cond_flags)`.
    #[must_use]
    pub fn parse<const N: usize>(codec: &Codec<N>, ignore: &[u8], flags: ParseFlags) -> Self {
        let mut cfg = Self::EMPTY;
        let mut line_out = [OutPin::default(); MAX_OUTS];
        let mut speaker_out = [OutPin::default(); MAX_OUTS];
        let mut hp_out = [OutPin::default(); MAX_OUTS];
        let mut assoc_line_out: u8 = 0;

        for w in codec.widgets() {
            if !w.is(WidgetType::Pin) || ignore.contains(&w.nid) {
                continue;
            }
            let def: PinConfig = w.pin_cfg;
            let conn = def.connectivity();
            if conn == PortConnectivity::None {
                continue;
            }
            let loc = def.location();
            let mut dev = def.device();
            // "workaround for buggy BIOS setups"
            if dev == JackDevice::LineOut
                && matches!(conn, PortConnectivity::Fixed | PortConnectivity::Both)
            {
                dev = JackDevice::Speaker;
            }
            // check_pincap_validity: "some old hardware don't return the proper pincaps"
            if w.pin_caps.0 != 0 {
                let ok = if dev.is_output() {
                    w.pin_caps.is_set(crate::wire::PinCaps::OUT)
                } else {
                    w.pin_caps.is_set(crate::wire::PinCaps::IN)
                };
                if !ok {
                    continue;
                }
            }
            let seq = def.sequence();
            let assoc = def.association();
            match dev {
                JackDevice::LineOut => {
                    if !w.caps.is_set(WidgetCaps::STEREO) && cfg.mono_out_pin == 0 {
                        cfg.mono_out_pin = w.nid;
                    }
                    if assoc == 0 {
                        continue;
                    }
                    if assoc_line_out == 0 {
                        assoc_line_out = assoc;
                    } else if assoc_line_out != assoc {
                        // "ignore pin with mismatching assoc#"
                        continue;
                    }
                    if usize::from(cfg.line_outs) >= MAX_OUTS {
                        continue;
                    }
                    line_out[usize::from(cfg.line_outs)] = OutPin {
                        pin: w.nid,
                        seq: u16::from(seq),
                    };
                    cfg.line_outs += 1;
                }
                JackDevice::Speaker => {
                    if usize::from(cfg.speaker_outs) >= MAX_OUTS {
                        continue;
                    }
                    speaker_out[usize::from(cfg.speaker_outs)] = OutPin {
                        pin: w.nid,
                        seq: (u16::from(assoc) << 4) | u16::from(seq),
                    };
                    cfg.speaker_outs += 1;
                }
                JackDevice::HpOut => {
                    if usize::from(cfg.hp_outs) >= MAX_OUTS {
                        continue;
                    }
                    hp_out[usize::from(cfg.hp_outs)] = OutPin {
                        pin: w.nid,
                        seq: (u16::from(assoc) << 4) | u16::from(seq),
                    };
                    cfg.hp_outs += 1;
                }
                JackDevice::MicIn => cfg.add_input(codec, w.nid, InputType::Mic),
                JackDevice::LineIn => cfg.add_input(codec, w.nid, InputType::LineIn),
                JackDevice::Cd => cfg.add_input(codec, w.nid, InputType::Cd),
                JackDevice::Aux => cfg.add_input(codec, w.nid, InputType::Aux),
                JackDevice::SpdifOut | JackDevice::DigOtherOut => {
                    if cfg.dig_outs >= 2 {
                        continue;
                    }
                    cfg.dig_out_pins[usize::from(cfg.dig_outs)] = w.nid;
                    cfg.dig_out_hdmi[usize::from(cfg.dig_outs)] = loc == location::HDMI;
                    cfg.dig_outs += 1;
                }
                JackDevice::SpdifIn | JackDevice::DigOtherIn => {
                    cfg.dig_in_pin = w.nid;
                    cfg.dig_in_hdmi = loc == location::HDMI;
                }
                _ => {}
            }
        }

        // "FIX-UP: If no line-out is defined but multiple HPs are found,
        // some of them might be the real line-outs."
        if cfg.line_outs == 0 && cfg.hp_outs > 1 && !flags.no_hp_fixup {
            let mut i = 0usize;
            while i < usize::from(cfg.hp_outs) {
                // "The real HPs should have the sequence 0x0f"
                if hp_out[i].seq & 0x0f == 0x0f {
                    i += 1;
                    continue;
                }
                line_out[usize::from(cfg.line_outs)] = hp_out[i];
                cfg.line_outs += 1;
                cfg.hp_outs -= 1;
                for j in i..usize::from(cfg.hp_outs) {
                    hp_out[j] = hp_out[j + 1];
                }
            }
            for e in hp_out.iter_mut().skip(usize::from(cfg.hp_outs)) {
                *e = OutPin::default();
            }
            if cfg.hp_outs == 0 {
                cfg.line_out_type = OutType::HpOut;
            }
        }

        // "sort by sequence"
        sort_by_seq(&mut line_out[..usize::from(cfg.line_outs)]);
        sort_by_seq(&mut speaker_out[..usize::from(cfg.speaker_outs)]);
        sort_by_seq(&mut hp_out[..usize::from(cfg.hp_outs)]);
        for i in 0..MAX_OUTS {
            cfg.line_out_pins[i] = line_out[i].pin;
            cfg.speaker_pins[i] = speaker_out[i].pin;
            cfg.hp_pins[i] = hp_out[i].pin;
        }

        // "FIX-UP: if no line-outs are detected, try to use speaker or HP
        // pin as a primary output"
        if cfg.line_outs == 0 && !flags.no_lo_fixup {
            if cfg.speaker_outs > 0 {
                cfg.line_outs = cfg.speaker_outs;
                cfg.line_out_pins = cfg.speaker_pins;
                cfg.speaker_outs = 0;
                cfg.speaker_pins = [0; MAX_OUTS];
                cfg.line_out_type = OutType::Speaker;
            } else if cfg.hp_outs > 0 {
                cfg.line_outs = cfg.hp_outs;
                cfg.line_out_pins = cfg.hp_pins;
                cfg.hp_outs = 0;
                cfg.hp_pins = [0; MAX_OUTS];
                cfg.line_out_type = OutType::HpOut;
            }
        }

        reorder_outputs(cfg.line_outs, &mut cfg.line_out_pins);
        reorder_outputs(cfg.hp_outs, &mut cfg.hp_pins);
        reorder_outputs(cfg.speaker_outs, &mut cfg.speaker_pins);

        // "sort inputs in the order of AUTO_PIN_* type" (stable; boost first within a type)
        let n = usize::from(cfg.num_inputs);
        for i in 1..n {
            let mut j = i;
            while j > 0 && Self::input_before(cfg.inputs[j], cfg.inputs[j - 1]) {
                cfg.inputs.swap(j - 1, j);
                j -= 1;
            }
        }
        cfg
    }

    /// `compare_input_type(a, b) > 0`: `a` sorts strictly before `b`.
    fn input_before(a: InputPin, b: InputPin) -> bool {
        if a.kind != b.kind {
            return a.kind < b.kind;
        }
        // "In case one has boost and the other one has not, pick the one with boost first."
        a.has_boost && !b.has_boost
    }

    /// `snd_hda_gen_parse_auto_config`'s "use HP as primary out": when the
    /// primary outputs are speakers and there are at least as many
    /// headphones, swap them (unless `no_primary_hp`).
    pub fn prefer_hp_primary(&mut self) {
        if self.line_out_type == OutType::Speaker
            && self.line_outs <= self.hp_outs
            && self.hp_outs > 0
        {
            self.speaker_outs = self.line_outs;
            self.speaker_pins = self.line_out_pins;
            self.line_outs = self.hp_outs;
            self.line_out_pins = self.hp_pins;
            self.hp_outs = 0;
            self.hp_pins = [0; MAX_OUTS];
            self.line_out_type = OutType::HpOut;
        }
    }

    /// Is there any analog output at all?
    #[must_use]
    pub const fn has_analog_output(&self) -> bool {
        self.line_outs > 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::codec::testcodec::qemu_duplex;
    use crate::wire::{PinCaps, PinConfig, WidgetCaps};

    #[test]
    fn qemu_duplex_config() {
        let c = qemu_duplex();
        let cfg = AutoPinConfig::parse(&c, &[], ParseFlags::default());
        assert_eq!(cfg.line_outs(), &[3]);
        assert_eq!(cfg.line_out_type, OutType::LineOut);
        assert_eq!(cfg.speaker_outs, 0);
        assert_eq!(cfg.hp_outs, 0);
        assert_eq!(cfg.inputs().len(), 1);
        assert_eq!(cfg.inputs()[0].pin, 5);
        assert_eq!(cfg.inputs()[0].kind, Some(InputType::LineIn));
        assert!(!cfg.inputs()[0].has_boost);
        assert_eq!(cfg.dig_outs, 0);
        assert_eq!(cfg.dig_in_pin, 0);
        let ignored = AutoPinConfig::parse(&c, &[3], ParseFlags::default());
        assert_eq!(ignored.line_outs, 0);
        assert!(!ignored.has_analog_output());
    }

    fn pin(nid: u8, cfg: u32, caps: u32) -> crate::codec::Widget {
        let mut w = Codec::<16>::make_widget(nid, WidgetCaps((4 << 20) | 1), &[]);
        w.pin_cfg = PinConfig(cfg);
        w.pin_caps = PinCaps(caps);
        w
    }

    #[test]
    fn realtek_laptop_layout() {
        // ALC269 "Acer AC700" fixup pins plus a line-out and CD.
        let mut c = Codec::<16>::empty(0);
        c.start_nid = 0x12;
        c.push_widget(pin(0x12, 0x99a3_092f, 0x20)).unwrap(); // int mic (fixed)
        c.push_widget(pin(0x13, 0x4000_0000, 0x20)).unwrap(); // not connected
        c.push_widget(pin(0x14, 0x9913_0110, 0x10)).unwrap(); // speaker
        c.push_widget(pin(0x15, 0x0101_1012, 0x10)).unwrap(); // line out rear, assoc 1 seq 2
        c.push_widget(pin(0x16, 0x0101_1011, 0x10)).unwrap(); // line out rear, assoc 1 seq 1
        c.push_widget(pin(0x17, 0x0101_1010, 0x10)).unwrap(); // line out rear, assoc 1 seq 0
        c.push_widget(pin(0x18, 0x03a1_1c20, 0x20)).unwrap(); // mic jack
        c.push_widget(pin(0x19, 0x0133_0030, 0x20)).unwrap(); // CD (fixed)
        c.push_widget(pin(0x1a, 0x0101_1023, 0x10)).unwrap(); // line out, assoc 2: mismatching assoc, ignored
        c.push_widget(pin(0x1b, 0x0101_1000, 0x30)).unwrap(); // line out assoc 0: skipped
        c.push_widget(pin(0x1e, 0x0346_101e, 0x10)).unwrap(); // SPDIF out
        c.push_widget(pin(0x21, 0x0321_101f, 0x18)).unwrap(); // HP out
        let cfg = AutoPinConfig::parse(&c, &[], ParseFlags::default());
        // front/surr/clfe reorder: sorted by seq 0,1,2 -> swap [1] and [2].
        assert_eq!(cfg.line_outs(), &[0x17, 0x15, 0x16]);
        assert_eq!(cfg.line_out_type, OutType::LineOut);
        assert_eq!(cfg.speakers(), &[0x14]);
        assert_eq!(cfg.headphones(), &[0x21]);
        assert_eq!(cfg.dig_outs(), &[0x1e]);
        assert!(!cfg.dig_out_hdmi[0]);
        let kinds: std::vec::Vec<_> = cfg
            .inputs()
            .iter()
            .map(|i| (i.pin, i.kind.unwrap()))
            .collect();
        assert_eq!(
            kinds,
            [
                (0x12, InputType::Mic),
                (0x18, InputType::Mic),
                (0x19, InputType::Cd)
            ]
        );
        // Speaker-only + HP: speaker becomes primary, HP swap makes HP primary.
        let mut c2 = Codec::<16>::empty(0);
        c2.start_nid = 0x14;
        c2.push_widget(pin(0x14, 0x9913_0110, 0x10)).unwrap();
        c2.push_widget(pin(0x15, 0x0321_101f, 0x18)).unwrap();
        let mut cfg2 = AutoPinConfig::parse(&c2, &[], ParseFlags::default());
        assert_eq!(cfg2.line_out_type, OutType::Speaker);
        assert_eq!(cfg2.line_outs(), &[0x14]);
        assert_eq!(cfg2.headphones(), &[0x15]);
        cfg2.prefer_hp_primary();
        assert_eq!(cfg2.line_out_type, OutType::HpOut);
        assert_eq!(cfg2.line_outs(), &[0x15]);
        assert_eq!(cfg2.speakers(), &[0x14]);
        // Two HPs, no line-out: the one without seq 0xf moves to line-out.
        let mut c3 = Codec::<16>::empty(0);
        c3.start_nid = 0x14;
        c3.push_widget(pin(0x14, 0x0221_401f, 0x18)).unwrap();
        c3.push_widget(pin(0x15, 0x0121_1010, 0x18)).unwrap();
        let cfg3 = AutoPinConfig::parse(&c3, &[], ParseFlags::default());
        assert_eq!(cfg3.line_outs(), &[0x15]);
        assert_eq!(cfg3.headphones(), &[0x14]);
        let cfg3b = AutoPinConfig::parse(
            &c3,
            &[],
            ParseFlags {
                no_hp_fixup: true,
                no_lo_fixup: false,
            },
        );
        assert_eq!(cfg3b.line_out_type, OutType::HpOut);
        assert_eq!(cfg3b.line_outs, 2);
        // A line-out with Fixed connectivity is a speaker.
        let mut c4 = Codec::<16>::empty(0);
        c4.start_nid = 0x14;
        c4.push_widget(pin(0x14, 0x9001_0010, 0x10)).unwrap();
        let cfg4 = AutoPinConfig::parse(&c4, &[], ParseFlags::default());
        assert_eq!(cfg4.line_out_type, OutType::Speaker);
        // pincap mismatch drops the pin.
        let mut c5 = Codec::<16>::empty(0);
        c5.start_nid = 0x14;
        c5.push_widget(pin(0x14, 0x0101_1010, 0x20)).unwrap();
        assert_eq!(
            AutoPinConfig::parse(&c5, &[], ParseFlags::default()).line_outs,
            0
        );
    }
}
