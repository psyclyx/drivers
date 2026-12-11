//! The 32-bit command word a CORB entry (or the immediate command register)
//! carries (HDA 1.0a §7.1.1; Linux `snd_hdac_make_cmd()`).
//!
//! ```text
//!  31  28 27 26    20 19                    0
//! +------+--+--------+------------------------+
//! | CAd  |I |  NID   |  verb + payload        |
//! +------+--+--------+------------------------+
//! ```
//!
//! The low 20 bits are either a 12-bit verb id with an 8-bit payload
//! (`AC_VERB_GET_*`, `AC_VERB_SET_*` with small arguments) or a 4-bit verb
//! id with a 16-bit payload (set stream format, set amp gain, the
//! coefficient verbs). Linux composes both as `(verb << 8) | parm` with
//! `verb` a 12-bit number whose low eight bits are zero for the long form;
//! a codec (QEMU's `hda_audio_command`) tells them apart by the verb's
//! top nibble: `0x7` selects the 12/8 form.

use crate::error::Invalid;

/// Codec parameter ids (`AC_PAR_*`), the payload of
/// [`verb::PARAMETERS`].
pub mod param {
    /// Vendor and device id.
    pub const VENDOR_ID: u8 = 0x00;
    /// Subsystem id.
    pub const SUBSYSTEM_ID: u8 = 0x01;
    /// Revision id.
    pub const REV_ID: u8 = 0x02;
    /// Subordinate node count.
    pub const NODE_COUNT: u8 = 0x04;
    /// Function group type.
    pub const FUNCTION_TYPE: u8 = 0x05;
    /// Audio function group capabilities.
    pub const AUDIO_FG_CAP: u8 = 0x08;
    /// Audio widget capabilities.
    pub const AUDIO_WIDGET_CAP: u8 = 0x09;
    /// Supported PCM rates and bit depths.
    pub const PCM: u8 = 0x0a;
    /// Supported stream formats.
    pub const STREAM: u8 = 0x0b;
    /// Pin capabilities.
    pub const PIN_CAP: u8 = 0x0c;
    /// Input amplifier capabilities.
    pub const AMP_IN_CAP: u8 = 0x0d;
    /// Connection list length.
    pub const CONNLIST_LEN: u8 = 0x0e;
    /// Supported power states.
    pub const POWER_STATE: u8 = 0x0f;
    /// Processing capabilities.
    pub const PROC_CAP: u8 = 0x10;
    /// GPIO count.
    pub const GPIO_CAP: u8 = 0x11;
    /// Output amplifier capabilities.
    pub const AMP_OUT_CAP: u8 = 0x12;
    /// Volume knob capabilities.
    pub const VOL_KNB_CAP: u8 = 0x13;
    /// Device list length (display pins).
    pub const DEVLIST_LEN: u8 = 0x15;
    /// HDMI LPCM capabilities.
    pub const HDMI_LPCM_CAP: u8 = 0x20;
}

/// Verb ids (`AC_VERB_*`), 12-bit. The 4/16 "set" verbs are written as
/// Linux writes them: the 4-bit id in the high nibble of a 12-bit number.
#[allow(clippy::module_inception)]
pub mod verb {
    /// Get stream format (4/16).
    pub const GET_STREAM_FORMAT: u16 = 0x0a00;
    /// Get amplifier gain/mute (4/16).
    pub const GET_AMP_GAIN_MUTE: u16 = 0x0b00;
    /// Get processing coefficient (4/16).
    pub const GET_PROC_COEF: u16 = 0x0c00;
    /// Get coefficient index (4/16).
    pub const GET_COEF_INDEX: u16 = 0x0d00;
    /// Get parameter (payload: `param::*`).
    pub const PARAMETERS: u16 = 0x0f00;
    /// Get connection select.
    pub const GET_CONNECT_SEL: u16 = 0x0f01;
    /// Get connection list entries starting at the payload index.
    pub const GET_CONNECT_LIST: u16 = 0x0f02;
    /// Get processing state.
    pub const GET_PROC_STATE: u16 = 0x0f03;
    /// Get SDI select.
    pub const GET_SDI_SELECT: u16 = 0x0f04;
    /// Get power state.
    pub const GET_POWER_STATE: u16 = 0x0f05;
    /// Get converter stream/channel.
    pub const GET_CONV: u16 = 0x0f06;
    /// Get pin widget control.
    pub const GET_PIN_WIDGET_CONTROL: u16 = 0x0f07;
    /// Get unsolicited response enable.
    pub const GET_UNSOLICITED_RESPONSE: u16 = 0x0f08;
    /// Get pin sense.
    pub const GET_PIN_SENSE: u16 = 0x0f09;
    /// Get beep control.
    pub const GET_BEEP_CONTROL: u16 = 0x0f0a;
    /// Get EAPD/BTL enable.
    pub const GET_EAPD_BTLENABLE: u16 = 0x0f0c;
    /// Get digital converter control 1.
    pub const GET_DIGI_CONVERT_1: u16 = 0x0f0d;
    /// Get volume knob control.
    pub const GET_VOLUME_KNOB_CONTROL: u16 = 0x0f0f;
    /// Get GPIO data.
    pub const GET_GPIO_DATA: u16 = 0x0f15;
    /// Get GPIO mask.
    pub const GET_GPIO_MASK: u16 = 0x0f16;
    /// Get GPIO direction.
    pub const GET_GPIO_DIRECTION: u16 = 0x0f17;
    /// Get pin default configuration.
    pub const GET_CONFIG_DEFAULT: u16 = 0x0f1c;
    /// Get subsystem id (function group).
    pub const GET_SUBSYSTEM_ID: u16 = 0x0f20;
    /// Get stripe control.
    pub const GET_STRIPE_CONTROL: u16 = 0x0f24;
    /// Get converter channel count.
    pub const GET_CVT_CHAN_COUNT: u16 = 0x0f2d;

    /// Set stream format (4/16).
    pub const SET_STREAM_FORMAT: u16 = 0x200;
    /// Set amplifier gain/mute (4/16).
    pub const SET_AMP_GAIN_MUTE: u16 = 0x300;
    /// Set processing coefficient (4/16).
    pub const SET_PROC_COEF: u16 = 0x400;
    /// Set coefficient index (4/16).
    pub const SET_COEF_INDEX: u16 = 0x500;
    /// Set connection select.
    pub const SET_CONNECT_SEL: u16 = 0x701;
    /// Set processing state.
    pub const SET_PROC_STATE: u16 = 0x703;
    /// Set SDI select.
    pub const SET_SDI_SELECT: u16 = 0x704;
    /// Set power state.
    pub const SET_POWER_STATE: u16 = 0x705;
    /// Set converter stream/channel.
    pub const SET_CHANNEL_STREAMID: u16 = 0x706;
    /// Set pin widget control.
    pub const SET_PIN_WIDGET_CONTROL: u16 = 0x707;
    /// Set unsolicited response enable.
    pub const SET_UNSOLICITED_ENABLE: u16 = 0x708;
    /// Execute pin sense (trigger impedance measurement).
    pub const SET_PIN_SENSE: u16 = 0x709;
    /// Set beep control.
    pub const SET_BEEP_CONTROL: u16 = 0x70a;
    /// Set EAPD/BTL enable.
    pub const SET_EAPD_BTLENABLE: u16 = 0x70c;
    /// Set digital converter control 1.
    pub const SET_DIGI_CONVERT_1: u16 = 0x70d;
    /// Set digital converter control 2.
    pub const SET_DIGI_CONVERT_2: u16 = 0x70e;
    /// Set volume knob control.
    pub const SET_VOLUME_KNOB_CONTROL: u16 = 0x70f;
    /// Set GPIO data.
    pub const SET_GPIO_DATA: u16 = 0x715;
    /// Set GPIO mask.
    pub const SET_GPIO_MASK: u16 = 0x716;
    /// Set GPIO direction.
    pub const SET_GPIO_DIRECTION: u16 = 0x717;
    /// Set pin default configuration byte 0.
    pub const SET_CONFIG_DEFAULT_BYTES_0: u16 = 0x71c;
    /// Set pin default configuration byte 1.
    pub const SET_CONFIG_DEFAULT_BYTES_1: u16 = 0x71d;
    /// Set pin default configuration byte 2.
    pub const SET_CONFIG_DEFAULT_BYTES_2: u16 = 0x71e;
    /// Set pin default configuration byte 3.
    pub const SET_CONFIG_DEFAULT_BYTES_3: u16 = 0x71f;
    /// Set stripe control.
    pub const SET_STRIPE_CONTROL: u16 = 0x724;
    /// Set converter channel count.
    pub const SET_CVT_CHAN_COUNT: u16 = 0x72d;
    /// Function group reset.
    pub const SET_CODEC_RESET: u16 = 0x7ff;
}

/// Node id of the root node (`AC_NODE_ROOT`).
pub const NODE_ROOT: u8 = 0;

/// How the low 20 bits of a [`Verb`] split.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VerbForm {
    /// 12-bit verb id (`0x7xx`, `0xfxx`, ...) with an 8-bit payload.
    Short {
        /// The 12-bit verb id.
        verb: u16,
        /// The payload.
        payload: u8,
    },
    /// 4-bit verb id, given as Linux writes it (`0x200`, `0x300`, ..., with
    /// the low byte zero), with a 16-bit payload.
    Long {
        /// The verb id, `0x?00`.
        verb: u16,
        /// The payload.
        payload: u16,
    },
}

/// One encoded command: a CORB entry or the immediate command word.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct Verb(pub u32);

impl Verb {
    /// Bytes of a CORB entry.
    pub const SIZE: usize = 4;
    /// The value Linux rejects (`snd_hdac_bus_exec_verb_unlocked`: `cmd == ~0`).
    pub const INVALID: Self = Self(u32::MAX);

    /// Compose a command as `snd_hdac_make_cmd()` does: `addr << 28 | nid <<
    /// 20 | verb << 8 | parm`, rejecting out-of-range fields (Linux: "out of
    /// range cmd"). Additionally rejects a payload wider than eight bits for
    /// a verb whose low byte is non-zero, which Linux would silently
    /// corrupt by overlap.
    #[inline]
    pub const fn new(cad: u8, nid: u8, verb: u16, payload: u16) -> Result<Self, Invalid> {
        if cad & !0xf != 0 || nid & !0x7f != 0 || verb & !0xfff != 0 {
            return Err(Invalid::Verb);
        }
        // A 12/8 verb (`0x7xx`/`0xfxx`, the rule `form()` and QEMU's
        // `hda_audio_command` use) or a verb whose low byte is already in use
        // leaves only eight payload bits.
        if (verb & 0x700 == 0x700 || verb & 0xff != 0) && payload > 0xff {
            return Err(Invalid::Verb);
        }
        Ok(Self(
            ((cad as u32) << 28) | ((nid as u32) << 20) | ((verb as u32) << 8) | payload as u32,
        ))
    }

    /// A parameter read: `PARAMETERS` with the parameter id.
    #[inline]
    pub const fn get_parameter(cad: u8, nid: u8, param: u8) -> Result<Self, Invalid> {
        Self::new(cad, nid, verb::PARAMETERS, param as u16)
    }

    /// Codec address, bits 31..28.
    #[inline(always)]
    #[must_use]
    pub const fn cad(self) -> u8 {
        (self.0 >> 28) as u8
    }
    /// Indirect node addressing flag, bit 27 (not in HDA 1.0; always 0 here).
    #[inline(always)]
    #[must_use]
    pub const fn indirect(self) -> bool {
        self.0 & (1 << 27) != 0
    }
    /// Node id, bits 26..20.
    #[inline(always)]
    #[must_use]
    pub const fn nid(self) -> u8 {
        ((self.0 >> 20) & 0x7f) as u8
    }
    /// The 12-bit verb id, bits 19..8, regardless of form.
    #[inline(always)]
    #[must_use]
    pub const fn verb12(self) -> u16 {
        ((self.0 >> 8) & 0xfff) as u16
    }
    /// The low 20 bits: verb and payload together.
    #[inline(always)]
    #[must_use]
    pub const fn data(self) -> u32 {
        self.0 & 0xf_ffff
    }
    /// Split the verb/payload the way a codec does: a `0x7` top nibble
    /// selects the 12/8 form, anything else the 4/16 form (QEMU
    /// `hda_audio_command`; the GET verbs `0xf??` are 12/8 by the same rule
    /// because their payload is at most eight bits).
    #[inline]
    #[must_use]
    pub const fn form(self) -> VerbForm {
        let data = self.data();
        if data & 0x7_0000 == 0x7_0000 {
            VerbForm::Short {
                verb: ((data >> 8) & 0xfff) as u16,
                payload: (data & 0xff) as u8,
            }
        } else {
            VerbForm::Long {
                verb: ((data >> 8) & 0xf00) as u16,
                payload: (data & 0xffff) as u16,
            }
        }
    }
    /// Little-endian bytes of the CORB entry.
    #[inline(always)]
    #[must_use]
    pub const fn to_le_bytes(self) -> [u8; 4] {
        self.0.to_le_bytes()
    }
    /// From the little-endian bytes of a CORB entry.
    #[inline(always)]
    #[must_use]
    pub const fn from_le_bytes(b: [u8; 4]) -> Self {
        Self(u32::from_le_bytes(b))
    }
}

impl core::fmt::Debug for Verb {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "Verb({:#010x}: cad {} nid {:#x} verb {:#05x})",
            self.0,
            self.cad(),
            self.nid(),
            self.verb12()
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_examples() {
        // probe_codec(): (addr << 28) | (AC_NODE_ROOT << 20) | (AC_VERB_PARAMETERS << 8) | AC_PAR_VENDOR_ID
        let v = Verb::get_parameter(2, NODE_ROOT, param::VENDOR_ID).unwrap();
        assert_eq!(v.0, 0x200f_0000);
        assert_eq!((v.cad(), v.nid(), v.verb12()), (2, 0, 0xf00));
        assert_eq!(
            v.form(),
            VerbForm::Short {
                verb: 0xf00,
                payload: 0
            }
        );
        let a = Verb::new(0, 0x14, verb::SET_AMP_GAIN_MUTE, 0xb000).unwrap();
        assert_eq!(a.0, 0x0143_b000);
        assert_eq!(
            a.form(),
            VerbForm::Long {
                verb: 0x300,
                payload: 0xb000
            }
        );
        assert_eq!(Verb::new(16, 0, 0, 0), Err(Invalid::Verb));
        assert_eq!(Verb::new(0, 0x80, 0, 0), Err(Invalid::Verb));
        assert_eq!(Verb::new(0, 0, 0x1000, 0), Err(Invalid::Verb));
        assert_eq!(
            Verb::new(0, 0, verb::SET_POWER_STATE, 0x100),
            Err(Invalid::Verb)
        );
        assert_eq!(Verb::from_le_bytes(a.to_le_bytes()), a);
    }

    proptest! {
        #[test]
        fn roundtrip(cad in 0u8..16, nid in 0u8..128, verb in 0u16..0x1000, payload: u16) {
            let r = Verb::new(cad, nid, verb, payload);
            if (verb & 0x700 == 0x700 || verb & 0xff != 0) && payload > 0xff {
                prop_assert_eq!(r, Err(Invalid::Verb));
            } else {
                let v = r.unwrap();
                prop_assert_eq!(v.cad(), cad);
                prop_assert_eq!(v.nid(), nid);
                prop_assert_eq!(v.verb12(), (verb | (payload >> 8)) & 0xfff);
                match v.form() {
                    VerbForm::Short { verb: vv, payload: p } => {
                        prop_assert_eq!(vv, verb);
                        prop_assert_eq!(u16::from(p), payload);
                    }
                    VerbForm::Long { verb: vv, payload: p } => {
                        prop_assert_eq!(vv, verb & 0xf00);
                        prop_assert_eq!(p, payload | ((verb & 0xff) << 8));
                    }
                }
                prop_assert!(!v.indirect());
            }
        }
    }
}
