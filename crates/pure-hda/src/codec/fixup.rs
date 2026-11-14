//! The vendor fixup machinery's shape (`struct hda_fixup`, `struct
//! hda_pintbl`, `struct hda_quirk`, `snd_hda_pick_fixup`,
//! `__snd_hda_apply_fixup` in `sound/hda/common/auto_parser.c`), with two
//! illustrative Realtek entries from `codecs/realtek/alc269.c`.
//!
//! Vendor codec drivers (`patch_realtek.c` and friends) carry hundreds of
//! board-specific fixups keyed on the PCI or codec subsystem id: pin
//! configuration overrides, extra init verbs, pin control targets, and
//! C functions. This module gives that table a type so a kernel can carry
//! its own list; porting the vendor tables is out of scope.

use pure_hw::PciId;

use super::Codec;
use crate::wire::{PinConfig, Verb};

/// A pin configuration override (`struct hda_pintbl`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PinTbl {
    /// Pin node id.
    pub nid: u8,
    /// Configuration default to install.
    pub val: u32,
}

/// An init verb (`struct hda_verb`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixupVerb {
    /// Node id.
    pub nid: u8,
    /// Verb.
    pub verb: u16,
    /// Payload.
    pub param: u16,
}

/// When a fixup is applied (`HDA_FIXUP_ACT_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FixupAction {
    /// Before the parser runs (pin configurations apply here).
    PreProbe,
    /// After the parser (verbs and pin controls apply here).
    Probe,
    /// At codec init.
    Init,
    /// When building controls.
    Build,
    /// At removal.
    Free,
}

/// A fixup function (`HDA_FIXUP_FUNC`): called with the codec and the action.
pub type FixupFn<const N: usize> = fn(&mut Codec<N>, FixupAction);

/// What a fixup does (`enum hda_fixup.type` and the `v` union).
#[derive(Debug, Clone, Copy)]
pub enum FixupKind<const N: usize> {
    /// Override pin configurations (`HDA_FIXUP_PINS`), at `PreProbe`.
    Pins(&'static [PinTbl]),
    /// Send init verbs (`HDA_FIXUP_VERBS`), at `Probe`.
    Verbs(&'static [FixupVerb]),
    /// Set pin control targets (`HDA_FIXUP_PINCTLS`), at `Probe`.
    PinCtls(&'static [PinTbl]),
    /// A function (`HDA_FIXUP_FUNC`), at every action.
    Func(FixupFn<N>),
}

/// One fixup (`struct hda_fixup`).
#[derive(Debug, Clone, Copy)]
pub struct Fixup<const N: usize> {
    /// What it does.
    pub kind: FixupKind<N>,
    /// Another fixup to apply after (or before, with `chained_before`) this one.
    pub chain: Option<usize>,
    /// Apply the chained fixup first.
    pub chained_before: bool,
}

/// A quirk table row (`struct hda_quirk` / `SND_PCI_QUIRK`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixupQuirk {
    /// Subsystem vendor id.
    pub subvendor: u16,
    /// Subsystem device id (0 matches any).
    pub subdevice: u16,
    /// Bits of the device id to compare (`SND_PCI_QUIRK_MASK`).
    pub subdevice_mask: u16,
    /// Match the codec's subsystem id instead of the PCI function's.
    pub match_codec_ssid: bool,
    /// Index into the fixup list.
    pub fixup: usize,
    /// Board name (Linux keeps it under `CONFIG_SND_DEBUG_VERBOSE`).
    pub name: &'static str,
}

impl FixupQuirk {
    /// `SND_PCI_QUIRK(vendor, device, name, value)`.
    #[must_use]
    pub const fn new(subvendor: u16, subdevice: u16, name: &'static str, fixup: usize) -> Self {
        Self {
            subvendor,
            subdevice,
            subdevice_mask: 0xffff,
            match_codec_ssid: false,
            fixup,
            name,
        }
    }
    /// `hda_quirk_match`.
    #[must_use]
    pub const fn matches(&self, id: PciId) -> bool {
        self.subvendor == id.vendor
            && (self.subdevice == 0 || id.device & self.subdevice_mask == self.subdevice)
    }
}

/// `snd_hda_pick_fixup(codec, NULL, quirk, fixlist)` without model
/// strings: the first row matching the PCI subsystem id (or the codec
/// subsystem id for `match_codec_ssid` rows, or when there is no PCI
/// subsystem id), then the first row matching the codec subsystem id.
#[must_use]
pub fn pick_fixup(pci_ssid: Option<PciId>, codec_ssid: u32, table: &[FixupQuirk]) -> Option<usize> {
    let codec_id = PciId::new((codec_ssid >> 16) as u16, codec_ssid as u16);
    for q in table {
        let use_codec = match pci_ssid {
            Some(p) if p.vendor != 0 && p.device != 0 && !q.match_codec_ssid => {
                if q.matches(p) {
                    return Some(q.fixup);
                }
                false
            }
            _ => true,
        };
        if use_codec && q.matches(codec_id) {
            return Some(q.fixup);
        }
    }
    table.iter().find(|q| q.matches(codec_id)).map(|q| q.fixup)
}

/// `__snd_hda_apply_fixup(codec, id, action, depth)` for the parts that act
/// on the codec object: pin configurations at `PreProbe`, functions at
/// every action; follows chains up to ten deep. Verbs and pin controls
/// need the controller: collect them with [`fixup_verbs`] and send them.
pub fn apply_fixup<const N: usize>(
    codec: &mut Codec<N>,
    list: &[Fixup<N>],
    mut id: usize,
    action: FixupAction,
) {
    let mut depth = 0;
    loop {
        let Some(fix) = list.get(id) else {
            return;
        };
        depth += 1;
        if depth > 10 {
            return;
        }
        if fix.chained_before
            && let Some(c) = fix.chain
        {
            apply_fixup(codec, list, c, action);
        }
        match fix.kind {
            FixupKind::Pins(pins) if action == FixupAction::PreProbe => {
                for p in pins {
                    codec.set_pin_cfg(p.nid, PinConfig(p.val));
                }
            }
            FixupKind::Func(f) => f(codec, action),
            _ => {}
        }
        if fix.chained_before {
            return;
        }
        match fix.chain {
            Some(c) => id = c,
            None => return,
        }
    }
}

/// The verbs a fixup chain sends at `Probe` (`HDA_FIXUP_VERBS`, and
/// `HDA_FIXUP_PINCTLS` as `SET_PIN_WIDGET_CONTROL` verbs), as encoded
/// [`Verb`]s for codec `cad`; `None` entries are out-of-range verbs.
pub fn fixup_verbs<const N: usize>(
    list: &[Fixup<N>],
    mut id: usize,
    cad: u8,
) -> impl Iterator<Item = Verb> + '_ {
    let mut out: [Option<Verb>; 64] = [None; 64];
    let mut n = 0;
    let mut depth = 0;
    while let Some(fix) = list.get(id) {
        depth += 1;
        if depth > 10 {
            break;
        }
        match fix.kind {
            FixupKind::Verbs(vs) => {
                for v in vs {
                    if n < out.len() {
                        out[n] = Verb::new(cad, v.nid, v.verb, v.param).ok();
                        n += 1;
                    }
                }
            }
            FixupKind::PinCtls(pins) => {
                for p in pins {
                    if n < out.len() {
                        out[n] = Verb::new(
                            cad,
                            p.nid,
                            crate::wire::verb::verb::SET_PIN_WIDGET_CONTROL,
                            (p.val & 0xff) as u16,
                        )
                        .ok();
                        n += 1;
                    }
                }
            }
            _ => {}
        }
        if fix.chained_before {
            break;
        }
        match fix.chain {
            Some(c) => id = c,
            None => break,
        }
    }
    out.into_iter().take(n).flatten()
}

/// Illustrative entries from `alc269_fixups[]`.
pub mod alc269 {
    use super::{Fixup, FixupAction, FixupKind, FixupQuirk, PinTbl};
    use crate::codec::Codec;

    /// `ALC269_FIXUP_INV_DMIC`: a function fixup (`alc_fixup_inv_dmic`
    /// flips the digital-mic inversion flag; here a marker).
    pub const INV_DMIC: usize = 0;
    /// `ALC271_FIXUP_DMIC` (chained from `ACER_AC700`; a function fixup in Linux).
    pub const ALC271_DMIC: usize = 1;
    /// `ALC269_FIXUP_ACER_AC700`: pin configurations, chained to `ALC271_DMIC`.
    pub const ACER_AC700: usize = 2;
    /// `ALC233_FIXUP_WUJIE_SPEAKERS`: one pin configuration.
    pub const WUJIE_SPEAKERS: usize = 3;

    /// `ALC269_FIXUP_ACER_AC700` pins.
    pub const ACER_AC700_PINS: &[PinTbl] = &[
        PinTbl {
            nid: 0x12,
            val: 0x99a3_092f,
        }, // int-mic
        PinTbl {
            nid: 0x14,
            val: 0x9913_0110,
        }, // speaker
        PinTbl {
            nid: 0x18,
            val: 0x03a1_1c20,
        }, // mic
        PinTbl {
            nid: 0x1e,
            val: 0x0346_101e,
        }, // SPDIF1
        PinTbl {
            nid: 0x21,
            val: 0x0321_101f,
        }, // HP out
    ];
    /// `ALC233_FIXUP_WUJIE_SPEAKERS` pins.
    pub const WUJIE_PINS: &[PinTbl] = &[
        PinTbl {
            nid: 0x1b,
            val: 0x9017_0150,
        }, // internal speaker
    ];

    fn marker<const N: usize>(_: &mut Codec<N>, _: FixupAction) {}

    /// The fixup list, indexed by the constants above.
    #[must_use]
    pub const fn fixups<const N: usize>() -> [Fixup<N>; 4] {
        [
            Fixup {
                kind: FixupKind::Func(marker::<N>),
                chain: None,
                chained_before: false,
            },
            Fixup {
                kind: FixupKind::Func(marker::<N>),
                chain: None,
                chained_before: false,
            },
            Fixup {
                kind: FixupKind::Pins(ACER_AC700_PINS),
                chain: Some(ALC271_DMIC),
                chained_before: false,
            },
            Fixup {
                kind: FixupKind::Pins(WUJIE_PINS),
                chain: None,
                chained_before: false,
            },
        ]
    }

    /// Rows of `alc269_fixup_tbl[]` for the fixups above.
    pub const QUIRKS: &[FixupQuirk] = &[
        FixupQuirk::new(0x1025, 0x0283, "Acer TravelMate 8371", INV_DMIC),
        FixupQuirk::new(0x1025, 0x047c, "Acer AC700", ACER_AC700),
        FixupQuirk::new(0x1e50, 0x7036, "Acer Gadget E10 ETBook", WUJIE_SPEAKERS),
        FixupQuirk::new(0xc011, 0x1d05, "MECHREVO WUJIE Series", WUJIE_SPEAKERS),
    ];
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::{PinCaps, WidgetCaps};

    #[test]
    fn pick_and_apply() {
        assert_eq!(
            pick_fixup(Some(PciId::new(0x1025, 0x047c)), 0, alc269::QUIRKS),
            Some(alc269::ACER_AC700)
        );
        assert_eq!(
            pick_fixup(Some(PciId::new(0x1025, 0x0001)), 0, alc269::QUIRKS),
            None
        );
        // No PCI ssid: the codec ssid is matched.
        assert_eq!(
            pick_fixup(None, 0x1e50_7036, alc269::QUIRKS),
            Some(alc269::WUJIE_SPEAKERS)
        );
        // PCI ssid misses, codec ssid hits in the second pass.
        assert_eq!(
            pick_fixup(
                Some(PciId::new(0x1028, 0x0001)),
                0xc011_1d05,
                alc269::QUIRKS
            ),
            Some(alc269::WUJIE_SPEAKERS)
        );
        let mut c = Codec::<16>::empty(0);
        c.start_nid = 0x12;
        for nid in 0x12..0x22u8 {
            let mut w = Codec::<16>::make_widget(nid, WidgetCaps((4 << 20) | 1), &[]);
            w.pin_caps = PinCaps(0x30);
            c.push_widget(w).unwrap();
        }
        let list = alc269::fixups::<16>();
        apply_fixup(&mut c, &list, alc269::ACER_AC700, FixupAction::PreProbe);
        assert_eq!(c.pin_cfg(0x14).0, 0x9913_0110);
        assert_eq!(c.pin_cfg(0x21).0, 0x0321_101f);
        assert_eq!(c.pin_cfg(0x13).0, 0);
        let mut c2 = c;
        apply_fixup(&mut c2, &list, alc269::WUJIE_SPEAKERS, FixupAction::Probe);
        assert_eq!(c2.pin_cfg(0x1b).0, 0, "pins apply at PreProbe only");
        assert_eq!(fixup_verbs(&list, alc269::ACER_AC700, 0).count(), 0);
        let verbs: [Fixup<16>; 1] = [Fixup {
            kind: FixupKind::Verbs(&[
                FixupVerb {
                    nid: 0x20,
                    verb: 0x500,
                    param: 0x1a,
                },
                FixupVerb {
                    nid: 0x20,
                    verb: 0x400,
                    param: 0x8c,
                },
            ]),
            chain: None,
            chained_before: false,
        }];
        let vs: std::vec::Vec<Verb> = fixup_verbs(&verbs, 0, 1).collect();
        assert_eq!(vs.len(), 2);
        assert_eq!(vs[0].0, 0x1205_001a);
        let ctls: [Fixup<16>; 1] = [Fixup {
            kind: FixupKind::PinCtls(&[PinTbl {
                nid: 0x21,
                val: 0xc0,
            }]),
            chain: None,
            chained_before: false,
        }];
        let vs: std::vec::Vec<Verb> = fixup_verbs(&ctls, 0, 0).collect();
        assert_eq!(vs[0].0, 0x0217_07c0);
        assert!(FixupQuirk::new(0x1025, 0, "any Acer", 0).matches(PciId::new(0x1025, 0x1234)));
    }
}
