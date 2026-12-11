//! AudioControl interface descriptors (UAC1 4.3.2, UAC2 4.7): the
//! class-specific header, terminals, units and (UAC2) clock entities.
//!
//! Every parser takes the descriptor's own bytes (a
//! [`DescView`](super::DescView) or a slice), checks the type, subtype and
//! the minimum length Linux's `sound/usb/validate.c` requires, and returns
//! `None` otherwise. Variable-length arrays (interface numbers, source
//! pins) are copied into fixed arrays of [`MAX_PINS`] entries; the count
//! field keeps the declared value.

use pure_hw::ByteSource;

use super::{DT_CS_INTERFACE, Uac};

/// `UAC_HEADER`.
pub const HEADER: u8 = 0x01;
/// `UAC_INPUT_TERMINAL`.
pub const INPUT_TERMINAL: u8 = 0x02;
/// `UAC_OUTPUT_TERMINAL`.
pub const OUTPUT_TERMINAL: u8 = 0x03;
/// `UAC_MIXER_UNIT`.
pub const MIXER_UNIT: u8 = 0x04;
/// `UAC_SELECTOR_UNIT`.
pub const SELECTOR_UNIT: u8 = 0x05;
/// `UAC_FEATURE_UNIT`.
pub const FEATURE_UNIT: u8 = 0x06;
/// `UAC2_CLOCK_SOURCE`.
pub const CLOCK_SOURCE: u8 = 0x0a;
/// `UAC2_CLOCK_SELECTOR`.
pub const CLOCK_SELECTOR: u8 = 0x0b;
/// `UAC2_CLOCK_MULTIPLIER`.
pub const CLOCK_MULTIPLIER: u8 = 0x0c;

/// `UAC_TERMINAL_STREAMING`: a USB streaming terminal.
pub const TERMINAL_STREAMING: u16 = 0x0101;
/// `UAC_OUTPUT_TERMINAL_SPEAKER`.
pub const OUTPUT_TERMINAL_SPEAKER: u16 = 0x0301;
/// `UAC_INPUT_TERMINAL_MICROPHONE`.
pub const INPUT_TERMINAL_MICROPHONE: u16 = 0x0201;

/// `UAC_CLOCK_SOURCE_TYPE_EXT`.
pub const CLOCK_SOURCE_TYPE_EXT: u8 = 0x0;
/// `UAC_CLOCK_SOURCE_TYPE_INT_FIXED`.
pub const CLOCK_SOURCE_TYPE_INT_FIXED: u8 = 0x1;
/// `UAC_CLOCK_SOURCE_TYPE_INT_VAR`.
pub const CLOCK_SOURCE_TYPE_INT_VAR: u8 = 0x2;
/// `UAC_CLOCK_SOURCE_TYPE_INT_PROG`.
pub const CLOCK_SOURCE_TYPE_INT_PROG: u8 = 0x3;

/// Clock source control selectors (`UAC2_CS_CONTROL_*`).
pub mod cs {
    /// `UAC2_CS_CONTROL_SAM_FREQ`.
    pub const SAM_FREQ: u8 = 0x01;
    /// `UAC2_CS_CONTROL_CLOCK_VALID`.
    pub const CLOCK_VALID: u8 = 0x02;
}
/// Clock selector control selector (`UAC2_CX_CLOCK_SELECTOR`).
pub const CX_CLOCK_SELECTOR: u8 = 0x01;

/// Source pins / interface numbers kept per descriptor.
pub const MAX_PINS: usize = 8;

/// `uac_v2v3_control_is_readable`: bit `2*(control-1)` of a UAC2
/// `bmControls` field. `control` 0 is never readable.
#[inline]
#[must_use]
pub const fn control_readable(bm_controls: u32, control: u8) -> bool {
    if control == 0 || control > 16 {
        return false;
    }
    (bm_controls >> ((control - 1) * 2)) & 1 != 0
}

/// `uac_v2v3_control_is_writeable`: bit `2*(control-1)+1`.
#[inline]
#[must_use]
pub const fn control_writeable(bm_controls: u32, control: u8) -> bool {
    if control == 0 || control > 16 {
        return false;
    }
    (bm_controls >> ((control - 1) * 2)) & 2 != 0
}

fn is_cs<B: ByteSource + ?Sized>(b: &B, subtype: u8, min: usize) -> bool {
    b.len() >= min
        && usize::from(b.u8_at(0)) >= min
        && b.u8_at(1) == DT_CS_INTERFACE
        && b.u8_at(2) == subtype
}

fn pins<B: ByteSource + ?Sized>(b: &B, at: usize, n: u8) -> [u8; MAX_PINS] {
    let mut p = [0u8; MAX_PINS];
    for (i, x) in p.iter_mut().enumerate().take(usize::from(n)) {
        if at + i < b.len() {
            *x = b.u8_at(at + i);
        }
    }
    p
}

/// UAC1 class-specific AC interface header (`struct
/// uac1_ac_header_descriptor`): the streaming interfaces of the function.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HeaderV1 {
    /// bcdADC.
    pub bcd_adc: u16,
    /// wTotalLength.
    pub total_length: u16,
    /// bInCollection.
    pub in_collection: u8,
    /// baInterfaceNr (the first [`MAX_PINS`]).
    pub interfaces: [u8; MAX_PINS],
}

impl HeaderV1 {
    /// bLength without the interface list (`sizeof(*h1)`).
    pub const SIZE: usize = 8;

    /// `validate_uac1_header`: bLength >= 8 + bInCollection.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if !is_cs(b, HEADER, Self::SIZE) {
            return None;
        }
        let n = b.u8_at(7);
        if usize::from(b.u8_at(0)) < Self::SIZE + usize::from(n)
            || b.len() < Self::SIZE + usize::from(n)
        {
            return None;
        }
        Some(Self {
            bcd_adc: b.u16_at(3),
            total_length: b.u16_at(5),
            in_collection: n,
            interfaces: pins(b, 8, n),
        })
    }

    /// The streaming interface numbers kept.
    #[must_use]
    pub fn interfaces(&self) -> &[u8] {
        &self.interfaces[..usize::from(self.in_collection).min(MAX_PINS)]
    }
}

/// UAC2 class-specific AC interface header (`struct
/// uac2_ac_header_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HeaderV2 {
    /// bcdADC (0x0200).
    pub bcd_adc: u16,
    /// bCategory (`UAC2_FUNCTION_*`).
    pub category: u8,
    /// wTotalLength.
    pub total_length: u16,
    /// bmControls.
    pub controls: u8,
}

impl HeaderV2 {
    /// bLength.
    pub const SIZE: usize = 9;

    /// Parse.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if !is_cs(b, HEADER, Self::SIZE) {
            return None;
        }
        Some(Self {
            bcd_adc: b.u16_at(3),
            category: b.u8_at(5),
            total_length: b.u16_at(6),
            controls: b.u8_at(8),
        })
    }

    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let a = self.bcd_adc.to_le_bytes();
        let t = self.total_length.to_le_bytes();
        [
            9,
            DT_CS_INTERFACE,
            HEADER,
            a[0],
            a[1],
            self.category,
            t[0],
            t[1],
            self.controls,
        ]
    }
}

/// An input terminal (`struct uac_input_terminal_descriptor`,
/// `struct uac2_input_terminal_descriptor`), both releases in one shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct InputTerminal {
    /// bTerminalID.
    pub terminal_id: u8,
    /// wTerminalType.
    pub terminal_type: u16,
    /// bAssocTerminal.
    pub assoc_terminal: u8,
    /// bCSourceID (UAC2; 0 for UAC1).
    pub clock_source: u8,
    /// bNrChannels.
    pub nr_channels: u8,
    /// wChannelConfig (UAC1) / bmChannelConfig (UAC2).
    pub channel_config: u32,
    /// iChannelNames.
    pub channel_names: u8,
    /// bmControls (UAC2; 0 for UAC1).
    pub controls: u16,
    /// iTerminal.
    pub terminal: u8,
}

impl InputTerminal {
    /// bLength of the UAC1 form (`UAC_DT_INPUT_TERMINAL_SIZE`).
    pub const SIZE_V1: usize = 12;
    /// bLength of the UAC2 form.
    pub const SIZE_V2: usize = 17;

    /// Parse the form of release `uac`.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B, uac: Uac) -> Option<Self> {
        match uac {
            Uac::V1 => is_cs(b, INPUT_TERMINAL, Self::SIZE_V1).then(|| Self {
                terminal_id: b.u8_at(3),
                terminal_type: b.u16_at(4),
                assoc_terminal: b.u8_at(6),
                clock_source: 0,
                nr_channels: b.u8_at(7),
                channel_config: u32::from(b.u16_at(8)),
                channel_names: b.u8_at(10),
                controls: 0,
                terminal: b.u8_at(11),
            }),
            Uac::V2 => is_cs(b, INPUT_TERMINAL, Self::SIZE_V2).then(|| Self {
                terminal_id: b.u8_at(3),
                terminal_type: b.u16_at(4),
                assoc_terminal: b.u8_at(6),
                clock_source: b.u8_at(7),
                nr_channels: b.u8_at(8),
                channel_config: b.u32_at(9),
                channel_names: b.u8_at(13),
                controls: b.u16_at(14),
                terminal: b.u8_at(16),
            }),
        }
    }
}

/// An output terminal (`struct uac1_output_terminal_descriptor`,
/// `struct uac2_output_terminal_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct OutputTerminal {
    /// bTerminalID.
    pub terminal_id: u8,
    /// wTerminalType.
    pub terminal_type: u16,
    /// bAssocTerminal.
    pub assoc_terminal: u8,
    /// bSourceID.
    pub source_id: u8,
    /// bCSourceID (UAC2; 0 for UAC1).
    pub clock_source: u8,
    /// bmControls (UAC2; 0 for UAC1).
    pub controls: u16,
    /// iTerminal.
    pub terminal: u8,
}

impl OutputTerminal {
    /// bLength of the UAC1 form (`UAC_DT_OUTPUT_TERMINAL_SIZE`).
    pub const SIZE_V1: usize = 9;
    /// bLength of the UAC2 form.
    pub const SIZE_V2: usize = 12;

    /// Parse the form of release `uac`.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B, uac: Uac) -> Option<Self> {
        match uac {
            Uac::V1 => is_cs(b, OUTPUT_TERMINAL, Self::SIZE_V1).then(|| Self {
                terminal_id: b.u8_at(3),
                terminal_type: b.u16_at(4),
                assoc_terminal: b.u8_at(6),
                source_id: b.u8_at(7),
                clock_source: 0,
                controls: 0,
                terminal: b.u8_at(8),
            }),
            Uac::V2 => is_cs(b, OUTPUT_TERMINAL, Self::SIZE_V2).then(|| Self {
                terminal_id: b.u8_at(3),
                terminal_type: b.u16_at(4),
                assoc_terminal: b.u8_at(6),
                source_id: b.u8_at(7),
                clock_source: b.u8_at(8),
                controls: b.u16_at(9),
                terminal: b.u8_at(11),
            }),
        }
    }
}

/// A feature unit header (`struct uac_feature_unit_descriptor`,
/// `struct uac2_feature_unit_descriptor`): which unit, fed by what, and
/// how many logical channels its control array covers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FeatureUnit {
    /// bUnitID.
    pub unit_id: u8,
    /// bSourceID.
    pub source_id: u8,
    /// bControlSize (UAC1; 4 for UAC2).
    pub control_size: u8,
    /// Logical channels (the master control is not counted).
    pub channels: u8,
    /// Master-channel controls (`bmaControls[0]`).
    pub master_controls: u32,
}

impl FeatureUnit {
    /// `validate_uac1_feature_unit` / `validate_uac2_feature_unit`.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B, uac: Uac) -> Option<Self> {
        match uac {
            Uac::V1 => {
                if !is_cs(b, FEATURE_UNIT, 7) {
                    return None;
                }
                let cs = b.u8_at(5);
                let len = usize::from(b.u8_at(0));
                if cs == 0 || len < 7 + usize::from(cs) {
                    return None;
                }
                let mut master = 0u32;
                for i in 0..usize::from(cs).min(4) {
                    master |= u32::from(b.u8_at(6 + i)) << (8 * i);
                }
                Some(Self {
                    unit_id: b.u8_at(3),
                    source_id: b.u8_at(4),
                    control_size: cs,
                    channels: ((len - 7) / usize::from(cs)).saturating_sub(1) as u8,
                    master_controls: master,
                })
            }
            Uac::V2 => {
                if !is_cs(b, FEATURE_UNIT, 10) {
                    return None;
                }
                let len = usize::from(b.u8_at(0));
                Some(Self {
                    unit_id: b.u8_at(3),
                    source_id: b.u8_at(4),
                    control_size: 4,
                    channels: ((len - 6) / 4).saturating_sub(1) as u8,
                    master_controls: b.u32_at(5),
                })
            }
        }
    }
}

/// A mixer or selector unit header (`struct uac_mixer_unit_descriptor`,
/// `struct uac_selector_unit_descriptor`): its id and input pins.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct UnitPins {
    /// bDescriptorSubtype (`MIXER_UNIT` or `SELECTOR_UNIT`).
    pub subtype: u8,
    /// bUnitID.
    pub unit_id: u8,
    /// bNrInPins.
    pub nr_in_pins: u8,
    /// baSourceID (the first [`MAX_PINS`]).
    pub sources: [u8; MAX_PINS],
}

impl UnitPins {
    /// `validate_mixer_unit` / `validate_selector_unit` (header part):
    /// bLength >= 5 + bNrInPins; a mixer needs at least one pin.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < 5 || b.u8_at(1) != DT_CS_INTERFACE {
            return None;
        }
        let subtype = b.u8_at(2);
        if subtype != MIXER_UNIT && subtype != SELECTOR_UNIT {
            return None;
        }
        let n = b.u8_at(4);
        let need = 5 + usize::from(n);
        if usize::from(b.u8_at(0)) < need || b.len() < need || (subtype == MIXER_UNIT && n == 0) {
            return None;
        }
        Some(Self {
            subtype,
            unit_id: b.u8_at(3),
            nr_in_pins: n,
            sources: pins(b, 5, n),
        })
    }
}

/// A UAC2 clock source (`struct uac_clock_source_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct ClockSource {
    /// bClockID.
    pub clock_id: u8,
    /// bmAttributes: type in bits 1:0 (`UAC_CLOCK_SOURCE_TYPE_*`), synced
    /// to SOF in bit 2.
    pub attributes: u8,
    /// bmControls: SAM_FREQ in bits 1:0, CLOCK_VALID in bits 3:2.
    pub controls: u8,
    /// bAssocTerminal.
    pub assoc_terminal: u8,
    /// iClockSource.
    pub name: u8,
}

impl ClockSource {
    /// bLength.
    pub const SIZE: usize = 8;

    /// Parse (`validate_clock_source`: bLength >= 8).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        is_cs(b, CLOCK_SOURCE, Self::SIZE).then(|| Self {
            clock_id: b.u8_at(3),
            attributes: b.u8_at(4),
            controls: b.u8_at(5),
            assoc_terminal: b.u8_at(6),
            name: b.u8_at(7),
        })
    }

    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        [
            8,
            DT_CS_INTERFACE,
            CLOCK_SOURCE,
            self.clock_id,
            self.attributes,
            self.controls,
            self.assoc_terminal,
            self.name,
        ]
    }

    /// Is the clock external (`UAC_CLOCK_SOURCE_TYPE_EXT`)?
    #[must_use]
    pub const fn is_external(&self) -> bool {
        self.attributes & 3 == CLOCK_SOURCE_TYPE_EXT
    }
}

/// A UAC2 clock selector (`struct uac_clock_selector_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct ClockSelector {
    /// bClockID.
    pub clock_id: u8,
    /// bNrInPins.
    pub nr_in_pins: u8,
    /// baCSourceID (the first [`MAX_PINS`]; pins are 1-based on the wire).
    pub sources: [u8; MAX_PINS],
    /// bmControls (follows the pin array).
    pub controls: u8,
    /// iClockSelector.
    pub name: u8,
}

impl ClockSelector {
    /// `validate_clock_selector`: bLength >= 5 + bNrInPins + 2.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if !is_cs(b, CLOCK_SELECTOR, 5) {
            return None;
        }
        let n = b.u8_at(4);
        let need = 5 + usize::from(n) + 2;
        if usize::from(b.u8_at(0)) < need || b.len() < need {
            return None;
        }
        Some(Self {
            clock_id: b.u8_at(3),
            nr_in_pins: n,
            sources: pins(b, 5, n),
            controls: b.u8_at(5 + usize::from(n)),
            name: b.u8_at(6 + usize::from(n)),
        })
    }

    /// The clock entity on 1-based pin `pin`, if the pin exists and was
    /// kept.
    #[must_use]
    pub fn source(&self, pin: u8) -> Option<u8> {
        if pin == 0 || pin > self.nr_in_pins || usize::from(pin) > MAX_PINS {
            return None;
        }
        Some(self.sources[usize::from(pin) - 1])
    }
}

/// A UAC2 clock multiplier (`struct uac_clock_multiplier_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct ClockMultiplier {
    /// bClockID.
    pub clock_id: u8,
    /// bCSourceID.
    pub source_id: u8,
    /// bmControls.
    pub controls: u8,
    /// iClockMultiplier.
    pub name: u8,
}

impl ClockMultiplier {
    /// bLength.
    pub const SIZE: usize = 7;

    /// Parse.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        is_cs(b, CLOCK_MULTIPLIER, Self::SIZE).then(|| Self {
            clock_id: b.u8_at(3),
            source_id: b.u8_at(4),
            controls: b.u8_at(5),
            name: b.u8_at(6),
        })
    }

    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        [
            7,
            DT_CS_INTERFACE,
            CLOCK_MULTIPLIER,
            self.clock_id,
            self.source_id,
            self.controls,
            self.name,
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn qemu_style_uac1_entities() {
        let hdr = [9u8, 0x24, 1, 0, 1, 0x2b, 0, 1, 1];
        let h = HeaderV1::parse(&hdr[..]).unwrap();
        assert_eq!(h.interfaces(), &[1]);
        assert_eq!(h.bcd_adc, 0x0100);
        // bInCollection larger than the descriptor: rejected.
        assert!(HeaderV1::parse(&[9u8, 0x24, 1, 0, 1, 0x2b, 0, 2, 1][..]).is_none());
        let it = [12u8, 0x24, 2, 1, 1, 1, 0, 2, 3, 0, 0, 0];
        let t = InputTerminal::parse(&it[..], Uac::V1).unwrap();
        assert_eq!(
            (
                t.terminal_id,
                t.terminal_type,
                t.nr_channels,
                t.channel_config
            ),
            (1, 0x0101, 2, 3)
        );
        let fu = [10u8, 0x24, 6, 2, 1, 1, 3, 0, 0, 0];
        let f = FeatureUnit::parse(&fu[..], Uac::V1).unwrap();
        assert_eq!(
            (f.unit_id, f.source_id, f.channels, f.master_controls),
            (2, 1, 2, 3)
        );
        let ot = [9u8, 0x24, 3, 3, 1, 3, 0, 2, 0];
        let o = OutputTerminal::parse(&ot[..], Uac::V1).unwrap();
        assert_eq!(
            (o.terminal_id, o.terminal_type, o.source_id),
            (3, 0x0301, 2)
        );
        assert!(control_readable(0b0100, cs::CLOCK_VALID));
        assert!(!control_writeable(0b0100, cs::CLOCK_VALID));
        assert!(control_writeable(0b0011, cs::SAM_FREQ));
        assert!(!control_readable(u32::MAX, 0));
    }

    #[test]
    fn clock_entities() {
        let sel = [9u8, 0x24, 0x0b, 9, 2, 10, 11, 3, 0];
        let s = ClockSelector::parse(&sel[..]).unwrap();
        assert_eq!((s.clock_id, s.nr_in_pins, s.controls), (9, 2, 3));
        assert_eq!(s.source(1), Some(10));
        assert_eq!(s.source(2), Some(11));
        assert_eq!(s.source(0), None);
        assert_eq!(s.source(3), None);
        // Too short for its pins plus bmControls/iClockSelector.
        assert!(ClockSelector::parse(&sel[..8]).is_none());
        let src = ClockSource {
            clock_id: 10,
            attributes: 3,
            controls: 7,
            assoc_terminal: 0,
            name: 0,
        };
        assert_eq!(ClockSource::parse(&src.to_bytes()), Some(src));
        assert!(!src.is_external());
    }

    proptest! {
        /// Every parser is total on arbitrary bytes, and what it accepts
        /// has the right type and subtype.
        #[test]
        fn parsers_total(bytes in proptest::collection::vec(any::<u8>(), 0..40)) {
            let b = &bytes[..];
            for uac in [Uac::V1, Uac::V2] {
                if let Some(t) = InputTerminal::parse(b, uac) { prop_assert_eq!(b[2], INPUT_TERMINAL); let _ = t; }
                if OutputTerminal::parse(b, uac).is_some() { prop_assert_eq!(b[2], OUTPUT_TERMINAL); }
                if let Some(f) = FeatureUnit::parse(b, uac) { prop_assert_eq!(b[2], FEATURE_UNIT); prop_assert!(f.control_size > 0); }
            }
            if let Some(h) = HeaderV1::parse(b) { prop_assert!(8 + usize::from(h.in_collection) <= b.len()); }
            let _ = HeaderV2::parse(b);
            if let Some(u) = UnitPins::parse(b) { prop_assert!(5 + usize::from(u.nr_in_pins) <= b.len()); }
            if let Some(s) = ClockSelector::parse(b) {
                prop_assert!(7 + usize::from(s.nr_in_pins) <= b.len());
                for p in 1..=s.nr_in_pins.min(MAX_PINS as u8) { prop_assert_eq!(s.source(p), Some(b[4 + usize::from(p)])); }
            }
            let _ = ClockSource::parse(b);
            let _ = ClockMultiplier::parse(b);
        }

        /// Fixed-size entities round-trip through their bytes.
        #[test]
        fn fixed_roundtrip(id: u8, a: u8, c: u8, t: u8, n: u8, cat: u8, adc: u16, tot: u16) {
            let s = ClockSource { clock_id: id, attributes: a, controls: c, assoc_terminal: t, name: n };
            prop_assert_eq!(ClockSource::parse(&s.to_bytes()), Some(s));
            let m = ClockMultiplier { clock_id: id, source_id: a, controls: c, name: n };
            prop_assert_eq!(ClockMultiplier::parse(&m.to_bytes()), Some(m));
            let h = HeaderV2 { bcd_adc: adc, category: cat, total_length: tot, controls: c };
            prop_assert_eq!(HeaderV2::parse(&h.to_bytes()), Some(h));
        }
    }
}
