//! Identity and recommended settings.
use crate::regs::{self, Field, Map};

/// The programming models this crate drives.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Variant {
    /// TFA9864, TFA9865 and TFA9866. Trimmed at the factory, with no
    /// calibration memory.
    Tfa986x,
    /// TFA9873.
    Tfa9873,
    /// TFA9874.
    Tfa9874,
}
impl Variant {
    /// From the low byte of [`regs::REVISION`].
    /// linux: tfa_set_query_info.
    pub const fn new(revision: u16) -> Option<Self> {
        match revision & 0xff {
            0x66 => Some(Self::Tfa986x),
            0x73 => Some(Self::Tfa9873),
            0x74 => Some(Self::Tfa9874),
            _ => None,
        }
    }
    /// Field places.
    pub const fn map(self) -> &'static Map {
        match self {
            Self::Tfa986x => &regs::TFA986X,
            Self::Tfa9873 => &regs::TFA9873,
            Self::Tfa9874 => &regs::TFA9874,
        }
    }
    /// The lock registers stay revealed after key 2 changes.
    /// linux: tfa_device.advance_keys_handling.
    pub(crate) const fn stays_revealed(self) -> bool {
        !matches!(self, Self::Tfa9874)
    }
}

/// What `probe` found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Programming model.
    pub variant: Variant,
    /// Silicon revision with the version in the high byte.
    /// linux: tfa_dev_probe.
    pub revision: u16,
}
impl Detected {
    /// Combine [`regs::REVISION`] and, for identities that start with
    /// 0x98, [`regs::VERSION`].
    pub const fn decode(revision: u16, version: u16) -> Option<Self> {
        let Some(variant) = Variant::new(revision) else {
            return None;
        };
        let revision = if revision >> 8 == 0x98 {
            let v = version >> 8;
            let major = (v & 0xf0) + ((v & 0x0c) >> 2) + 0x0a;
            (major << 8) | (revision & 0xff)
        } else {
            revision
        };
        Some(Self { variant, revision })
    }
}

/// Trim bits that name the TFA986x product.
/// linux: tfa986x_specific.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Trim {
    /// The product fields are valid (0xf3b1).
    pub trimmed: bool,
    /// N rather than MN silicon (0xf090).
    pub narrow: bool,
    /// The boost voltage is locked, a TFA9864 (0xf4f0).
    pub locked: bool,
    /// Product type, bits 9:8 of register 6.
    pub kind: u8,
}
/// [`Trim::trimmed`].
pub const TRIMMED: Field = Field(0xf3b1);
/// [`Trim::narrow`].
pub const NARROW: Field = Field(0xf090);
/// [`Trim::locked`].
pub const LOCKED: Field = Field(0xf4f0);
/// Product number of a TFA986x: the revision with 0x64 or 0x65 in the low
/// byte, the silicon in bit 16 and the type from bit 20.
pub const fn product(revision: u16, trim: Trim) -> u32 {
    let mut id = revision as u32;
    if trim.trimmed {
        id -= 1;
        id |= if !trim.narrow {
            1 << 16
        } else if trim.locked {
            0
        } else {
            1 << 20
        };
        if trim.locked {
            id -= 1;
        }
    }
    id + ((trim.kind as u32 & 3) << 20)
}

/// One recommended register value.
pub type Setting = (u8, u16);
/// linux: tfa986x_specific, versions 2 and 3 for the A3 silicon.
const A3: &[Setting] = &[
    (0x00, 0xf241),
    (0x02, 0x0628),
    (0x50, 0xc000),
    (0x5a, 0x5f4c),
    (0x5b, 0x74e2),
    (0x5c, 0x302b),
    (0x5f, 0x00a0),
    (0x62, 0x05c4),
    (0x63, 0x80d4),
    (0x67, 0x0066),
    (0x68, 0x0820),
    (0x74, 0x60f0),
    (0x75, 0x0e00),
    (0x76, 0xbf00),
    (0x78, 0x0001),
    (0x7c, 0x10f2),
    (0xcf, 0x2cd7),
    (0xd7, 0x1000),
    (0xdd, 0x0036),
];
/// linux: tfa986x_specific, version 2 for the B0 silicon.
const B0: &[Setting] = &[
    (0x00, 0xf241),
    (0x02, 0x0c28),
    (0x08, 0x009a),
    (0x50, 0xc000),
    (0x54, 0x10e0),
    (0x5a, 0x5f5e),
    (0x5b, 0x74e2),
    (0x5c, 0xb02b),
    (0x5f, 0x00a0),
    (0x62, 0x06c4),
    (0x63, 0x80d4),
    (0x65, 0x0c58),
    (0x67, 0x006e),
    (0x68, 0x0820),
    (0x69, 0x0119),
    (0x74, 0x6028),
    (0x75, 0x1daa),
    (0x76, 0xbe00),
    (0x78, 0x0001),
    (0x7c, 0x10f2),
    (0xdd, 0x01b6),
];
/// The boost register that only the TFA9864 changes.
const BOOST: u8 = 0x76;
/// linux: tfa9873_specific, version 28.
const A73: &[Setting] = &[
    (0x02, 0x0628),
    (0x4c, 0x00e9),
    (0x52, 0x17d0),
    (0x56, 0x0011),
    (0x58, 0x0200),
    (0x59, 0x0001),
    (0x5f, 0x0180),
    (0x61, 0x0183),
    (0x63, 0x055a),
    (0x65, 0x0542),
    (0x6f, 0x00a3),
    (0x70, 0xa3fb),
    (0x71, 0x007e),
    (0x83, 0x009a),
    (0x84, 0x0211),
    (0x85, 0x0382),
    (0x8c, 0x0210),
    (0xd5, 0x0000),
];
/// linux: tfa9873_specific, version 16.
const B73: &[Setting] = &[
    (0x02, 0x0628),
    (0x61, 0x0183),
    (0x63, 0x005a),
    (0x6f, 0x0082),
    (0x70, 0xa3eb),
    (0x73, 0x0187),
    (0x83, 0x071c),
    (0x85, 0x0380),
    (0xd5, 0x004d),
];
/// linux: tfa9874_specific, version 25.
const A74: &[Setting] = &[
    (0x02, 0x22a8),
    (0x51, 0x0020),
    (0x52, 0x57dc),
    (0x58, 0x16a4),
    (0x61, 0x0110),
    (0x66, 0x0701),
    (0x6f, 0x00a3),
    (0x70, 0x07f8),
    (0x73, 0x0007),
    (0x74, 0x5068),
    (0x75, 0x0d28),
    (0x83, 0x0594),
    (0x84, 0x0001),
    (0x85, 0x0001),
    (0x88, 0x0000),
    (0xc4, 0x2001),
];
/// linux: tfa9874_specific, version 1.6.
const B74: &[Setting] = &[
    (0x02, 0x22a8),
    (0x51, 0x0020),
    (0x52, 0x57dc),
    (0x58, 0x16a4),
    (0x61, 0x0110),
    (0x66, 0x0701),
    (0x6f, 0x00a3),
    (0x70, 0x07f8),
    (0x73, 0x0047),
    (0x74, 0x5068),
    (0x75, 0x0d28),
    (0x83, 0x0595),
    (0x84, 0x0001),
    (0x85, 0x0001),
    (0x88, 0x0000),
    (0xc4, 0x2001),
];
/// linux: tfa9874_specific, revision C.
const C74: &[Setting] = &[
    (0x02, 0x22c8),
    (0x52, 0x57dc),
    (0x53, 0x003e),
    (0x56, 0x0400),
    (0x61, 0x0110),
    (0x6f, 0x00a5),
    (0x70, 0x07f8),
    (0x73, 0x0047),
    (0x74, 0x5098),
    (0x75, 0x8d28),
    (0x80, 0x0000),
    (0x83, 0x0799),
    (0x84, 0x0081),
];
/// Recommended settings, in write order. `id` is a [`product`] for the
/// TFA986x and [`Detected::revision`] otherwise. Empty when Linux has
/// none for the silicon and runs on the reset values.
pub fn settings(id: u32) -> impl Iterator<Item = Setting> {
    let (table, boost) = match id {
        0x3a64 | 0x1_3a64 => (A3, true),
        0x10_3a65 | 0x1_3a65 => (A3, false),
        0x10_0b64 | 0x11_0b64 => (B0, true),
        0x20_0b65 | 0x11_0b65 => (B0, false),
        0x0a73 => (A73, true),
        0x0b73 => (B73, true),
        0x0a74 => (A74, true),
        0x0b74 => (B74, true),
        0x0c74 => (C74, true),
        _ => (&[][..], true),
    };
    table
        .iter()
        .copied()
        .filter(move |&(address, _)| boost || address != BOOST)
}
