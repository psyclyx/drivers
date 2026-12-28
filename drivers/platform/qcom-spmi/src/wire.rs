//! Command fields and the channel layout of each arbiter version.
use spmi::Peripheral;

/// Maximum number of APIDs on v5.
pub const CHANNELS: usize = 512;
/// Parsed entry, including hardware interrupt and write ownership.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    /// Peripheral page.
    pub page: Peripheral,
    /// Execution environment.
    pub owner: u8,
    /// This channel owns the interrupt.
    pub irq: bool,
}
impl Entry {
    /// APID_MAP and OWNERSHIP_TABLE. A zero map word is unused.
    pub const fn decode(map: u32, owner: u32) -> Option<Self> {
        if map == 0 {
            return None;
        }
        match Peripheral::from_id(((map >> 8) & 4095) as u16) {
            Some(page) => Some(Self {
                page,
                owner: (owner & 7) as u8,
                irq: map & (1 << 24) != 0,
            }),
            None => None,
        }
    }
}
/// Arbiter generation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Version {
    /// One bus, 512 channels.
    V5,
    /// Two buses share 1024 channels.
    V7,
    /// Up to four buses share 8192 channels.
    V8,
}
/// Per-version register geometry. linux: struct pmic_arb_ver_ops.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Generation.
    pub version: Version,
    /// Observer bank stride per execution environment.
    pub observer_ee: usize,
    /// Observer channel stride.
    pub observer: usize,
    /// Read/write channel stride, with the PIC registers at 0x100.
    pub channel: usize,
    /// Interrupt summary stride per execution environment.
    pub summary_ee: usize,
    /// Channels over all buses.
    pub apids: u16,
    /// Buses.
    pub buses: u8,
}
impl Layout {
    /// linux: pmic_arb_v5.
    pub const V5: Self = Self {
        version: Version::V5,
        observer_ee: 0x1_0000,
        observer: 0x80,
        channel: 0x1_0000,
        summary_ee: 0x1_0000,
        apids: 512,
        buses: 1,
    };
    /// linux: pmic_arb_v7.
    pub const V7: Self = Self {
        version: Version::V7,
        observer_ee: 0x8000,
        observer: 0x20,
        channel: 0x1000,
        summary_ee: 0x1000,
        apids: 1024,
        buses: 2,
    };
    /// linux: pmic_arb_v8.
    pub const V8: Self = Self {
        version: Version::V8,
        observer_ee: 0x4_0000,
        observer: 0x20,
        channel: 0x200,
        summary_ee: 0x1000,
        apids: 8192,
        buses: 4,
    };
    /// Row for a version register, `None` before v5.
    /// linux: spmi_pmic_arb_probe.
    pub const fn of(version: u32) -> Option<Self> {
        match version {
            0..0x5000_0000 => None,
            0x5000_0000..0x7000_0000 => Some(Self::V5),
            0x7000_0000..0x8000_0000 => Some(Self::V7),
            _ => Some(Self::V8),
        }
    }
    /// APID to channel offset. The observer bank is also indexed by EE.
    #[inline]
    pub const fn offset(&self, apid: u16, ee: u8, read: bool) -> usize {
        let apid = (apid & (self.apids - 1)) as usize;
        if read {
            ((ee & 7) as usize) * self.observer_ee + apid * self.observer
        } else {
            apid * self.channel
        }
    }
    /// Channel count of one bus from its features word.
    pub const fn count(&self, features: u32) -> u16 {
        (match self.version {
            Version::V5 | Version::V7 => features & 0x7ff,
            Version::V8 => features & 0x1fff,
        }) as u16
    }
    /// Decode a channel map word with its owner word. A zero map word is
    /// unused. The v8 map carries five SID bits: a page above SID 15 has
    /// no [`Peripheral`] and reads as unused too.
    pub const fn entry(&self, map: u32, owner: u32) -> Option<Entry> {
        match self.version {
            Version::V5 | Version::V7 => Entry::decode(map, owner),
            Version::V8 => {
                if map == 0 {
                    return None;
                }
                match Peripheral::from_id((map & 0x1fff) as u16) {
                    Some(page) => Some(Entry {
                        page,
                        owner: (owner & 7) as u8,
                        irq: map & (1 << 31) != 0,
                    }),
                    None => None,
                }
            }
        }
    }
}
/// APID to channel offset on v5. The observer bank is also indexed by EE.
pub const fn offset(apid: u16, ee: u8, read: bool) -> usize {
    Layout::V5.offset(apid, ee, read)
}
/// Encode an extended-long read or write. Caller validates the span.
pub const fn command(read: bool, reg: u8, len: usize) -> u32 {
    ((read as u32) << 27) | ((reg as u32) << 4) | ((len.wrapping_sub(1) as u32) & 7)
}
pub use spmi::irq::sense;

/// Owner status word index and APID select bit in one execution environment.
#[inline]
#[must_use]
pub const fn summary(apid: u16) -> (usize, u32) {
    ((apid >> 5) as usize, 1 << (apid & 31))
}
/// Summary word of a channel on a bus whose channels start at `base`. The
/// groups follow the global numbering, so a bus that starts inside a group
/// shares its first word's bit positions. linux: pmic_arb_chained_irq.
#[inline]
#[must_use]
pub const fn bus_summary(apid: u16, base: u16) -> (usize, u32) {
    let (word, bit) = summary(apid);
    (word.saturating_sub((base >> 5) as usize), bit)
}
/// Consume the next pending line in the order used by periph_interrupt.
#[inline]
pub(crate) const fn pop(mask: u8) -> Option<(u8, u8)> {
    if mask == 0 {
        None
    } else {
        Some((mask.trailing_zeros() as u8, mask & (mask - 1)))
    }
}
