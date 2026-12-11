//! The interrupt command register: what an IPI is, as the two register
//! formats spell it.
//!
//! xAPIC: `APIC_ICR2` bits 31:24 hold an 8-bit destination and the write
//! to `APIC_ICR` sends (`__default_send_IPI_dest_field`; a shorthand skips
//! `ICR2`, `__default_send_IPI_shortcut`). x2APIC: one 64-bit MSR write
//! with a 32-bit destination in bits 63:32 (`native_x2apic_icr_write`).
//! The low word is the same in both, built by Linux's `__prepare_ICR`.

use crate::regs::{DEST_SHORTHAND_ALLBUT, DEST_SHORTHAND_ALLINC, DEST_SHORTHAND_SELF, Icr};
use crate::wire::vector::NMI_VECTOR;
use crate::wire::{DeliveryMode, Trigger};

/// Where an IPI goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Dest {
    /// One APIC by its ID (`APIC_DEST_PHYSICAL`).
    Physical(u32),
    /// The APICs whose logical ID matches (`APIC_DEST_LOGICAL`): a flat
    /// bitmap in xAPIC mode, cluster `<< 16 | bitmap` in x2APIC mode.
    Logical(u32),
    /// `APIC_DEST_SELF`.
    SelfOnly,
    /// `APIC_DEST_ALLINC`.
    All,
    /// `APIC_DEST_ALLBUT`.
    AllButSelf,
}

impl Dest {
    /// The shorthand field (0 for an addressed destination).
    #[must_use]
    #[inline]
    pub const fn shorthand(self) -> u32 {
        match self {
            Self::Physical(_) | Self::Logical(_) => 0,
            Self::SelfOnly => DEST_SHORTHAND_SELF,
            Self::All => DEST_SHORTHAND_ALLINC,
            Self::AllButSelf => DEST_SHORTHAND_ALLBUT,
        }
    }
    /// The destination field value (0 for a shorthand).
    #[must_use]
    #[inline]
    pub const fn id(self) -> u32 {
        match self {
            Self::Physical(id) | Self::Logical(id) => id,
            _ => 0,
        }
    }
}

/// One interrupt command.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Ipi {
    /// Vector (fixed, lowest priority), start page (STARTUP), ignored
    /// otherwise.
    pub vector: u8,
    /// Delivery mode.
    pub mode: DeliveryMode,
    /// Destination.
    pub dest: Dest,
    /// Trigger mode (`APIC_INT_LEVELTRIG`); only INIT uses level.
    pub trigger: Trigger,
    /// `APIC_INT_ASSERT`: set for an INIT assert, clear for the de-assert.
    pub assert: bool,
}

/// `__prepare_ICR(shortcut, vector, dest)`: the ICR low word Linux sends
/// for an ordinary IPI. `NMI_VECTOR` becomes an NMI; anything else is a
/// fixed interrupt to that vector. `shortcut` and `dest` are already
/// shifted (`APIC_DEST_*`).
#[must_use]
#[inline(always)]
pub const fn prepare_icr(shortcut: u32, vector: u8, dest: u32) -> u32 {
    let icr = shortcut | dest;
    if vector == NMI_VECTOR {
        icr | 0x400 // APIC_DM_NMI
    } else {
        icr | vector as u32 // APIC_DM_FIXED | vector
    }
}

impl Ipi {
    /// What Linux sends for `vector` to `dest` (`__prepare_ICR`): fixed,
    /// edge, or an NMI for `NMI_VECTOR`.
    #[must_use]
    #[inline]
    pub const fn to(dest: Dest, vector: u8) -> Self {
        if vector == NMI_VECTOR {
            Self::nmi(dest)
        } else {
            Self {
                vector,
                mode: DeliveryMode::Fixed,
                dest,
                trigger: Trigger::Edge,
                assert: false,
            }
        }
    }
    /// An NMI.
    #[must_use]
    #[inline]
    pub const fn nmi(dest: Dest) -> Self {
        Self {
            vector: 0,
            mode: DeliveryMode::Nmi,
            dest,
            trigger: Trigger::Edge,
            assert: false,
        }
    }
    /// `send_init_sequence`'s assert: `APIC_INT_LEVELTRIG | APIC_INT_ASSERT | APIC_DM_INIT`.
    #[must_use]
    #[inline]
    pub const fn init_assert(apicid: u32) -> Self {
        Self {
            vector: 0,
            mode: DeliveryMode::Init,
            dest: Dest::Physical(apicid),
            trigger: Trigger::Level,
            assert: true,
        }
    }
    /// `send_init_sequence`'s de-assert: `APIC_INT_LEVELTRIG | APIC_DM_INIT`.
    #[must_use]
    #[inline]
    pub const fn init_deassert(apicid: u32) -> Self {
        Self {
            assert: false,
            ..Self::init_assert(apicid)
        }
    }
    /// `APIC_DM_STARTUP | (start_eip >> 12)`: start at physical page `page`
    /// (`start_eip >> 12`, below 1 MiB).
    #[must_use]
    #[inline]
    pub const fn startup(apicid: u32, page: u8) -> Self {
        Self {
            vector: page,
            mode: DeliveryMode::StartUp,
            dest: Dest::Physical(apicid),
            trigger: Trigger::Edge,
            assert: false,
        }
    }

    /// The ICR low word.
    #[must_use]
    #[inline]
    pub const fn low(self) -> Icr {
        let mut v = self.mode.bits() << 8;
        if self.mode.uses_vector() {
            v |= self.vector as u32;
        }
        if matches!(self.dest, Dest::Logical(_)) {
            v |= 1 << 11;
        }
        if self.assert {
            v |= 1 << 14;
        }
        if matches!(self.trigger, Trigger::Level) {
            v |= 1 << 15;
        }
        Icr(v | self.dest.shorthand() << 18)
    }

    /// The xAPIC pair `(APIC_ICR, APIC_ICR2)`; `None` when the destination
    /// does not fit in eight bits (`SET_XAPIC_DEST_FIELD`).
    #[must_use]
    #[inline]
    pub const fn xapic(self) -> Option<(u32, u32)> {
        let id = self.dest.id();
        if id > 0xff {
            return None;
        }
        Some((self.low().0, id << 24))
    }

    /// The 64-bit x2APIC `ICR` MSR value (`native_x2apic_icr_write`).
    #[must_use]
    #[inline]
    pub const fn x2apic(self) -> u64 {
        (self.dest.id() as u64) << 32 | self.low().0 as u64
    }

    /// Decode an ICR low word and destination (the APIC ID or logical ID;
    /// ignored for shorthands). Status bits are ignored.
    #[must_use]
    pub const fn decode(low: Icr, dest: u32) -> Self {
        let mode = DeliveryMode::from_bits(low.get(Icr::DELIVERY_MODE));
        let dest = match low.get(Icr::SHORTHAND) {
            DEST_SHORTHAND_SELF => Dest::SelfOnly,
            DEST_SHORTHAND_ALLINC => Dest::All,
            DEST_SHORTHAND_ALLBUT => Dest::AllButSelf,
            _ if low.is_set(Icr::DEST_LOGICAL) => Dest::Logical(dest),
            _ => Dest::Physical(dest),
        };
        Self {
            vector: if mode.uses_vector() {
                low.get(Icr::VECTOR) as u8
            } else {
                0
            },
            mode,
            dest,
            trigger: if low.is_set(Icr::LEVEL_TRIG) {
                Trigger::Level
            } else {
                Trigger::Edge
            },
            assert: low.is_set(Icr::ASSERT),
        }
    }

    /// Decode the x2APIC 64-bit form.
    #[must_use]
    #[inline]
    pub const fn decode_x2apic(v: u64) -> Self {
        Self::decode(Icr(v as u32), (v >> 32) as u32)
    }

    /// Decode the xAPIC pair.
    #[must_use]
    #[inline]
    pub const fn decode_xapic(icr: u32, icr2: u32) -> Self {
        Self::decode(Icr(icr), icr2 >> 24)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_icr_words() {
        // __default_send_IPI_shortcut(APIC_DEST_ALLBUT, CALL_FUNCTION_VECTOR)
        assert_eq!(
            Ipi::to(Dest::AllButSelf, 0xfc).low().0,
            prepare_icr(0xc0000, 0xfc, 0)
        );
        assert_eq!(Ipi::to(Dest::SelfOnly, 0x40).low().0, 0x40040);
        // NMI_VECTOR → APIC_DM_NMI.
        assert_eq!(
            Ipi::to(Dest::Physical(3), 2).xapic(),
            Some((0x400, 3 << 24))
        );
        assert_eq!(prepare_icr(0, 2, 0), 0x400);
        // send_init_sequence.
        assert_eq!(Ipi::init_assert(1).low().0, 0x8000 | 0x4000 | 0x500);
        assert_eq!(Ipi::init_deassert(1).low().0, 0x8000 | 0x500);
        // APIC_DM_STARTUP | (0x8000 >> 12)
        assert_eq!(Ipi::startup(1, 8).low().0, 0x608);
        assert_eq!(
            Ipi::to(Dest::Logical(0x2_0004), 0x31).x2apic(),
            0x0002_0004_0000_0831
        );
        assert_eq!(Ipi::to(Dest::Physical(0x100), 0x31).xapic(), None);
    }

    fn arb_ipi() -> impl Strategy<Value = Ipi> {
        (
            any::<u8>(),
            0u32..8,
            0u32..5,
            any::<u32>(),
            any::<bool>(),
            any::<bool>(),
        )
            .prop_map(|(vector, mode, d, id, level, assert)| {
                let mode = DeliveryMode::from_bits(mode);
                Ipi {
                    vector: if mode.uses_vector() { vector } else { 0 },
                    mode,
                    dest: match d {
                        0 => Dest::Physical(id),
                        1 => Dest::Logical(id),
                        2 => Dest::SelfOnly,
                        3 => Dest::All,
                        _ => Dest::AllButSelf,
                    },
                    trigger: if level { Trigger::Level } else { Trigger::Edge },
                    assert,
                }
            })
    }

    proptest! {
        #[test]
        fn encodings_roundtrip(ipi in arb_ipi()) {
            prop_assert_eq!(Ipi::decode_x2apic(ipi.x2apic()), ipi);
            match ipi.xapic() {
                Some((lo, hi)) => {
                    prop_assert!(ipi.dest.id() <= 0xff);
                    prop_assert_eq!(Ipi::decode_xapic(lo, hi), ipi);
                    prop_assert_eq!(hi & 0x00ff_ffff, 0);
                }
                None => prop_assert!(ipi.dest.id() > 0xff),
            }
            // Never a status bit.
            prop_assert_eq!(ipi.low().0 & !0x000c_cfff, 0);
            prop_assert!(!ipi.low().is_set(Icr::BUSY));
        }

        #[test]
        fn prepare_icr_is_ipi_to(v: u8, s in 0u32..4) {
            let dest = match s { 0 => Dest::Physical(0), 1 => Dest::SelfOnly, 2 => Dest::All, _ => Dest::AllButSelf };
            prop_assert_eq!(Ipi::to(dest, v).low().0, prepare_icr(dest.shorthand() << 18, v, 0));
        }
    }
}
