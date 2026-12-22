//! The two kinds of request bit in the firmware interface.
//!
//! Host and firmware each own one word, REQ and ACK. A **toggle** asks by
//! making its REQ bit differ from ACK, and is answered when they agree again.
//! A **level** field is written with a value, and is answered when ACK shows
//! that value. Setting a toggle to 1 twice asks once, and toggling a level
//! asks for something nobody chose, so each kind has its own type and only
//! the operations that make sense for it.
//!
//! linux: `panthor_fw_toggle_reqs()`, `panthor_fw_update_reqs()`

use hw::bits::Field;

/// Bits that ask by differing from ACK.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Toggle(pub(crate) u32);

/// A field that asks by its value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Level {
    pub(crate) mask: u32,
    pub(crate) shift: u8,
}

impl Toggle {
    /// The bits of a field.
    #[must_use]
    pub const fn of(field: Field<u32>) -> Self {
        Self(hw::bits::mask_u64(field.shift, field.width) as u32)
    }
    /// The bits.
    #[must_use]
    pub const fn mask(self) -> u32 {
        self.0
    }
    /// These and `other`, asked together.
    #[must_use]
    pub const fn and(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }
    /// REQ with every bit asked.
    #[inline]
    #[must_use]
    pub const fn ask(self, req: u32, ack: u32) -> u32 {
        (req & !self.0) | (!ack & self.0)
    }
    /// The bits still waiting for an answer. For bits the firmware raises,
    /// the ones not yet acknowledged.
    #[inline]
    #[must_use]
    pub const fn pending(self, req: u32, ack: u32) -> u32 {
        (req ^ ack) & self.0
    }
    /// REQ with every firmware event in `ack` acknowledged. Pass the ACK
    /// that was acted on: an event raised since stays pending.
    #[inline]
    #[must_use]
    pub const fn acknowledge(self, req: u32, ack: u32) -> u32 {
        (req & !self.0) | (ack & self.0)
    }
}

impl Level {
    /// A field.
    #[must_use]
    pub const fn of(field: Field<u32>) -> Self {
        Self {
            mask: hw::bits::mask_u64(field.shift, field.width) as u32,
            shift: field.shift as u8,
        }
    }
    /// The field's bits.
    #[must_use]
    pub const fn mask(self) -> u32 {
        self.mask
    }
    /// `word` with the field set to `value`.
    #[inline]
    #[must_use]
    pub const fn set(self, word: u32, value: u32) -> u32 {
        (word & !self.mask) | ((value << self.shift) & self.mask)
    }
    /// The field's value in `word`.
    #[inline]
    #[must_use]
    pub const fn get(self, word: u32) -> u32 {
        (word & self.mask) >> self.shift
    }
    /// Does ACK show what REQ asks?
    #[inline]
    #[must_use]
    pub const fn reached(self, req: u32, ack: u32) -> bool {
        (req ^ ack) & self.mask == 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn asking_always_changes_what_the_firmware_sees(req: u32, ack: u32, m: u32) {
            let t = Toggle(m);
            let asked = t.ask(req, ack);
            prop_assert_eq!(t.pending(asked, ack), m);
            prop_assert_eq!(asked & !m, req & !m);
            // Asking again before the answer is the same request.
            prop_assert_eq!(t.ask(asked, ack), asked);
            // Answered, it can be asked again and is new again.
            prop_assert_eq!(t.pending(asked, ack ^ m), 0);
            prop_assert_eq!(t.pending(t.ask(asked, ack ^ m), ack ^ m), m);
        }

        #[test]
        fn an_event_raised_after_the_read_survives(req: u32, seen: u32, later: u32, m: u32) {
            let t = Toggle(m);
            let req = t.acknowledge(req, seen);
            prop_assert_eq!(t.pending(req, later), (seen ^ later) & m);
        }

        #[test]
        fn levels_keep_to_their_field(word: u32, ack: u32, v in 0u32..8, shift in 0u8..29) {
            let l = Level { mask: 7 << shift, shift };
            let w = l.set(word, v);
            prop_assert_eq!(l.get(w), v);
            prop_assert_eq!(w & !l.mask, word & !l.mask);
            prop_assert_eq!(l.reached(w, ack), l.get(ack) == v);
        }
    }
}
