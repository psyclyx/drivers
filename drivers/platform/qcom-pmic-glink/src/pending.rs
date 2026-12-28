//! Replies that the firmware still owes.
//!
//! PMIC GLINK messages carry no transaction number, and neither vendor
//! driver can tell a late reply from the awaited one. After a timeout or a
//! dropped future the reply can still arrive. Until it does, the same
//! request must not be sent again, because the old value would pass for
//! the new one. Nothing documents that the firmware answers in order, so
//! a later reply to another request does not settle the debt.

/// What identifies a reply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Expect {
    pub(crate) owner: u32,
    pub(crate) opcode: u32,
    /// First payload word, for services that echo a key.
    pub(crate) key: Option<u32>,
}
impl Expect {
    pub(crate) fn matches(&self, owner: u32, opcode: u32, first: Option<u32>) -> bool {
        (self.owner, self.opcode) == (owner, opcode) && self.key.is_none_or(|k| first == Some(k))
    }
}
/// Outstanding replies of one channel generation.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pending<const N: usize> {
    slots: [Option<(Expect, u8)>; N],
    /// More than the table holds. Every request counts as owed.
    full: bool,
}
impl<const N: usize> Pending<N> {
    pub(crate) const fn new() -> Self {
        Self {
            slots: [None; N],
            full: false,
        }
    }
    /// A sent request ended without its reply.
    pub(crate) fn note(&mut self, e: Expect) {
        for slot in &mut self.slots {
            match slot {
                Some((old, n)) if *old == e => {
                    match n.checked_add(1) {
                        Some(more) => *n = more,
                        None => self.full = true,
                    }
                    return;
                }
                _ => (),
            }
        }
        match self.slots.iter_mut().find(|s| s.is_none()) {
            Some(slot) => *slot = Some((e, 1)),
            None => self.full = true,
        }
    }
    /// A reply to the same request could still be an old one.
    pub(crate) fn owes(&self, e: Expect) -> bool {
        self.full || self.slots.iter().flatten().any(|(old, _)| *old == e)
    }
    /// Consume one owed reply. False if none was owed.
    pub(crate) fn settle(&mut self, owner: u32, opcode: u32, first: Option<u32>) -> bool {
        for slot in &mut self.slots {
            if let Some((e, n)) = slot
                && e.matches(owner, opcode, first)
            {
                *n -= 1;
                if *n == 0 {
                    *slot = None;
                }
                return true;
            }
        }
        false
    }
}
