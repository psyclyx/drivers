//! Telephone numbers, and names in their place.
use crate::text::Septets;
use core::fmt::{self, Write};

/// Who sends or gets a message. It names somebody, so its `Debug` does not.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Address<'a> {
    digits: u8,
    kind: u8,
    bytes: &'a [u8],
}
impl<'a> Address<'a> {
    pub(crate) const fn new(digits: u8, kind: u8, bytes: &'a [u8]) -> Self {
        Self {
            digits,
            kind,
            bytes,
        }
    }
    /// Whether it is a name that the sender has chosen, not a number.
    pub const fn is_name(&self) -> bool {
        self.kind >> 4 & 7 == 5
    }
}
impl fmt::Debug for Address<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Address({} digits)", self.digits)
    }
}
impl fmt::Display for Address<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.is_name() {
            // The length counts halves of bytes, a letter has seven bits.
            let letters = usize::from(self.digits) * 4 / 7;
            return Septets::new(self.bytes, 0, letters).try_for_each(|c| f.write_char(c));
        }
        if self.kind >> 4 & 7 == 1 {
            f.write_char('+')?;
        }
        let halves = self.bytes.iter().flat_map(|b| [b & 15, b >> 4]);
        for half in halves.take(self.digits.into()) {
            f.write_char(char::from(b"0123456789*#abc?"[usize::from(half)]))?;
        }
        Ok(())
    }
}
