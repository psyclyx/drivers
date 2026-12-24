//! Messages from us.
use crate::{
    Error, Result,
    text::{Alphabet, ESCAPE, septet},
};

/// How much a text needs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Size {
    /// The smallest one that has all of its letters.
    pub alphabet: Alphabet,
    /// How many units of that.
    pub units: usize,
    /// How many of those one message holds.
    pub most: usize,
}
impl Size {
    /// Whether one message holds it.
    pub const fn fits(&self) -> bool {
        self.units <= self.most
    }
}
/// What a text needs as a message.
pub fn size(text: &str) -> Size {
    let seven = text.chars().try_fold(0usize, |n, c| {
        let (escaped, _) = septet(c)?;
        Some(n + 1 + usize::from(escaped))
    });
    match seven {
        Some(units) => Size {
            alphabet: Alphabet::Seven,
            units,
            most: 160,
        },
        None => Size {
            alphabet: Alphabet::Wide,
            units: text.encode_utf16().count(),
            most: 70,
        },
    }
}

struct Writer<'a> {
    bytes: &'a mut [u8],
    len: usize,
}
impl Writer<'_> {
    fn put(&mut self, b: u8) -> Result<()> {
        *self.bytes.get_mut(self.len).ok_or(Error::Room)? = b;
        self.len += 1;
        Ok(())
    }
}

/// Write one message, with nothing in front for the service centre: the modem
/// takes the one of the card. The number is digits, with `+` in front if it
/// begins with that of a country. Returns how many bytes it has.
pub fn submit(to: &str, text: &str, out: &mut [u8]) -> Result<usize> {
    let (kind, digits) = match to.strip_prefix('+') {
        Some(digits) => (0x91, digits),
        None => (0x81, to),
    };
    let code = |b: &u8| match b {
        b'0'..=b'9' => Ok(b - b'0'),
        b'*' if kind == 0x81 => Ok(10),
        b'#' if kind == 0x81 => Ok(11),
        _ => Err(Error::Address),
    };
    if !(1..=20).contains(&digits.len()) {
        return Err(Error::Address);
    }
    let size = size(text);
    if !size.fits() || size.units == 0 {
        return Err(Error::Text);
    }
    let mut w = Writer { bytes: out, len: 0 };
    // No centre, a message from us without a time to live, its number.
    for b in [0, 1, 0, digits.len() as u8, kind] {
        w.put(b)?;
    }
    for pair in digits.as_bytes().chunks(2) {
        let high = pair.get(1).map_or(Ok(15), code)?;
        w.put(high << 4 | code(&pair[0])?)?;
    }
    w.put(0)?;
    if size.alphabet == Alphabet::Wide {
        w.put(8)?;
        w.put((size.units * 2) as u8)?;
        for unit in text.encode_utf16() {
            let [a, b] = unit.to_be_bytes();
            w.put(a)?;
            w.put(b)?;
        }
        return Ok(w.len);
    }
    w.put(0)?;
    w.put(size.units as u8)?;
    let (mut held, mut bits) = (0u16, 0);
    for c in text.chars() {
        let (escaped, code) = septet(c).ok_or(Error::Text)?;
        for code in [escaped.then_some(ESCAPE), Some(code)]
            .into_iter()
            .flatten()
        {
            held |= u16::from(code) << bits;
            bits += 7;
            if bits >= 8 {
                w.put(held as u8)?;
                held >>= 8;
                bits -= 8;
            }
        }
    }
    if bits > 0 {
        w.put(held as u8)?;
    }
    Ok(w.len)
}
