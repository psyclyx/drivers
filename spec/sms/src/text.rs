//! What a message says, and in which alphabet.
use crate::{Error, Result};

/// The alphabet of TS 23.038. The place of the escape has none of its own.
const LETTERS: [char; 128] = [
    '@', '£', '$', '¥', 'è', 'é', 'ù', 'ì', 'ò', 'Ç', '\n', 'Ø', 'ø', '\r', 'Å', 'å', 'Δ', '_',
    'Φ', 'Γ', 'Λ', 'Ω', 'Π', 'Ψ', 'Σ', 'Θ', 'Ξ', '\u{a0}', 'Æ', 'æ', 'ß', 'É', ' ', '!', '"', '#',
    '¤', '%', '&', '\'', '(', ')', '*', '+', ',', '-', '.', '/', '0', '1', '2', '3', '4', '5', '6',
    '7', '8', '9', ':', ';', '<', '=', '>', '?', '¡', 'A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'I',
    'J', 'K', 'L', 'M', 'N', 'O', 'P', 'Q', 'R', 'S', 'T', 'U', 'V', 'W', 'X', 'Y', 'Z', 'Ä', 'Ö',
    'Ñ', 'Ü', '§', '¿', 'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j', 'k', 'l', 'm', 'n', 'o',
    'p', 'q', 'r', 's', 't', 'u', 'v', 'w', 'x', 'y', 'z', 'ä', 'ö', 'ñ', 'ü', 'à',
];
/// Before one of the next.
pub(crate) const ESCAPE: u8 = 0x1b;
const MORE: [(u8, char); 10] = [
    (0x0a, '\u{c}'),
    (0x14, '^'),
    (0x28, '{'),
    (0x29, '}'),
    (0x2f, '\\'),
    (0x3c, '['),
    (0x3d, '~'),
    (0x3e, ']'),
    (0x40, '|'),
    (0x65, '€'),
];
/// The letter of a septet after the escape.
pub(crate) fn escaped(code: u8) -> Option<char> {
    let (_, c) = MORE.iter().find(|(m, _)| *m == code)?;
    Some(*c)
}
/// The septets of a letter: whether it needs the escape, and which one.
pub(crate) fn septet(c: char) -> Option<(bool, u8)> {
    if let Some((code, _)) = MORE.iter().find(|(_, m)| *m == c) {
        return Some((true, *code));
    }
    let i = LETTERS.iter().position(|l| *l == c)? as u8;
    (i != ESCAPE).then_some((false, i))
}

/// Letters of seven bits, without gaps between them.
#[derive(Clone, Debug)]
pub(crate) struct Septets<'a> {
    bytes: &'a [u8],
    next: usize,
    end: usize,
}
impl<'a> Septets<'a> {
    pub(crate) const fn new(bytes: &'a [u8], next: usize, end: usize) -> Self {
        Self { bytes, next, end }
    }
    fn code(&mut self) -> Option<u8> {
        if self.next >= self.end {
            return None;
        }
        let bit = self.next * 7;
        let low = *self.bytes.get(bit / 8)?;
        let high = self.bytes.get(bit / 8 + 1).copied().unwrap_or(0);
        self.next += 1;
        Some((u16::from_le_bytes([low, high]) >> (bit % 8)) as u8 & 0x7f)
    }
}
impl Iterator for Septets<'_> {
    type Item = char;
    fn next(&mut self) -> Option<char> {
        let code = self.code()?;
        if code != ESCAPE {
            return Some(LETTERS[usize::from(code)]);
        }
        // One that is not there is shown as the letter in its place.
        let code = self.code()?;
        Some(escaped(code).unwrap_or(LETTERS[usize::from(code)]))
    }
}

/// How the letters are written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Alphabet {
    /// Seven bits each, most of Western Europe.
    Seven,
    /// Two bytes each, everything.
    Wide,
    /// No text, or in a way that this crate does not know.
    Other,
}
/// A piece of a longer message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Part {
    /// The same in all pieces of a sender.
    pub reference: u16,
    /// How many there are.
    pub total: u8,
    /// Which one this is, from one.
    pub number: u8,
}
/// What a message says.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Text<'a> {
    alphabet: Alphabet,
    class: Option<u8>,
    /// All of it, with the header.
    bytes: &'a [u8],
    /// Where the header ends, with its length in front.
    begin: usize,
    /// Letters of seven bits, or bytes, with the header.
    units: usize,
}
/// What people write to each other stays out of logs.
impl core::fmt::Debug for Text<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "Text({:?}, {} units)", self.alphabet, self.units)
    }
}
/// The alphabet and the class of a coding byte.
pub(crate) fn coding(b: u8) -> (Alphabet, Option<u8>) {
    let of = |bits| match bits {
        0 => Alphabet::Seven,
        2 => Alphabet::Wide,
        _ => Alphabet::Other,
    };
    let class = Some(b & 3);
    match b >> 4 {
        // Compressed text exists on paper.
        0..=7 if b & 0x20 != 0 => (Alphabet::Other, None),
        0..=7 => (of(b >> 2 & 3), class.filter(|_| b & 0x10 != 0)),
        0xe => (Alphabet::Wide, None),
        0xf if b & 4 == 0 => (Alphabet::Seven, class),
        0xf => (Alphabet::Other, class),
        // 0xc and 0xd say that one waits elsewhere. Reserved ones are to be
        // read like zero.
        _ => (Alphabet::Seven, None),
    }
}
impl<'a> Text<'a> {
    pub(crate) fn new(code: u8, with_header: bool, units: u8, bytes: &'a [u8]) -> Result<Self> {
        let (mut alphabet, class) = coding(code);
        let units = usize::from(units);
        let len = match alphabet {
            Alphabet::Seven => (units * 7).div_ceil(8),
            _ => units,
        };
        if len > 140 {
            return Err(Error::Length);
        }
        let bytes = bytes.get(..len).ok_or(Error::Short)?;
        let begin = match (with_header, bytes) {
            (false, _) => 0,
            (true, [n, ..]) => usize::from(*n) + 1,
            (true, []) => return Err(Error::Length),
        };
        if begin > len {
            return Err(Error::Length);
        }
        let mut text = Self {
            alphabet,
            class,
            bytes,
            begin,
            units,
        };
        // Tables for single languages, which are not here.
        if text.elements().any(|(id, _)| matches!(id, 0x24 | 0x25)) {
            alphabet = Alphabet::Other;
        }
        text.alphabet = alphabet;
        Ok(text)
    }
    /// How it is written.
    pub const fn alphabet(&self) -> Alphabet {
        self.alphabet
    }
    /// Zero is for showing at once and not keeping, two is for the card.
    pub const fn class(&self) -> Option<u8> {
        self.class
    }
    /// The elements of the header, up to one that does not fit.
    pub fn elements(&self) -> impl Iterator<Item = (u8, &'a [u8])> + use<'a> {
        let mut rest = self.bytes.get(1..self.begin).unwrap_or(&[]);
        core::iter::from_fn(move || {
            let [id, len, more @ ..] = rest else {
                return None;
            };
            let (data, after) = more.split_at_checked(usize::from(*len))?;
            rest = after;
            Some((*id, data))
        })
    }
    /// Which piece of a longer one it is.
    pub fn part(&self) -> Option<Part> {
        let all = self.elements().filter_map(|(id, data)| match (id, data) {
            (0, &[r, total, number]) => Some((r.into(), total, number)),
            (8, &[a, b, total, number]) => Some((u16::from_be_bytes([a, b]), total, number)),
            _ => None,
        });
        let (reference, total, number) = all.last()?;
        (1..=total).contains(&number).then_some(Part {
            reference,
            total,
            number,
        })
    }
    /// The letters. None for something else than text. What makes no sense in
    /// two bytes is a replacement character.
    pub fn letters(&self) -> impl Iterator<Item = char> + use<'a> {
        let begin = self.begin;
        let (seven, wide) = match self.alphabet {
            Alphabet::Seven => ((begin * 8).div_ceil(7), self.bytes.len()),
            Alphabet::Wide => (self.units, begin),
            Alphabet::Other => (self.units, self.bytes.len()),
        };
        let pairs = self.bytes.get(wide..).unwrap_or(&[]).as_chunks::<2>().0;
        let wide = char::decode_utf16(pairs.iter().map(|p| u16::from_be_bytes(*p)));
        Septets::new(self.bytes, seven, self.units)
            .chain(wide.map(|c| c.unwrap_or(char::REPLACEMENT_CHARACTER)))
    }
    /// The bytes after the header, for whatever is no text.
    pub fn bytes(&self) -> &'a [u8] {
        self.bytes.get(self.begin..).unwrap_or(&[])
    }
}
