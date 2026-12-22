//! Crash header format. linux: ramoops_read_kmsg_hdr and ramoops_write_kmsg_hdr.
use crate::{Error, Invalid, Result};
/// Longest canonical header, including a possible minus sign.
pub const MAX_HEADER: usize = 34;
const BAD: Error = Error::Invalid(Invalid::Time);

/// Wall clock at the time of the dump. Payload compression is external.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stamp {
    /// Whole seconds from the Unix epoch.
    pub seconds: i64,
    /// Fractional microseconds, below one million.
    pub micros: u32,
    /// Payload is a compressed stream.
    pub compressed: bool,
}
/// The last decimal digit of a number as a character, and what is left of it.
pub(crate) const fn split_digit(n: u64) -> (u8, u64) {
    (b'0' + (n % 10) as u8, n / 10)
}
/// Put a decimal digit behind a number that is being read, away from zero.
pub(crate) const fn push_digit(n: i64, digit: u8, minus: bool) -> Option<i64> {
    let digit = (digit - b'0') as i64;
    match n.checked_mul(10) {
        Some(n) if minus => n.checked_sub(digit),
        Some(n) => n.checked_add(digit),
        None => None,
    }
}
/// Write a number as text and return its length, at most 20.
pub(crate) fn write_seconds(seconds: i64, out: &mut [u8]) -> usize {
    let mut cursor = 0;
    if seconds < 0 {
        out[0] = b'-';
        cursor = 1;
    }
    let first = cursor;
    let mut left = seconds.unsigned_abs();
    loop {
        (out[cursor], left) = split_digit(left);
        cursor += 1;
        if left == 0 {
            break;
        }
    }
    out[first..cursor].reverse();
    cursor
}
/// Read the number at the start of a text and return what follows it.
pub(crate) fn read_seconds(mut body: &[u8]) -> Result<(i64, &[u8])> {
    let minus = body.first() == Some(&b'-');
    if minus {
        body = &body[1..];
    }
    let mut seconds = 0;
    let mut digits = 0;
    while let Some((&b @ b'0'..=b'9', rest)) = body.split_first() {
        seconds = push_digit(seconds, b, minus).ok_or(BAD)?;
        body = rest;
        digits += 1;
    }
    if digits == 0 {
        return Err(BAD);
    }
    Ok((seconds, body))
}
impl Stamp {
    /// Write the Linux `====seconds.uuuuuu-D` or compressed `-C` prefix.
    pub fn encode(self, storage: &mut [u8; MAX_HEADER]) -> Result<&[u8]> {
        if self.micros >= 1_000_000 {
            return Err(BAD);
        }
        storage[..4].fill(b'=');
        let cursor = 4 + write_seconds(self.seconds, &mut storage[4..]);
        storage[cursor] = b'.';
        let mut fraction = u64::from(self.micros);
        for byte in storage[cursor + 1..cursor + 7].iter_mut().rev() {
            (*byte, fraction) = split_digit(fraction);
        }
        storage[cursor + 7..cursor + 10].copy_from_slice(if self.compressed {
            b"-C\n"
        } else {
            b"-D\n"
        });
        Ok(&storage[..cursor + 10])
    }
    /// Decode the prefix and its byte length, preserving all payload bytes
    /// even if a dump begins with whitespace. Also accepts the legacy suffix.
    pub fn decode(bytes: &[u8]) -> Result<(Self, usize)> {
        let bytes = &bytes[..bytes.len().min(MAX_HEADER)];
        let body = bytes.strip_prefix(b"====").ok_or(BAD)?;
        let (seconds, body) = read_seconds(body)?;
        let mut body = body.strip_prefix(b".").ok_or(BAD)?;
        let mut micros = 0;
        let mut digits = 0;
        while let Some((&b @ b'0'..=b'9', rest)) = body.split_first() {
            if digits == 6 {
                return Err(BAD);
            }
            micros = micros * 10 + u32::from(b - b'0');
            body = rest;
            digits += 1;
        }
        if digits == 0 {
            return Err(BAD);
        }
        let (compressed, width) = match body {
            [b'-', b'C', b'\n', ..] => (true, 3),
            [b'-', b'D', b'\n', ..] => (false, 3),
            [b'\n', ..] => (false, 1),
            _ => return Err(BAD),
        };
        Ok((
            Self {
                seconds,
                micros,
                compressed,
            },
            bytes.len() - body.len() + width,
        ))
    }
}
