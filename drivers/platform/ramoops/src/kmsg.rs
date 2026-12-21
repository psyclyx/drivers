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
impl Stamp {
    /// Write the Linux `====seconds.uuuuuu-D` or compressed `-C` prefix.
    pub fn encode(self, storage: &mut [u8; MAX_HEADER]) -> Result<&[u8]> {
        if self.micros >= 1_000_000 {
            return Err(BAD);
        }
        storage[..4].fill(b'=');
        let mut cursor = 4;
        if self.seconds < 0 {
            storage[cursor] = b'-';
            cursor += 1;
        }
        let mut seconds = self.seconds.unsigned_abs();
        let first = cursor;
        loop {
            storage[cursor] = b'0' + (seconds % 10) as u8;
            seconds /= 10;
            cursor += 1;
            if seconds == 0 {
                break;
            }
        }
        storage[first..cursor].reverse();
        storage[cursor] = b'.';
        let mut fraction = self.micros;
        for byte in storage[cursor + 1..cursor + 7].iter_mut().rev() {
            *byte = b'0' + (fraction % 10) as u8;
            fraction /= 10;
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
        let mut body = bytes.strip_prefix(b"====").ok_or(BAD)?;
        let minus = body.first() == Some(&b'-');
        if minus {
            body = &body[1..];
        }
        let mut seconds = 0i64;
        let mut digits = 0;
        while let Some((&b @ b'0'..=b'9', rest)) = body.split_first() {
            let n = i64::from(b - b'0');
            seconds = seconds
                .checked_mul(10)
                .and_then(|s| s.checked_add(if minus { -n } else { n }))
                .ok_or(BAD)?;
            body = rest;
            digits += 1;
        }
        if digits == 0 {
            return Err(BAD);
        }
        body = body.strip_prefix(b".").ok_or(BAD)?;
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
