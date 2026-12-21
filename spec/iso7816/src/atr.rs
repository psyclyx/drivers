//! Answer to reset for a T=1 card. The ST GTO reset response starts
//! directly with T0. The contact interface also carries a TS byte.
//! See AOSP esehal/src/iso7816_t1.c, parse_atr.
use crate::{Error, Result};
/// Maximum length from T0 through the optional TCK.
pub const MAX_BODY: usize = 32;
/// Borrowed ATR fields.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Atr<'a> {
    /// Protocols indicated by TD bytes, or T=0 when absent.
    pub protocols: u16,
    /// Historical bytes without a trailing TCK.
    pub historical: &'a [u8],
    /// First T=1 information field limit from TA3 or a later group.
    pub ifsc: Option<u8>,
    /// First T=1 checksum selector from TC3 or a later group.
    pub crc: Option<bool>,
}
impl core::fmt::Debug for Atr<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Atr")
            .field("protocols", &self.protocols)
            .field("historical_len", &self.historical.len())
            .field("ifsc", &self.ifsc)
            .field("crc", &self.crc)
            .finish_non_exhaustive()
    }
}
fn take(bytes: &mut &[u8], mask: u8, flag: u8) -> Result<Option<u8>> {
    if mask & flag == 0 {
        return Ok(None);
    }
    let (&value, rest) = bytes.split_first().ok_or(Error::Short)?;
    *bytes = rest;
    Ok(Some(value))
}
impl<'a> Atr<'a> {
    /// Parse a conventional ATR including the direct or inverse convention
    /// TS character. The transport has already applied character polarity.
    pub fn parse(raw: &'a [u8]) -> Result<Self> {
        let (&first, payload) = raw.split_first().ok_or(Error::Short)?;
        if !matches!(first, 0x3b | 0x3f) {
            return Err(Error::Atr);
        }
        Self::body(payload)
    }
    /// Parse the ST reset response from T0, without TS. Check all
    /// announced interface bytes, the exact historical count and TCK.
    pub fn body(raw: &'a [u8]) -> Result<Self> {
        if raw.len() > MAX_BODY {
            return Err(Error::Length);
        }
        let (&format, mut bytes) = raw.split_first().ok_or(Error::Short)?;
        let k = usize::from(format & 15);
        let mut mask = format;
        let mut protocols = 0u16;
        let mut group = 1;
        let mut found = false;
        let mut ifsc = None;
        let mut crc = None;
        loop {
            let a = take(&mut bytes, mask, 0x10)?;
            take(&mut bytes, mask, 0x20)?;
            let c = take(&mut bytes, mask, 0x40)?;
            if group >= 3 && mask & 15 == 1 && !found {
                found = true;
                if matches!(a, Some(0 | 255)) || matches!(c, Some(2..=255)) {
                    return Err(Error::Atr);
                }
                ifsc = a;
                crc = c.map(|v| v == 1);
            }
            let Some(next) = take(&mut bytes, mask, 0x80)? else {
                break;
            };
            protocols |= 1u16 << (next & 15);
            mask = next;
            group += 1;
        }
        if protocols == 0 {
            protocols = 1;
        }
        let checked = protocols != 1;
        if bytes.len() != k + usize::from(checked) {
            return Err(Error::Length);
        }
        if checked && raw.iter().fold(0, |xor, &b| xor ^ b) != 0 {
            return Err(Error::Checksum);
        }
        Ok(Self {
            protocols,
            historical: &bytes[..k],
            ifsc,
            crc,
        })
    }
    /// Card announced T=1.
    pub const fn t1(self) -> bool {
        self.protocols & 2 != 0
    }
}
