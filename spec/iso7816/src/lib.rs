//! ISO 7816-4 short and extended command and response APDUs.
//!
//! The codecs borrow the caller's data. They do not log or classify
//! instructions and payloads. A parsed command re-encodes in the same
//! form, including an explicitly extended short payload. The host owns
//! authorization, logical channels, command semantics and status handling.
#![no_std]
#![forbid(unsafe_code)]
use core::fmt;
pub mod atr;
#[cfg(kani)]
mod proofs;
pub mod t1;
/// Diagnostic name.
pub const DEVICE: &str = "iso7816";
/// Maximum command APDU length including header and both length fields.
pub const MAX_COMMAND: usize = 4 + 3 + 65535 + 2;
/// Maximum response APDU length including SW1 and SW2.
pub const MAX_RESPONSE: usize = 65536 + 2;
/// Wire errors. Payload contents are never included.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Header, input or output storage is incomplete.
    Short,
    /// Unexpected length, inconsistent form or out-of-range value.
    Length,
    /// Reserved bits or unsupported block code.
    Control,
    /// Invalid node address.
    Address,
    /// Integrity check failed.
    Checksum,
    /// Invalid answer-to-reset structure.
    Atr,
}
/// Result of one framing or parsing operation.
pub type Result<T> = core::result::Result<T, Error>;
/// APDU command prefix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Class.
    pub cla: u8,
    /// Instruction.
    pub ins: u8,
    /// First parameter.
    pub p1: u8,
    /// Second parameter.
    pub p2: u8,
}
impl Header {
    /// In transmission order.
    pub const fn bytes(self) -> [u8; 4] {
        [self.cla, self.ins, self.p1, self.p2]
    }
}
/// ISO 7816 length form.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Form {
    /// One-byte lengths. A zero Le denotes 256 bytes.
    Short,
    /// Two-byte lengths after the extension marker. A zero Le denotes 65,536 bytes.
    Extended,
}
impl Form {
    const fn limit(self) -> u32 {
        match self {
            Self::Short => 256,
            Self::Extended => 65536,
        }
    }
    const fn width(self) -> usize {
        match self {
            Self::Short => 1,
            Self::Extended => 2,
        }
    }
    const fn le(self, raw: u16) -> u32 {
        if raw == 0 { self.limit() } else { raw as u32 }
    }
    fn put(self, dst: &mut [u8], value: u32) {
        let word = (value as u16).to_be_bytes();
        let n = self.width();
        dst[..n].copy_from_slice(&word[2 - n..]);
    }
}
/// Command APDU. The class and parameters are opaque to the codec.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Command<'a> {
    /// Class, instruction and parameters.
    pub header: Header,
    /// Information bytes.
    pub data: &'a [u8],
    /// Requested response data length, before SW1 and SW2.
    pub le: Option<u32>,
    /// Short or extended lengths.
    pub form: Form,
}
impl fmt::Debug for Command<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Command")
            .field("form", &self.form)
            .field("data_len", &self.data.len())
            .field("le", &self.le)
            .finish_non_exhaustive()
    }
}
impl<'a> Command<'a> {
    /// Select the smallest valid length form.
    pub fn new(header: Header, data: &'a [u8], le: Option<u32>) -> Result<Self> {
        let form = if data.len() > 255 || le.is_some_and(|v| v > 256) {
            Form::Extended
        } else {
            Form::Short
        };
        let cmd = Self {
            header,
            data,
            le,
            form,
        };
        cmd.size()?;
        Ok(cmd)
    }
    /// Decode cases 1, 2S/2E, 3S/3E and 4S/4E. Extended Lc must be
    /// nonzero and cannot be followed by a single-byte Le.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let (&[cla, ins, p1, p2], tail) = bytes.split_first_chunk().ok_or(Error::Short)?;
        let header = Header { cla, ins, p1, p2 };
        let (form, data, le) = match tail {
            [] => (Form::Short, &[][..], None),
            [le] => (Form::Short, &[][..], Some(Form::Short.le((*le).into()))),
            [0, hi, lo] => (
                Form::Extended,
                &[][..],
                Some(Form::Extended.le(u16::from_be_bytes([*hi, *lo]))),
            ),
            [0, hi, lo, rest @ ..] => Self::body(
                Form::Extended,
                usize::from(u16::from_be_bytes([*hi, *lo])),
                rest,
            )?,
            [n, rest @ ..] => Self::body(Form::Short, usize::from(*n), rest)?,
        };
        Ok(Self {
            header,
            data,
            le,
            form,
        })
    }
    fn body(form: Form, n: usize, bytes: &'a [u8]) -> Result<(Form, &'a [u8], Option<u32>)> {
        if n == 0 {
            return Err(Error::Length);
        }
        let (data, trailer) = bytes.split_at_checked(n).ok_or(Error::Short)?;
        let le = match (form, trailer) {
            (_, []) => None,
            (Form::Short, [le]) => Some(form.le((*le).into())),
            (Form::Extended, [a, b]) => Some(form.le(u16::from_be_bytes([*a, *b]))),
            _ => return Err(Error::Length),
        };
        Ok((form, data, le))
    }
    /// Validate both lengths and return the exact encoded size.
    pub fn size(self) -> Result<usize> {
        let limit = self.form.limit();
        if self.data.len() >= limit as usize
            || self.le.is_some_and(|v| v == 0 || v > limit)
            || (self.form == Form::Extended && self.data.is_empty() && self.le.is_none())
        {
            return Err(Error::Length);
        }
        let fields = usize::from(!self.data.is_empty()) + usize::from(self.le.is_some());
        Ok(4 + usize::from(self.form == Form::Extended)
            + self.form.width() * fields
            + self.data.len())
    }
    /// Encode exactly one APDU. Invalid lengths and short output leave
    /// the destination unchanged.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        let n = self.size()?;
        let buf = dst.get_mut(..n).ok_or(Error::Short)?;
        buf[..4].copy_from_slice(&self.header.bytes());
        let mut pos = 4;
        if self.form == Form::Extended {
            buf[pos] = 0;
            pos += 1;
        }
        if !self.data.is_empty() {
            self.form.put(&mut buf[pos..], self.data.len() as u32);
            pos += self.form.width();
            buf[pos..pos + self.data.len()].copy_from_slice(self.data);
            pos += self.data.len();
        }
        if let Some(le) = self.le {
            self.form.put(&mut buf[pos..], le);
        }
        Ok(n)
    }
}
/// Raw card status bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Status class.
    pub sw1: u8,
    /// Status qualifier.
    pub sw2: u8,
}
impl Status {
    /// Standard completion without qualification.
    pub const fn success(self) -> bool {
        self.sw1 == 0x90 && self.sw2 == 0
    }
    /// SW1 = 61. The host decides whether to request remaining data.
    pub const fn more(self) -> Option<u16> {
        if self.sw1 == 0x61 {
            Some(self.count())
        } else {
            None
        }
    }
    /// SW1 = 6C. The host decides whether replay is appropriate.
    pub const fn corrected(self) -> Option<u16> {
        if self.sw1 == 0x6c {
            Some(self.count())
        } else {
            None
        }
    }
    const fn count(self) -> u16 {
        if self.sw2 == 0 { 256 } else { self.sw2 as u16 }
    }
}
/// Response APDU.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Response<'a> {
    /// Information bytes.
    pub data: &'a [u8],
    /// Trailing SW1 and SW2.
    pub status: Status,
}
impl fmt::Debug for Response<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Response")
            .field("data_len", &self.data.len())
            .field("status", &self.status)
            .finish_non_exhaustive()
    }
}
impl<'a> Response<'a> {
    /// Split a complete APDU at the final status word.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() > MAX_RESPONSE {
            return Err(Error::Length);
        }
        let (data, &[sw1, sw2]) = bytes.split_last_chunk().ok_or(Error::Short)?;
        Ok(Self {
            data,
            status: Status { sw1, sw2 },
        })
    }
    /// Exact response size.
    pub fn size(self) -> Result<usize> {
        if self.data.len() > MAX_RESPONSE - 2 {
            return Err(Error::Length);
        }
        Ok(self.data.len() + 2)
    }
    /// Append the status bytes after the payload.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        let n = self.size()?;
        let buf = dst.get_mut(..n).ok_or(Error::Short)?;
        buf[..n - 2].copy_from_slice(self.data);
        buf[n - 2..].copy_from_slice(&[self.status.sw1, self.status.sw2]);
        Ok(n)
    }
}
