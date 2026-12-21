//! Packed legacy and version two CHRE log records.
//! platform/shared/idl/host_messages.fbs and host/common/log_message_parser.cc.
use crate::{Error, Fault, Result};
use core::ffi::CStr;
use hw::ByteSource;

/// One unaligned log payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Data<'a> {
    /// NUL-terminated plain message.
    Text(&'a CStr),
    /// Tokenized hub log, to be decoded using the matching dictionary.
    Tokens(&'a [u8]),
    /// Bluetooth snoop direction and packet bytes.
    Bluetooth(u8, &'a [u8]),
    /// Tokenized log from a nanoapp instance.
    App(u16, &'a [u8]),
}
/// One record, preserving unknown log levels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record<'a> {
    /// Log level in increasing verbosity, starting at one.
    pub level: u8,
    /// Time in nanoseconds. V2 timestamps have millisecond precision.
    pub timestamp: u64,
    /// Encoded payload.
    pub data: Data<'a>,
}
/// Walk one packed log buffer. A malformed record terminates the
/// iterator with a single error after any valid prefix.
#[derive(Clone, Debug)]
pub struct Records<'a> {
    bytes: &'a [u8],
    v2: bool,
}
const BAD: Error = Error::Device(Fault::Log);
impl<'a> Records<'a> {
    /// Legacy level, nanosecond timestamp and C string.
    pub const fn legacy(bytes: &'a [u8]) -> Self {
        Self { bytes, v2: false }
    }
    /// Version two metadata, millisecond timestamp and typed contents.
    pub const fn v2(bytes: &'a [u8]) -> Self {
        Self { bytes, v2: true }
    }
    fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let (prefix, suffix) = self.bytes.split_at_checked(n).ok_or(BAD)?;
        self.bytes = suffix;
        Ok(prefix)
    }
    fn sized(&mut self) -> Result<&'a [u8]> {
        let n = self.take(1)?[0];
        self.take(usize::from(n))
    }
    fn read(&mut self) -> Result<Record<'a>> {
        let header = self.take(if self.v2 { 5 } else { 9 })?;
        let (level, encoding, timestamp) = if self.v2 {
            (
                header[0] & 15,
                header[0] >> 4,
                u64::from(header.u32_at(1)) * 1_000_000,
            )
        } else {
            (header[0], 0, header.u64_at(1))
        };
        let data = match encoding {
            0 => {
                let text = CStr::from_bytes_until_nul(self.bytes).map_err(|_| BAD)?;
                self.take(text.to_bytes_with_nul().len())?;
                Data::Text(text)
            }
            1 => Data::Tokens(self.sized()?),
            2 => Data::Bluetooth(self.take(1)?[0], self.sized()?),
            3 => Data::App(self.take(2)?.u16_at(0), self.sized()?),
            _ => return Err(BAD),
        };
        Ok(Record {
            level,
            timestamp,
            data,
        })
    }
}
impl<'a> Iterator for Records<'a> {
    type Item = Result<Record<'a>>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.bytes.is_empty() {
            return None;
        }
        let item = self.read();
        if item.is_err() {
            self.bytes = &[];
        }
        Some(item)
    }
}
impl core::iter::FusedIterator for Records<'_> {}
