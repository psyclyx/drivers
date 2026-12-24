//! 3GPP TS 23.040 transfer protocol units, as a modem hands them over and
//! takes them: with the address of the service centre in front.
//!
//! Whoever sends a message chooses every byte of it. Parsing never panics,
//! and an unknown alphabet or a national shift table is reported instead of
//! shown as wrong text. The codecs borrow the caller's data and never log it.
#![no_std]
#![forbid(unsafe_code)]
pub mod address;
#[cfg(kani)]
mod proofs;
pub mod submit;
pub mod text;
pub mod time;

pub use address::Address;
pub use submit::{Size, size, submit};
pub use text::{Part, Text};
pub use time::Stamp;

/// Diagnostic name.
pub const DEVICE: &str = "sms";
/// The longest unit with the address of a service centre in front.
pub const LONGEST: usize = 12 + 164;

/// Why there is no message. Contents are never included.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// It ends too early.
    Short,
    /// A length that the format does not have.
    Length,
    /// Another kind of unit.
    Kind,
    /// No telephone number.
    Address,
    /// The text does not fit into one message.
    Text,
    /// The caller's buffer is too small.
    Room,
}
/// Result of one operation.
pub type Result<T> = core::result::Result<T, Error>;

/// Bytes that are taken from the front.
struct Reader<'a>(&'a [u8]);
impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let (head, rest) = self.0.split_at_checked(n).ok_or(Error::Short)?;
        self.0 = rest;
        Ok(head)
    }
    fn byte(&mut self) -> Result<u8> {
        Ok(self.take(1)?[0])
    }
    fn address(&mut self) -> Result<Address<'a>> {
        let digits = self.byte()?;
        let kind = self.byte()?;
        if digits > 20 {
            return Err(Error::Length);
        }
        let bytes = self.take(usize::from(digits).div_ceil(2))?;
        Ok(Address::new(digits, kind, bytes))
    }
    fn stamp(&mut self) -> Result<Stamp> {
        let bytes = self.take(7)?;
        Ok(Stamp(bytes.try_into().map_err(|_| Error::Short)?))
    }
}

/// One that came from the network.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Deliver<'a> {
    /// Who has sent it, as far as the network says. Senders can choose that.
    pub from: Address<'a>,
    /// When the service centre got it.
    pub time: Stamp,
    /// The protocol identifier.
    pub protocol: u8,
    /// What it says.
    pub text: Text<'a>,
}
/// One of ours, as it is stored.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Submit<'a> {
    /// For whom it is.
    pub to: Address<'a>,
    /// What it says.
    pub text: Text<'a>,
}
/// What became of one of ours.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report<'a> {
    /// Its number.
    pub reference: u8,
    /// For whom it was.
    pub to: Address<'a>,
    /// When the service centre got it.
    pub time: Stamp,
    /// When it was delivered, or given up.
    pub done: Stamp,
    /// Zero if it has arrived.
    pub status: u8,
}
/// A stored or delivered unit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Message<'a> {
    /// From somebody.
    Deliver(Deliver<'a>),
    /// To somebody.
    Submit(Submit<'a>),
    /// About one to somebody.
    Report(Report<'a>),
}
impl<'a> Message<'a> {
    /// Read one with the address of a service centre in front. `ours` is true
    /// for one that was stored for sending: the first byte alone does not tell
    /// a report from a command. Filler after the end, as in a record of a card,
    /// is ignored.
    pub fn parse(bytes: &'a [u8], ours: bool) -> Result<Self> {
        let mut r = Reader(bytes);
        let center = r.byte()?;
        if center > 11 {
            return Err(Error::Length);
        }
        r.take(center.into())?;
        let first = r.byte()?;
        let header = first & 0x40 != 0;
        match (first & 3, ours) {
            (0, false) => {
                let from = r.address()?;
                let (protocol, coding) = (r.byte()?, r.byte()?);
                let time = r.stamp()?;
                let units = r.byte()?;
                Ok(Self::Deliver(Deliver {
                    from,
                    time,
                    protocol,
                    text: Text::new(coding, header, units, r.0)?,
                }))
            }
            (1, true) => {
                let _reference = r.byte()?;
                let to = r.address()?;
                let (_protocol, coding) = (r.byte()?, r.byte()?);
                r.take(match first >> 3 & 3 {
                    0 => 0,
                    2 => 1,
                    _ => 7,
                })?;
                let units = r.byte()?;
                Ok(Self::Submit(Submit {
                    to,
                    text: Text::new(coding, header, units, r.0)?,
                }))
            }
            (2, false) => Ok(Self::Report(Report {
                reference: r.byte()?,
                to: r.address()?,
                time: r.stamp()?,
                done: r.stamp()?,
                status: r.byte()?,
            })),
            _ => Err(Error::Kind),
        }
    }
}
