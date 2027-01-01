//! # halos-acpi
//!
//! The static ACPI tables that describe a PC, as pure functions over their
//! bytes (ACPI 6.5 §5.2; Linux `include/acpi/actbl*.h`). No AML.
//!
//! The caller maps memory: [`Rsdp::parse`] says where the root table is,
//! [`Table::length`] how long a table is from its first bytes,
//! [`Table::parse`] checks it, and [`Table::entries`] lists the addresses
//! of all others. A malformed table is an error, never a panic.
//!
//! | Type | Table |
//! |------|-------|
//! | [`Rsdp`], [`Table`] | the root pointer, the header that all share, XSDT and RSDT |
//! | [`Madt`] | `APIC`: processors, I/O APICs and how ISA interrupts reach them |
//! | [`Mcfg`] | `MCFG`: where PCI configuration space is in memory |
//! | [`Hpet`], [`Fadt`], [`Tpm2`] | `HPET`, `FACP`, `TPM2` |

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

use core::fmt;

mod madt;
mod tables;
pub use madt::{IoApic, Irq, Madt, Trigger};
pub use tables::{Ecam, Fadt, Gas, Hpet, Mcfg, Tpm2};

/// `sizeof(struct acpi_table_header)`.
pub const HEADER_LEN: usize = 36;

/// Why a table was not read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Fewer bytes than the structure or its header says.
    Truncated {
        /// Bytes needed.
        need: usize,
        /// Bytes available.
        have: usize,
    },
    /// Another table than asked for.
    Signature([u8; 4]),
    /// The bytes do not sum to zero; this is what they sum to.
    Checksum(u8),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Truncated { need, have } => {
                write!(f, "truncated: need {need} bytes, have {have}")
            }
            Self::Signature(s) => write!(f, "unexpected signature {s:02x?}"),
            Self::Checksum(c) => write!(f, "checksum off by {c:#04x}"),
        }
    }
}

/// `N` bytes at `at`.
fn take<const N: usize>(b: &[u8], at: usize) -> Result<[u8; N], Error> {
    let end = at.saturating_add(N);
    let got = b.get(at..end).and_then(|s| s.try_into().ok());
    got.ok_or(Error::Truncated {
        need: end,
        have: b.len(),
    })
}
fn u16_at(b: &[u8], at: usize) -> Result<u16, Error> {
    take(b, at).map(u16::from_le_bytes)
}
fn u32_at(b: &[u8], at: usize) -> Result<u32, Error> {
    take(b, at).map(u32::from_le_bytes)
}
fn u64_at(b: &[u8], at: usize) -> Result<u64, Error> {
    take(b, at).map(u64::from_le_bytes)
}
fn checksum(b: &[u8]) -> Result<(), Error> {
    match b.iter().fold(0u8, |s, b| s.wrapping_add(*b)) {
        0 => Ok(()),
        sum => Err(Error::Checksum(sum)),
    }
}

/// The root system description pointer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rsdp {
    /// Physical address of the XSDT, or of the RSDT if there is none.
    pub root: u64,
}

impl Rsdp {
    /// Bytes that [`parse`](Self::parse) wants to see.
    pub const LEN: usize = 36;

    /// linux: `acpi_tb_validate_rsdp`, `acpi_tb_parse_root_table`. The
    /// XSDT is preferred from revision 2 on, if it has an address.
    pub fn parse(b: &[u8]) -> Result<Self, Error> {
        let signature: [u8; 8] = take(b, 0)?;
        if &signature != b"RSD PTR " {
            return Err(Error::Signature(take(b, 0)?));
        }
        checksum(&take::<20>(b, 0)?)?;
        let old = u64::from(u32_at(b, 16)?);
        if b[15] < 2 {
            return Ok(Self { root: old });
        }
        checksum(&take::<36>(b, 0)?)?;
        let root = match u64_at(b, 24)? {
            0 => old,
            new => new,
        };
        Ok(Self { root })
    }
}

/// A whole table with a correct checksum.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Table<'a>(&'a [u8]);

impl<'a> Table<'a> {
    /// How many bytes to map, from the first eight or more.
    pub fn length(head: &[u8]) -> Result<usize, Error> {
        Ok((u32_at(head, 4)? as usize).max(HEADER_LEN))
    }
    /// Check length and checksum. Bytes behind the table are left out.
    pub fn parse(b: &'a [u8]) -> Result<Self, Error> {
        let need = Self::length(b)?;
        let have = b.len();
        let b = b.get(..need).ok_or(Error::Truncated { need, have })?;
        checksum(b)?;
        Ok(Self(b))
    }
    /// What kind of table this is.
    #[must_use]
    pub fn signature(&self) -> [u8; 4] {
        [self.0[0], self.0[1], self.0[2], self.0[3]]
    }
    /// All of it, with the header.
    #[must_use]
    pub const fn bytes(&self) -> &'a [u8] {
        self.0
    }
    /// The same, if it is the kind that is asked for.
    fn of(self, signature: [u8; 4]) -> Result<&'a [u8], Error> {
        if self.signature() != signature {
            return Err(Error::Signature(self.signature()));
        }
        Ok(self.0)
    }
    /// The physical addresses in an XSDT or RSDT, without those that are
    /// zero. Nothing for any other table.
    pub fn entries(&self) -> impl Iterator<Item = u64> + use<'a> {
        let size = match &self.signature() {
            b"XSDT" => 8,
            b"RSDT" => 4,
            _ => usize::MAX,
        };
        let all = self.0[HEADER_LEN..].chunks_exact(size);
        let address = |e: &[u8]| e.iter().rev().fold(0, |a, b| a << 8 | u64::from(*b));
        all.map(address).filter(|a| *a != 0)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    /// A table with this after its header.
    pub(crate) fn table(signature: [u8; 4], body: &[u8]) -> Vec<u8> {
        let mut v = signature.to_vec();
        v.extend((HEADER_LEN as u32 + body.len() as u32).to_le_bytes());
        v.extend([0; HEADER_LEN - 8]);
        v.extend(body);
        let sum = v.iter().fold(0u8, |s, b| s.wrapping_add(*b));
        v[9] = 0u8.wrapping_sub(sum);
        v
    }

    #[test]
    fn root_pointer() {
        let mut b = [0u8; 36];
        b[..8].copy_from_slice(b"RSD PTR ");
        b[16..20].copy_from_slice(&0x1000u32.to_le_bytes());
        let fix = |b: &mut [u8; 36], at: usize, len: usize| {
            b[at] = 0;
            b[at] = 0u8.wrapping_sub(b[..len].iter().fold(0u8, |s, b| s.wrapping_add(*b)));
        };
        fix(&mut b, 8, 20);
        assert_eq!(Rsdp::parse(&b[..20]), Ok(Rsdp { root: 0x1000 }));
        b[15] = 2;
        b[24..32].copy_from_slice(&0x1_2345_6000u64.to_le_bytes());
        fix(&mut b, 8, 20);
        fix(&mut b, 32, 36);
        assert_eq!(
            Rsdp::parse(&b),
            Ok(Rsdp {
                root: 0x1_2345_6000
            })
        );
        b[30] = 1;
        assert_eq!(Rsdp::parse(&b), Err(Error::Checksum(1)));
        b[0] = b'X';
        assert!(matches!(Rsdp::parse(&b), Err(Error::Signature(_))));
    }

    #[test]
    fn root_tables() {
        let mut body = 0x1_0000_2000u64.to_le_bytes().to_vec();
        body.extend([0; 8]);
        body.extend(0x3000u64.to_le_bytes());
        let v = table(*b"XSDT", &body);
        let t = Table::parse(&v).unwrap();
        assert_eq!(t.entries().collect::<Vec<_>>(), [0x1_0000_2000, 0x3000]);
        let v = table(*b"RSDT", &0x4000u32.to_le_bytes());
        let t = Table::parse(&v).unwrap();
        assert_eq!(t.entries().collect::<Vec<_>>(), [0x4000]);
        let v = table(*b"OTHR", &[1; 16]);
        assert_eq!(Table::parse(&v).unwrap().entries().count(), 0);
    }

    proptest! {
        // Firmware writes these, so whatever is in them, reading ends.
        #[test]
        fn anything_ends(kind in 0usize..7, body in prop::collection::vec(any::<u8>(), 0..300)) {
            let _ = Rsdp::parse(&body);
            let _ = Table::parse(&body);
            let kinds = [b"APIC", b"MCFG", b"HPET", b"FACP", b"TPM2", b"XSDT", b"RSDT"];
            let v = table(*kinds[kind], &body);
            let t = Table::parse(&v).unwrap();
            t.entries().for_each(drop);
            if let Ok(m) = Madt::parse(t) {
                m.cpus().for_each(drop);
                m.io_apics().for_each(drop);
                for i in 0..16 {
                    let _ = m.isa(i);
                }
            }
            if let Ok(m) = Mcfg::parse(t) {
                m.windows().for_each(drop);
            }
            let _ = (Hpet::parse(t), Fadt::parse(t), Tpm2::parse(t));
        }
    }
}
