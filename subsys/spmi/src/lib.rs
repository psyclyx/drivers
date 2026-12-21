//! SPMI extended long register access for PMIC peripheral pages.
//!
//! ## Layers
//!
//! [`Peripheral`] combines the four-bit slave ID and upper address byte.
//! [`Spmi`] is the adapter contract, corresponding to Linux's
//! spmi_ext_register_readl and spmi_ext_register_writel.
//!
//! ## Who owns what
//!
//! The caller lends one adapter by exclusive reference. A peripheral
//! holds only an address. The adapter validates [`fits`] before I/O,
//! handles ownership and implements the completion timeout. A transaction
//! never rolls over to a neighboring page.
//!
//! ## Lifecycle
//!
//! Discovery, recovery and shutdown belong to the controller. The
//! client may use a peripheral as soon as the adapter is running.
#![no_std]
#![forbid(unsafe_code)]
pub mod irq;
use core::future::Future;
use hw::{Diag, Sleep};
/// Diagnostic name.
pub const DEVICE: &str = "spmi";
/// Maximum extended long transfer.
pub const MAX_BYTES: usize = 8;
/// Legal single-page transfer.
pub const fn fits(offset: u8, len: usize) -> bool {
    len != 0 && len <= MAX_BYTES && len <= 256 - offset as usize
}
/// A peripheral page ID (PPID).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Peripheral(u16);
impl Peripheral {
    /// Construct a page on a 4-bit slave address.
    pub const fn new(sid: u8, page: u8) -> Option<Self> {
        if sid < 16 {
            Some(Self(((sid as u16) << 8) | page as u16))
        } else {
            None
        }
    }
    /// Decode a 12-bit peripheral ID.
    pub const fn from_id(id: u16) -> Option<Self> {
        if id < 4096 { Some(Self(id)) } else { None }
    }
    /// Packed peripheral ID.
    pub const fn id(self) -> u16 {
        self.0
    }
    /// Slave ID.
    pub const fn sid(self) -> u8 {
        (self.0 >> 8) as u8
    }
    /// Upper register byte.
    pub const fn page(self) -> u8 {
        self.0 as u8
    }
    /// 16-bit SPMI register address.
    pub const fn address(self, offset: u8) -> u16 {
        ((self.page() as u16) << 8) | offset as u16
    }
    /// Read a contiguous block.
    pub async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        offset: u8,
        bytes: &mut [u8],
    ) -> Result<(), B::Error> {
        b.transfer(h, self, offset, Data::Read(bytes)).await
    }
    /// Write a contiguous block.
    pub async fn write<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        offset: u8,
        bytes: &[u8],
    ) -> Result<(), B::Error> {
        b.transfer(h, self, offset, Data::Write(bytes)).await
    }
    /// Read a single register.
    pub async fn byte<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        offset: u8,
    ) -> Result<u8, B::Error> {
        let mut out = [0];
        self.read(b, h, offset, &mut out).await?;
        Ok(out[0])
    }
    /// Update a normal R/W register, preserving other bits. Do not use
    /// for command, read-to-clear, W1C or shared firmware registers.
    pub async fn update<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        offset: u8,
        mask: u8,
        value: u8,
    ) -> Result<(), B::Error> {
        self.change(b, h, offset, mask, value).await.map(|_| ())
    }
    /// Update and verify an ordinary read/write field, returning false
    /// if the peripheral failed to latch the new bits. Skip both the write
    /// and the readback for unchanged fields. Avoid self-clearing commands.
    pub async fn update_checked<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        offset: u8,
        mask: u8,
        value: u8,
    ) -> Result<bool, B::Error> {
        if !self.change(b, h, offset, mask, value).await? {
            return Ok(true);
        }
        Ok(self.byte(b, h, offset).await? & mask == value & mask)
    }
    async fn change<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        offset: u8,
        mask: u8,
        value: u8,
    ) -> Result<bool, B::Error> {
        let old = self.byte(b, h, offset).await?;
        let next = (old & !mask) | (value & mask);
        if old != next {
            self.write(b, h, offset, &[next]).await?;
        }
        Ok(next != old)
    }
}
/// QPNP REVID page, raw fields as reported by the PMIC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Revision {
    /// Revision registers one through four.
    pub rev: [u8; 4],
    /// Peripheral type.
    pub kind: u8,
    /// PMIC subtype.
    pub subtype: u8,
}
impl Revision {
    /// QPNP PMIC revision peripheral type.
    pub const PMIC: u8 = 0x51;
    /// Read the common header. Check type and subtype before using
    /// chip-specific registers. linux: qpnp-revid.c qpnp_revid_probe.
    pub async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        b: &mut B,
        h: &H,
        page: Peripheral,
    ) -> Result<Self, B::Error> {
        let mut data = [0; 6];
        page.read(b, h, 0, &mut data).await?;
        let [rev1, rev2, rev3, rev4, kind, subtype] = data;
        Ok(Self {
            rev: [rev1, rev2, rev3, rev4],
            kind,
            subtype,
        })
    }
}
/// One command's direction and data buffer.
pub enum Data<'a> {
    /// Read into caller memory.
    Read(&'a mut [u8]),
    /// Write from caller memory.
    Write(&'a [u8]),
}
impl Data<'_> {
    /// Transfer size.
    pub const fn len(&self) -> usize {
        match self {
            Self::Read(b) => b.len(),
            Self::Write(b) => b.len(),
        }
    }
    /// Zero byte commands are invalid.
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }
}
/// Adapter error classification.
pub use hw::error::BusError;
/// One serial adapter. Reject illegal spans before issuing a command.
pub trait Spmi {
    /// Driver-specific error.
    type Error: BusError;
    /// Execute one command to completion.
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        page: Peripheral,
        offset: u8,
        data: Data<'_>,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}
impl<B: Spmi + ?Sized> Spmi for &mut B {
    type Error = B::Error;
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        page: Peripheral,
        offset: u8,
        data: Data<'_>,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).transfer(h, page, offset, data)
    }
}
#[cfg(kani)]
mod proofs;
