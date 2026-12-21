//! Transport-facing adapter contracts and unicast client convenience methods.
//!
//! linux: `drivers/slimbus/{core,messaging}.c` slim_get_logical_addr,
//! slim_do_transfer, slim_read, slim_write.
use crate::{Access, Command, Elemental, Framer, Logical, Result, Space, adapter, wire};
use hw::{Hal, error::BusError};

/// One running bus adapter. Transfers may require message DMA and fences.
pub trait Bus {
    /// Detailed transport failure.
    type Error: BusError;
    /// Look up a device. `None` means no current logical address.
    fn resolve<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        address: Elemental,
    ) -> impl Future<Output = core::result::Result<Option<Logical>, Self::Error>>;
    /// Issue one element operation, waiting for any required reply.
    fn transfer<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        device: Logical,
        access: Access<'_>,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
}
impl<B: Bus + ?Sized> Bus for &mut B {
    type Error = B::Error;
    fn resolve<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        address: Elemental,
    ) -> impl Future<Output = core::result::Result<Option<Logical>, Self::Error>> {
        (**self).resolve(h, address)
    }
    fn transfer<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        device: Logical,
        access: Access<'_>,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>> {
        (**self).transfer(h, device, access)
    }
}
/// Local manager or satellite with access to the active manager.
/// Accept an already-absent disconnect or removal during recovery if
/// the underlying manager can reliably determine that state.
pub trait Manager: Bus {
    /// Current root clock and superframe geometry.
    fn framer(&self) -> Framer;
    /// Issue a channel or port operation. Connection changes take effect
    /// immediately. Group and bandwidth changes need reconfiguration.
    fn command<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        command: Command<'_>,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
}
impl<B: Manager + ?Sized> Manager for &mut B {
    fn framer(&self) -> Framer {
        (**self).framer()
    }
    fn command<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        command: Command<'_>,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>> {
        (**self).command(h, command)
    }
}

/// Logical address of a peripheral function.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Client(pub Logical);

fn chunk(bytes: usize) -> usize {
    // Each nonempty remainder has at least a one-byte representation.
    usize::from(
        wire::LENGTHS
            .into_iter()
            .rev()
            .find(|&len| usize::from(len) <= bytes)
            .unwrap_or(0),
    )
}
impl Client {
    /// Read one value register.
    pub async fn read<B: Bus + ?Sized, H: Hal + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        offset: u16,
    ) -> Result<u8> {
        let mut byte = [0];
        b.transfer(h, self.0, Access::read(Space::Value, offset, &mut byte)?)
            .await
            .map_err(adapter)?;
        Ok(byte[0])
    }
    /// Write one value register.
    pub async fn write<B: Bus + ?Sized, H: Hal + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        offset: u16,
        value: u8,
    ) -> Result<()> {
        b.transfer(h, self.0, Access::write(Space::Value, offset, &[value])?)
            .await
            .map_err(adapter)
    }
    /// Read, modify, and conditionally write one ordinary value register.
    /// Other managers can observe the two transactions independently.
    pub async fn update<B: Bus + ?Sized, H: Hal + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        offset: u16,
        mask: u8,
        value: u8,
    ) -> Result<u8> {
        let old = self.read(b, h, offset).await?;
        let new = old & !mask | value & mask;
        if old != new {
            self.write(b, h, offset, new).await?;
        }
        Ok(new)
    }
    /// Read an arbitrary nonempty byte range, validating the whole range
    /// first. A transport error can leave a prefix filled.
    pub async fn read_bytes<B: Bus + ?Sized, H: Hal + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        space: Space,
        mut offset: u16,
        mut dst: &mut [u8],
    ) -> Result<()> {
        wire::range(offset, dst.len())?;
        while !dst.is_empty() {
            let n = chunk(dst.len());
            let (head, tail) = dst.split_at_mut(n);
            b.transfer(h, self.0, Access::read(space, offset, head)?)
                .await
                .map_err(adapter)?;
            offset += n as u16;
            dst = tail;
        }
        Ok(())
    }
    /// Write an arbitrary nonempty byte range. In information space this
    /// clears set bits. Each slice may take effect independently.
    pub async fn write_bytes<B: Bus + ?Sized, H: Hal + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        space: Space,
        mut offset: u16,
        mut src: &[u8],
    ) -> Result<()> {
        wire::range(offset, src.len())?;
        while !src.is_empty() {
            let n = chunk(src.len());
            let (head, tail) = src.split_at(n);
            b.transfer(h, self.0, Access::write(space, offset, head)?)
                .await
                .map_err(adapter)?;
            offset += n as u16;
            src = tail;
        }
        Ok(())
    }
}
