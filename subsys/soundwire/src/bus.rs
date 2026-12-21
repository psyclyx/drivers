//! SoundWire register and data path contracts. linux:
//! drivers/soundwire/bus.c sdw_transfer, sdw_update and sdw_handle_slave_status.
use crate::{Address, Alert, Id, Number, Schedule, wire};
use hw::{Diag, Sleep};

/// Classify an adapter's own error without erasing its details.
pub use hw::error::BusError;

/// Direct, single-byte peripheral register transactions.
pub trait Bus {
    /// Adapter error.
    type Error: BusError;
    /// Enumeration identity, stable for the duration of a transaction.
    /// A new value invalidates cached unicast assignments. Signal resets
    /// explicitly when replacing a manager or using one without generation
    /// support. A device detach within one enumeration is independent.
    fn generation(&self) -> Option<u64> {
        None
    }
    /// Identity of this particular unicast assignment. Managers which
    /// observe hotplug can retire one number independently. The default
    /// propagates [Self::generation]. Process detach notifications first,
    /// and invalidate cached numbers explicitly if changes can be missed.
    fn assignment(&self, _number: Number) -> Option<u64> {
        self.generation()
    }
    /// Read a register at the given unicast address.
    fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        device: Number,
        reg: u16,
    ) -> impl Future<Output = Result<u8, Self::Error>>;
    /// Write a register and propagate any transport error.
    fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        device: Number,
        reg: u16,
        value: u8,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}
impl<B: Bus + ?Sized> Bus for &mut B {
    type Error = B::Error;
    fn generation(&self) -> Option<u64> {
        (**self).generation()
    }
    fn assignment(&self, number: Number) -> Option<u64> {
        (**self).assignment(number)
    }
    fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        device: Number,
        reg: u16,
    ) -> impl Future<Output = Result<u8, Self::Error>> {
        (**self).read(h, device, reg)
    }
    fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        device: Number,
        reg: u16,
        value: u8,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).write(h, device, reg, value)
    }
}
/// A manager schedules the whole link, including the peripheral ports.
pub trait Manager: Bus {
    /// Replace the complete active schedule with a synchronized bank
    /// switch. The manager may reject unsupported clock or port geometry.
    fn configure<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        schedule: Schedule<'_>,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}
impl<B: Manager + ?Sized> Manager for &mut B {
    fn configure<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        schedule: Schedule<'_>,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).configure(h, schedule)
    }
}

/// A bound unicast device. Refresh after re-enumeration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Client(pub Number);
impl Client {
    /// Single-byte read.
    pub async fn read<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        reg: u16,
    ) -> Result<u8, B::Error> {
        b.read(h, self.0, reg).await
    }
    /// Single-byte write.
    pub async fn write<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        reg: u16,
        value: u8,
    ) -> Result<(), B::Error> {
        b.write(h, self.0, reg, value).await
    }
    /// Read, modify, and write if any masked bit changed. Return the
    /// new register value. Use only on ordinary read/write registers.
    pub async fn update<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        reg: u16,
        mask: u8,
        value: u8,
    ) -> Result<u8, B::Error> {
        let old = self.read(b, h, reg).await?;
        let new = (old & !mask) | (value & mask);
        if old != new {
            self.write(b, h, reg, new).await?;
        }
        Ok(new)
    }
    /// Program PAGE1 and PAGE2. After a cancelled page operation,
    /// restore both selectors to zero before issuing raw paged accesses.
    pub async fn select<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        page: [u8; 2],
    ) -> Result<(), B::Error> {
        self.write(b, h, wire::PAGE1, page[0]).await?;
        self.write(b, h, wire::PAGE2, page[1]).await
    }
    /// Read or write an extended address. Reset the page even when a
    /// transaction fails. A successful write returns the byte written.
    pub async fn transfer<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        addr: Address,
        write: Option<u8>,
    ) -> Result<u8, B::Error> {
        let result = async {
            if let Some(page) = addr.page() {
                self.select(b, h, page).await?;
            }
            if let Some(value) = write {
                self.write(b, h, addr.reg(), value).await?;
                Ok(value)
            } else {
                self.read(b, h, addr.reg()).await
            }
        }
        .await;
        if addr.page().is_some() {
            let restored = self.select(b, h, [0, 0]).await;
            if result.is_ok() {
                restored?;
            }
        }
        result
    }
    /// Read the peripheral ID registers in order.
    pub async fn identify<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
    ) -> Result<Id, B::Error> {
        let mut identity = [0; 6];
        for (i, v) in identity.iter_mut().enumerate() {
            *v = self.read(b, h, wire::DEVICE_ID + i as u16).await?;
        }
        Ok(Id::decode(identity))
    }
    /// Read only the cascades signaled by the peripheral. Acknowledge
    /// each enabled cause after handling it.
    pub async fn alert<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
    ) -> Result<Alert, B::Error> {
        let first = self.read(b, h, wire::INT1).await?;
        let second = if first & 0x80 == 0 {
            0
        } else {
            self.read(b, h, wire::INT2).await?
        };
        let third = if second & 0x80 == 0 {
            0
        } else {
            self.read(b, h, wire::INT3).await?
        };
        Ok(Alert::decode(first, second, third))
    }
    /// Clear only the asserted SCP causes. Each data port has a separate
    /// interrupt status and clear register.
    pub async fn acknowledge<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        alert: Alert,
    ) -> Result<(), B::Error> {
        if alert.causes & 7 != 0 {
            self.write(b, h, wire::INT1, alert.causes & 7).await?;
        }
        Ok(())
    }
}
