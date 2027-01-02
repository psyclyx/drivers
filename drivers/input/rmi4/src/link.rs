//! Registers over the SMBus (`rmi_smbus.c`).

use hw::{Diag, Sleep, log};
use i2c::{Client, Func, Smbus};

use crate::error::{Result, Unsupported, from_bus};
use crate::wire::map::{Entry, MAX_COUNT, TABLE, Table, VERSION};

/// The pad's address and what its mapping table has. Holds no reference to
/// the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Link {
    client: Client,
    table: Table,
}

impl Link {
    /// To the pad at `client`.
    #[must_use]
    pub fn new(client: Client) -> Self {
        Self {
            client,
            table: Table::default(),
        }
    }
    /// The client (address).
    #[must_use]
    pub const fn client(&self) -> Client {
        self.client
    }
    /// The pad has restarted: its mapping table is empty.
    pub fn forget(&mut self) {
        self.table.clear();
    }
    /// The protocol version; reading it is also what makes the pad speak
    /// SMBus. (linux: `rmi_smb_enable_smbus_mode`)
    pub async fn version<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
    ) -> Result<u8, B::Error> {
        let need = Func::SMBUS_READ_BLOCK_DATA | Func::SMBUS_HOST_NOTIFY;
        if !bus.functionality().contains(need) {
            return Err(Unsupported::Adapter.into());
        }
        let v = self.client.read_byte_data(bus, hal, VERSION).await;
        let v = v.map_err(from_bus)?.wrapping_add(1);
        log!(hal, Debug, "SMBus protocol version {v}");
        if !matches!(v, 2 | 3) {
            return Err(Unsupported::Version(v).into());
        }
        Ok(v)
    }
    /// A command code for `count` registers from `address`, which may cost a
    /// write to the pad's table.
    async fn command<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        address: u16,
        count: u8,
        write: bool,
    ) -> Result<u8, B::Error> {
        if let Some(i) = self.table.find(address, count, write) {
            return Ok(i);
        }
        let i = self.table.take_next();
        let e = Entry::new(address, count, write);
        self.client
            .write_block_data(bus, hal, TABLE + i, &e.encode())
            .await
            .map_err(from_bus)?;
        self.table.set(i, e);
        Ok(i)
    }
    /// Read registers from `address` on. What the pad leaves out reads as 0.
    /// (linux: `rmi_smb_read_block`)
    pub async fn read<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        address: u16,
        out: &mut [u8],
    ) -> Result<(), B::Error> {
        let mut at = address;
        for part in out.chunks_mut(MAX_COUNT) {
            let n = part.len();
            let code = self.command(bus, hal, at, n as u8, false).await?;
            let mut all = [0; MAX_COUNT];
            let r = self.client.read_block_data(bus, hal, code, &mut all).await;
            r.map_err(from_bus)?;
            part.copy_from_slice(&all[..n]);
            at = at.wrapping_add(n as u16);
        }
        Ok(())
    }
    /// Read one register.
    pub async fn read8<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        address: u16,
    ) -> Result<u8, B::Error> {
        let mut b = [0];
        self.read(bus, hal, address, &mut b).await?;
        Ok(b[0])
    }
    /// Write registers from `address` on. (linux: `rmi_smb_write_block`)
    pub async fn write<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        address: u16,
        bytes: &[u8],
    ) -> Result<(), B::Error> {
        let mut at = address;
        for part in bytes.chunks(MAX_COUNT) {
            let code = self.command(bus, hal, at, part.len() as u8, true).await?;
            let r = self.client.write_block_data(bus, hal, code, part).await;
            r.map_err(from_bus)?;
            at = at.wrapping_add(part.len() as u16);
        }
        Ok(())
    }
}
