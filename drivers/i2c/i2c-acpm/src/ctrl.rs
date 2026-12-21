//! ACPM register protocol and virtual I²C adapter.
use crate::{
    Error, Fault, Invalid, Result, Unsupported,
    error::bus,
    wire::{self, BULK, Function},
};
use hw::{Diag, Sleep};
use i2c::{Adapter, Addr, Buf, Func, I2c, Msg};
use ipc::Rpc;

/// Speedy routing independent of the ACPM service channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Four-bit peripheral bus selector.
    pub channel: u8,
}
/// One PMIC bus. Can own an endpoint or borrow it.
pub struct Controller<B> {
    endpoint: B,
    channel: u8,
}
fn millis(h: &(impl Sleep + ?Sized)) -> u32 {
    (h.now().as_nanos() / 1_000_000) as u32
}
impl<B: Rpc<4>> Controller<B> {
    /// Validate routing without issuing a command.
    pub fn new(endpoint: B, cfg: Config) -> Result<Self> {
        wire::route(cfg.channel, 0, 0)?;
        Ok(Self {
            endpoint,
            channel: cfg.channel,
        })
    }
    /// Return the firmware endpoint.
    #[must_use]
    pub fn into_inner(self) -> B {
        self.endpoint
    }
    fn route(&self, addr: Addr, reg: u8) -> Result<u32> {
        let bank = addr.seven_bit().ok_or(Error::Invalid(Invalid::Selector))?;
        wire::route(self.channel, bank, reg)
    }
    async fn command<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: [u32; 4],
    ) -> Result<[u32; 4]> {
        let reply = self.endpoint.call(h, cmd).await.map_err(bus)?;
        let status = (reply[1] >> 24) as u8;
        if status != 0 {
            return Err(Error::Device(Fault::Status(status)));
        }
        Ok(reply)
    }
    /// Read a consecutive byte range. A failed transfer can leave a valid prefix.
    pub async fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        addr: Addr,
        reg: u8,
        data: &mut [u8],
    ) -> Result<()> {
        wire::check(reg, data.len())?;
        let base = self.route(addr, reg)?;
        if data.len() == 1 {
            let reply = self
                .command(h, wire::single(base, Function::Read, 0, 0, millis(h)))
                .await?;
            data[0] = (reply[1] >> 8) as u8;
        } else {
            for (index, chunk) in data.chunks_mut(BULK).enumerate() {
                let route = base + (index * BULK) as u32;
                let cmd = [
                    route,
                    Function::BulkRead as u32 | ((chunk.len() as u32) << 8),
                    0,
                    0,
                ];
                let reply = self.command(h, cmd).await?;
                let bytes = [reply[2], reply[3]];
                for (i, d) in chunk.iter_mut().enumerate() {
                    *d = (bytes[i / 4] >> ((i % 4) * 8)) as u8;
                }
            }
        }
        Ok(())
    }
    /// Write a consecutive range. Earlier chunks remain committed on failure.
    pub async fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        addr: Addr,
        reg: u8,
        data: &[u8],
    ) -> Result<()> {
        wire::check(reg, data.len())?;
        let base = self.route(addr, reg)?;
        if data.len() == 1 {
            self.command(
                h,
                wire::single(base, Function::Write, data[0], 0, millis(h)),
            )
            .await?;
        } else {
            for (index, chunk) in data.chunks(BULK).enumerate() {
                let route = base + (index * BULK) as u32;
                let values = wire::payload(chunk)?;
                self.command(
                    h,
                    [
                        route,
                        Function::BulkWrite as u32 | ((chunk.len() as u32) << 8),
                        values[0],
                        values[1],
                    ],
                )
                .await?;
            }
        }
        Ok(())
    }
    /// One masked operation, serialized by firmware with its own clients.
    pub async fn update<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        addr: Addr,
        reg: u8,
        mask: u8,
        bits: u8,
    ) -> Result<()> {
        let route = self.route(addr, reg)?;
        self.command(
            h,
            wire::single(route, Function::Update, bits, mask, millis(h)),
        )
        .await?;
        Ok(())
    }
}
impl<B: Rpc<4>> Adapter for Controller<B> {
    type Error = Error;
    fn functionality(&self) -> Func {
        Func::I2C | Func::SMBUS_BYTE_DATA | Func::SMBUS_WORD_DATA | Func::SMBUS_I2C_BLOCK
    }
}
impl<B: Rpc<4>> I2c for Controller<B> {
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msgs: &mut [Msg<'_>],
    ) -> Result<()> {
        let bad = Error::Unsupported(Unsupported::Message);
        if msgs.iter().any(|m| !m.flags.is_empty()) {
            return Err(bad);
        }
        match msgs {
            [m] => match &m.buf {
                Buf::Write([reg, data @ ..]) => self.write(h, m.addr, *reg, data).await,
                _ => Err(bad),
            },
            [index, value] if index.addr == value.addr => match (&index.buf, &mut value.buf) {
                (Buf::Write([reg]), Buf::Read(data)) => self.read(h, index.addr, *reg, data).await,
                _ => Err(bad),
            },
            _ => Err(bad),
        }
    }
    #[inline]
    async fn write_masked8<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        addr: Addr,
        reg: u8,
        mask: u8,
        bits: u8,
    ) -> Result<()> {
        self.update(h, addr, reg, mask, bits).await
    }
}
