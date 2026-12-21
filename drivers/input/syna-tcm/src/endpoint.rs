//! One TouchComm header or continuation per physical transfer.
//! linux: synaptics_tcm_i2c.c, synaptics_tcm_spi.c.
use crate::{Error, Fault, Invalid, Result, error::bus};
use core::{future::Future, time::Duration};
use hw::{
    Bound, Diag, Sleep,
    time::{ms, us},
    wait::delay,
};
use i2c::{BusError, ErrorKind, I2c};
use spi::{Spi, Transfer};
/// Transfer and command bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Application startup.
    pub application: Bound,
    /// Deadline and pacing between response polls.
    pub response: Bound,
    /// Delay between a v1 command and header.
    pub v1: Duration,
    /// Delay between a v2 write and read.
    pub v2: Duration,
    /// Delay after a retryable I²C failure.
    pub retry: Duration,
    /// Pacing of v1 continuation writes.
    pub continuation: Duration,
}
impl Timeouts {
    /// One-shot sensor report deadline from the Google touch interface.
    pub const SENSOR: Bound = Bound::new(ms(500), ms(5));
    /// Firmware mode transition polling delay in TouchComm.
    pub const SWITCH: Duration = ms(200);
    /// Software reset polling delay when there is no board override.
    pub const RESET: Duration = ms(200);
    /// SPI defaults from the TouchComm core.
    pub const LINUX: Self = Self {
        application: Bound::new(ms(1000), ms(20)),
        response: Bound::new(ms(500), ms(5)),
        v1: ms(5),
        v2: us(50),
        retry: ms(20),
        continuation: us(500),
    };
    /// synaptics_tcm_core.c uses a three second response deadline.
    pub const I2C: Self = Self {
        response: Bound::new(ms(3000), ms(5)),
        ..Self::LINUX
    };
}
/// Additional attempts after an initial transmission.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Retryable I²C failures.
    pub i2c: u8,
    /// Sequence mismatch, CRC failure or firmware retry on v2.
    pub response: u8,
}
impl Retries {
    /// Ten maximum I²C attempts and four v2 protocol attempts.
    pub const LINUX: Self = Self {
        i2c: 9,
        response: 3,
    };
}
/// Optional v1 object layout programmed before reading back the active layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// Retain firmware selection.
    Firmware,
    /// Four-bit ID and classification, then twelve-bit X and Y.
    Extended {
        /// Prepend an eight-bit double-tap gesture.
        gesture: bool,
    },
}
/// Discovery and transfer policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Deadlines and delays.
    pub timeouts: Timeouts,
    /// Retry bounds.
    pub retries: Retries,
    /// Touch configuration policy.
    pub format: Format,
}
impl Config {
    /// Default SPI behavior.
    pub const SPI: Self = Self {
        timeouts: Timeouts::LINUX,
        retries: Retries::LINUX,
        format: Format::Firmware,
    };
    /// Legacy I²C behavior, with the firmware's current object layout.
    pub const I2C: Self = Self {
        timeouts: Timeouts::I2C,
        ..Self::SPI
    };
}
/// Half-duplex operations, preserving the physical transaction boundary.
/// Single packets may use separate header, body and trailer slices.
pub trait Endpoint<B: ?Sized> {
    /// Native TCM v1 with the pending identify report on startup.
    const LEGACY: bool;
    /// Largest contiguous packet, including any protocol overhead.
    fn capacity(&self) -> usize;
    /// Read one packet without deasserting CS or issuing a repeated start.
    fn receive<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        parts: [&mut [u8]; 3],
        cfg: &Config,
    ) -> impl Future<Output = Result<()>>;
    /// Send a command or continuation packet.
    fn send<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        parts: [&[u8]; 3],
        cfg: &Config,
    ) -> impl Future<Output = Result<()>>;
}
impl<B: Spi + ?Sized> Endpoint<B> for spi::Client {
    const LEGACY: bool = false;
    fn capacity(&self) -> usize {
        crate::ctrl::SCRATCH
    }
    async fn receive<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        [head, body, end]: [&mut [u8]; 3],
        _: &Config,
    ) -> Result<()> {
        b.transfer(
            h,
            *self,
            &mut [
                Transfer::Read(head, 255),
                Transfer::Read(body, 255),
                Transfer::Read(end, 255),
            ],
        )
        .await
        .map_err(bus)
    }
    async fn send<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        [head, body, end]: [&[u8]; 3],
        _: &Config,
    ) -> Result<()> {
        b.transfer(
            h,
            *self,
            &mut [
                Transfer::Write(head),
                Transfer::Write(body),
                Transfer::Write(end),
            ],
        )
        .await
        .map_err(bus)
    }
}
/// I²C has no scatter/gather within a single message. The caller
/// supplies a small reusable contiguous packet buffer. The driver
/// divides larger v1 reads and writes at this boundary.
pub struct I2cEndpoint<'a> {
    client: i2c::Client,
    packet: &'a mut [u8],
}
impl<'a> I2cEndpoint<'a> {
    /// At least four bytes are needed for the first v1 header.
    pub fn new(client: i2c::Client, packet: &'a mut [u8]) -> Result<Self> {
        if packet.len() < 4 {
            return Err(Invalid::Buffer.into());
        }
        Ok(Self { client, packet })
    }
    async fn exchange<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        read: bool,
        n: usize,
        cfg: &Config,
    ) -> Result<()> {
        let data = self.packet.get_mut(..n).ok_or(Invalid::Buffer)?;
        let mut remaining = cfg.retries.i2c;
        loop {
            let result = if read {
                self.client.recv(b, h, data).await
            } else {
                self.client.send(b, h, data).await
            };
            let Err(error) = result else {
                return Ok(());
            };
            let kind = error.bus_kind();
            match kind {
                ErrorKind::Gone => return Err(Error::Gone),
                ErrorKind::ArbitrationLost | ErrorKind::NoAck | ErrorKind::Busy
                    if remaining != 0 =>
                {
                    remaining -= 1;
                    delay(h, cfg.timeouts.retry).await;
                }
                _ => return Err(Fault::I2c(kind).into()),
            }
        }
    }
}
fn packet_size(lengths: [usize; 3]) -> Result<usize> {
    lengths
        .into_iter()
        .try_fold(0_usize, usize::checked_add)
        .ok_or_else(|| Invalid::Buffer.into())
}
impl<B: I2c + ?Sized> Endpoint<B> for I2cEndpoint<'_> {
    const LEGACY: bool = true;
    fn capacity(&self) -> usize {
        self.packet.len().min(crate::ctrl::SCRATCH)
    }
    async fn receive<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        parts: [&mut [u8]; 3],
        cfg: &Config,
    ) -> Result<()> {
        let n = packet_size(parts.each_ref().map(|p| p.len()))?;
        self.exchange(b, h, true, n, cfg).await?;
        let mut at = 0;
        for p in parts {
            p.copy_from_slice(&self.packet[at..at + p.len()]);
            at += p.len();
        }
        Ok(())
    }
    async fn send<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        parts: [&[u8]; 3],
        cfg: &Config,
    ) -> Result<()> {
        let n = packet_size(parts.map(<[u8]>::len))?;
        if n > self.packet.len() {
            return Err(Invalid::Buffer.into());
        }
        let mut at = 0;
        for p in parts {
            self.packet[at..at + p.len()].copy_from_slice(p);
            at += p.len();
        }
        self.exchange(b, h, false, n, cfg).await
    }
}
