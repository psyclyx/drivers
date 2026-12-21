//! DMAengine slave configuration for Qualcomm's general purpose
//! interface. A serial operation uses two channels, one event ring and
//! a shared serial engine. linux: include/linux/dma/qcom-gpi-dma.h,
//! include/linux/msm_gpi.h, i2c-msm-geni.c and spi-msm-geni.c.
//!
//! Callers own mappings and cache maintenance for payloads. The GPI
//! provider handles descriptors, synchronization and interrupt state.
use core::future::Future;
use hw::{Barrier, Hal, Segment, error::BusError};
/// Serial engine protocol number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Protocol {
    /// SPI.
    Spi = 1,
    /// UART.
    Uart = 2,
    /// Two-wire controller.
    I2c = 3,
}

/// Selected clock table index and divider.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clock {
    /// Source index.
    pub index: u8,
    /// Division ratio.
    pub divider: u16,
}

/// I²C timing and target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct I2c {
    /// Unshifted seven-bit target.
    pub address: u8,
    /// SCL low count.
    pub low: u8,
    /// SCL high count.
    pub high: u8,
    /// Cycle count.
    pub cycle: u8,
    /// Idle delay.
    pub delay: u16,
    /// Noise rejection.
    pub noise: u16,
    /// Next message uses a repeated START.
    pub stretch: bool,
}

/// SPI target and format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Spi {
    /// Chip select.
    pub select: u8,
    /// Bits per word, 4 to 32.
    pub bits: u8,
    /// Idle high.
    pub cpol: bool,
    /// Sample on the trailing edge.
    pub cpha: bool,
    /// Internal loopback.
    pub loopback: bool,
    /// High-active select.
    pub active_high: bool,
    /// Retain select for a following transaction.
    pub fragment: bool,
    /// Inter-transfer delay.
    pub delay: u16,
    /// Select to clock delay.
    pub setup: u8,
    /// Inter-word delay.
    pub gap: u8,
}

/// UART firmware command and line fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Uart {
    /// Firmware opcode.
    pub command: u8,
    /// Character length field.
    pub size: u8,
    /// Stop-bit encoding.
    pub stops: u8,
    /// Parity encoding.
    pub parity: u8,
    /// UART mode bits.
    pub flags: u8,
    /// Optional hunt character.
    pub hunt: Option<u8>,
    /// Stale timeout in input clock ticks.
    pub stale: u32,
    /// Ready-for-receive threshold.
    pub rfr: u8,
}

/// Protocol-specific command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// SPI transmit, receive or exchange.
    Spi(Spi),
    /// Single I²C message.
    I2c(I2c),
    /// UART operation.
    Uart(Uart),
}

impl Operation {
    /// Protocol needed for this operation.
    pub const fn protocol(self) -> Protocol {
        match self {
            Self::I2c(_) => Protocol::I2c,
            Self::Spi(_) => Protocol::Spi,
            Self::Uart(_) => Protocol::Uart,
        }
    }
}
/// Up to eight bytes copied into the command descriptor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Inline {
    bytes: [u8; 8],
    len: u8,
}
impl Inline {
    /// Reject empty and oversize payloads.
    #[inline]
    #[must_use]
    pub fn new(data: &[u8]) -> Option<Self> {
        if !(1..=8).contains(&data.len()) {
            return None;
        }
        let mut bytes = [0; 8];
        bytes[..data.len()].copy_from_slice(data);
        Some(Self {
            bytes,
            len: data.len() as u8,
        })
    }
    /// Little-endian descriptor contents and valid byte count.
    #[inline]
    #[must_use]
    pub const fn parts(self) -> (u64, u8) {
        (u64::from_le_bytes(self.bytes), self.len)
    }
}
/// Transmit source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tx {
    /// Device-visible mapping.
    Buffer(Segment),
    /// Immediate data.
    Immediate(Inline),
}

impl Tx {
    /// Transfer length.
    #[inline]
    #[must_use]
    pub const fn bytes(self) -> u32 {
        match self {
            Self::Buffer(s) => s.len,
            Self::Immediate(i) => i.len as u32,
        }
    }
}
/// One transaction, including its serial parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transfer {
    /// Selected parent.
    pub clock: Clock,
    /// Format and target.
    pub operation: Operation,
    /// Transmit side.
    pub tx: Option<Tx>,
    /// Receive side.
    pub rx: Option<Segment>,
}

/// Atomic submission to a transmit/receive pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    /// Acquire shared sequencer ownership.
    Lock,
    /// Configure and execute one command.
    Transfer(Transfer),
    /// Release shared sequencer ownership.
    Unlock,
}

/// Asynchronous QUP event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Notification {
    /// Source ring.
    pub channel: u8,
    /// Serial engine interrupt bits.
    pub status: u32,
    /// Device timestamp.
    pub timestamp: u32,
    /// Firmware byte count.
    pub count: u32,
}

/// Completed transaction.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Completion {
    /// Bytes transmitted.
    pub tx: u32,
    /// Bytes received.
    pub rx: u32,
    /// Firmware transfer status.
    pub status: u16,
    /// Unexpected error event.
    pub unexpected: bool,
}

/// One event consumed or queue idle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Progress {
    /// No terminal event yet.
    Pending,
    /// Unsolicited serial status.
    Notify(Notification),
    /// Terminal event.
    Done(Completion),
}

/// One paired DMA engine, exclusively assigned to a serial controller.
/// Serialize submissions through the matching terminal completion.
/// On cancellation or hardware error keep all payload memory pinned
/// until a successful stop.
pub trait Engine {
    /// Provider failure vocabulary.
    type Error: BusError;
    /// Protocol this channel pair is configured to execute.
    fn protocol(&self) -> Protocol;
    /// Acquire the channels and event ring.
    fn start<H: Hal + ?Sized>(&mut self, h: &H) -> impl Future<Output = Result<(), Self::Error>>;
    /// Submit synchronously. No references are retained.
    fn submit<B: Barrier + ?Sized>(&mut self, b: &B, req: Request) -> Result<(), Self::Error>;
    /// Consume at most one event. After Done the caller may reclaim the payload.
    fn poll<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Progress, Self::Error>;
    /// Halt both channels and wait for DMA to stop.
    fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> impl Future<Output = Result<(), Self::Error>>;
}
impl<E: Engine + ?Sized> Engine for &mut E {
    type Error = E::Error;
    fn protocol(&self) -> Protocol {
        (**self).protocol()
    }
    async fn start<H: Hal + ?Sized>(&mut self, h: &H) -> Result<(), Self::Error> {
        (**self).start(h).await
    }
    fn submit<B: Barrier + ?Sized>(&mut self, b: &B, req: Request) -> Result<(), Self::Error> {
        (**self).submit(b, req)
    }
    fn poll<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Progress, Self::Error> {
        (**self).poll(b)
    }
    async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<(), Self::Error> {
        (**self).stop(h).await
    }
}
