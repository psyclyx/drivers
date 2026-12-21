//! SPI messages for full-duplex serial engines.
//!
//! ## Layers
//!
//! [`Spi`] plays the role of Linux's `spi_controller.transfer_one_message`.
//! [`Client`] holds the per-device wiring. [`Cursor`] lets a FIFO adapter
//! queue output ahead of input without a bounce buffer. [`Words`]
//! and [`WordCursor`] extend the interface to 16 and 32 bits.
//!
//! ## Who owns what
//!
//! Clients own no bus handle. The caller lends one adapter and a scatter
//! list for exactly one assertion of chip select. RX and TX buffers are
//! disjoint, including on duplex transfers.
//!
//! ## Lifecycle
//!
//! Attach, reset, configure, stop and recovery belong to the adapter.
//! One message clocks all its transfers in order, MSB first. Adapters
//! must deassert CS on error and reject unsupported settings before I/O.
//!
//! ## Wiring it into a kernel
//!
//! Set a client's CS, clock limit and mode from its firmware node. Use
//! `client.write_read(bus, hal, &header, &mut data, 0xff)` for a read
//! with a command phase and high MOSI on the remaining clocks.
//! [`Select`] optionally holds CS across an external reset pulse.
//! [`external`] adds GPIO chip-select routing with setup and hold delays.

#![no_std]
#![forbid(unsafe_code)]

use core::future::Future;
use hw::{Diag, Sleep};

/// Device name for diagnostics.
pub const DEVICE: &str = "spi";
pub mod external;
mod words;
pub use words::{Word, WordCursor, Words};

/// CPOL and CPHA in the order used by Linux's SPI_MODE_*.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// Idle low, sample the leading edge.
    Mode0,
    /// Idle low, sample the trailing edge.
    Mode1,
    /// Idle high, sample the leading edge.
    Mode2,
    /// Idle high, sample the trailing edge.
    Mode3,
}

impl Mode {
    /// Idle high.
    pub const fn cpol(self) -> bool {
        self as u8 & 2 != 0
    }
    /// Sample trailing edge.
    pub const fn cpha(self) -> bool {
        self as u8 & 1 != 0
    }
}

/// One active-low SPI device. The controller chooses a rate at or below
/// the device's limit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Client {
    /// Chip-select index.
    pub cs: u8,
    /// Maximum SCK rate in Hz.
    pub max_hz: u32,
    /// Clock polarity and phase.
    pub mode: Mode,
}

/// A phase of a message (Linux `spi_transfer`). Buffers count bytes.
/// [`Spi`] clocks eight bits per word. [`Words`] also accepts phases
/// containing whole 16- or 32-bit words.
#[derive(Debug)]
pub enum Transfer<'a> {
    /// Send, discarding the reply.
    Write(&'a [u8]),
    /// Receive, sending `fill` on every byte.
    Read(&'a mut [u8], u8),
    /// Simultaneous output and input of equal lengths.
    Duplex(&'a [u8], &'a mut [u8]),
}

impl Transfer<'_> {
    /// Byte count, or `None` for mismatched buffers.
    pub const fn checked_len(&self) -> Option<usize> {
        match self {
            Self::Write(b) => Some(b.len()),
            Self::Read(b, _) => Some(b.len()),
            Self::Duplex(t, r) if t.len() == r.len() => Some(t.len()),
            Self::Duplex(..) => None,
        }
    }
}

/// Adapter errors retain their own vocabulary. Clients can still
/// distinguish a disconnected adapter from an I/O error.
pub use hw::error::BusError;

/// Controller-side contract. A successful transfer clocks *all* bytes
/// under one CS assertion, including across transfer and FIFO boundaries.
pub trait Spi {
    /// Controller-specific error.
    type Error: BusError;
    /// Execute one SPI message.
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> impl Future<Output = Result<(), Self::Error>>;
}

impl<B: Spi + ?Sized> Spi for &mut B {
    type Error = B::Error;
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).transfer(hal, client, ops)
    }
}

/// Optional clockless chip-select control for boot straps and wakeup.
/// Keep the entire bus exclusively borrowed while asserted. Release the
/// line before the next message, including after cancellation. Adapters
/// reject normal transfers during a hold. Releasing an idle line is safe.
pub trait Select: Spi {
    /// Assert or release one client's CS with SCK idle and no data clocks.
    fn set_cs(
        &mut self,
        h: &(impl Diag + ?Sized),
        client: Client,
        asserted: bool,
    ) -> Result<(), Self::Error>;
}

impl<B: Select + ?Sized> Select for &mut B {
    fn set_cs(
        &mut self,
        h: &(impl Diag + ?Sized),
        client: Client,
        asserted: bool,
    ) -> Result<(), Self::Error> {
        (**self).set_cs(h, client, asserted)
    }
}

impl Client {
    /// Transmit and ignore received bytes.
    pub async fn write<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        bus: &mut B,
        hal: &H,
        data: &[u8],
    ) -> Result<(), B::Error> {
        bus.transfer(hal, self, &mut [Transfer::Write(data)]).await
    }
    /// Receive with fixed output.
    pub async fn read<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        bus: &mut B,
        hal: &H,
        data: &mut [u8],
        fill: u8,
    ) -> Result<(), B::Error> {
        bus.transfer(hal, self, &mut [Transfer::Read(data, fill)])
            .await
    }
    /// Send a header and clock in the reply, without toggling CS.
    pub async fn write_read<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        bus: &mut B,
        hal: &H,
        header: &[u8],
        data: &mut [u8],
        fill: u8,
    ) -> Result<(), B::Error> {
        bus.transfer(
            hal,
            self,
            &mut [Transfer::Write(header), Transfer::Read(data, fill)],
        )
        .await
    }
}

#[derive(Default, Debug)]
struct Position {
    phase: usize,
    offset: usize,
}
impl Position {
    fn next(&mut self, ops: &[Transfer<'_>]) -> Option<(usize, usize)> {
        while let Some(op) = ops.get(self.phase) {
            if self.offset < op.checked_len()? {
                self.offset += 1;
                return Some((self.phase, self.offset - 1));
            }
            self.phase += 1;
            self.offset = 0;
        }
        None
    }
}

/// Two independent cursors over one validated scatter list. Feed the
/// transmit FIFO with [`Self::output`] and account for every received
/// byte with [`Self::input`], even on write-only operations.
#[derive(Debug)]
pub struct Cursor<'a, 'b> {
    ops: &'a mut [Transfer<'b>],
    tx: Position,
    rx: Position,
    total: usize,
    sent: usize,
    got: usize,
}

impl<'a, 'b> Cursor<'a, 'b> {
    /// Check all phases before asserting CS. A message must clock at least one byte.
    pub fn new(ops: &'a mut [Transfer<'b>]) -> Option<Self> {
        Self::aligned(ops, 1)
    }
    fn aligned(ops: &'a mut [Transfer<'b>], width: usize) -> Option<Self> {
        let total = ops.iter().try_fold(0usize, |n, op| {
            let len = op.checked_len()?;
            if !len.is_multiple_of(width) {
                return None;
            }
            n.checked_add(len)
        })?;
        (total != 0).then_some(Self {
            ops,
            tx: Position::default(),
            rx: Position::default(),
            total,
            sent: 0,
            got: 0,
        })
    }
    /// Number of clocks in units of eight bits.
    pub const fn total(&self) -> usize {
        self.total
    }
    /// Number of bytes still to put in the transmit FIFO.
    #[inline]
    pub const fn remaining(&self) -> usize {
        self.total - self.sent
    }
    /// Number of bytes sent without a matching receive yet.
    #[inline]
    pub const fn pending(&self) -> usize {
        self.sent - self.got
    }
    /// All input accounted for.
    #[inline]
    pub const fn complete(&self) -> bool {
        self.got == self.total
    }
    /// Consume one output byte.
    #[inline]
    pub fn output(&mut self) -> Option<u8> {
        let (p, i) = self.tx.next(self.ops)?;
        self.sent += 1;
        Some(match &self.ops[p] {
            Transfer::Write(t) | Transfer::Duplex(t, _) => t[i],
            Transfer::Read(_, v) => *v,
        })
    }
    /// Accept one input byte. Returns false on a surplus byte, without
    /// advancing or touching a caller buffer.
    #[inline]
    pub fn input(&mut self, b: u8) -> bool {
        if self.got == self.sent {
            return false;
        }
        let Some((p, i)) = self.rx.next(self.ops) else {
            return false;
        };
        if let Transfer::Read(r, _) | Transfer::Duplex(_, r) = &mut self.ops[p] {
            r[i] = b;
        }
        self.got += 1;
        true
    }
}

#[cfg(kani)]
mod proofs;
