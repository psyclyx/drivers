//! Bidirectional 8N1 serial ports and incremental PIO.
//!
//! ## Layers
//!
//! [`Uart`] corresponds to a Linux serdev controller. [`Line`] describes
//! the serial line. [`Transfer`] retains a byte cursor across partial I/O,
//! cancellation and timeouts. Packet framing belongs to clients.
//!
//! ## Who owns what
//!
//! The host brings up the port, muxes pins and provisions its clocks.
//! A client borrows the active port and supplies every byte buffer.
//! [`Uart::set_line`] drains outstanding output before a change. The
//! peer must be quiet while baud changes, since the adapter may need to
//! restart its receiver.
//!
//! ## Concurrency contract
//!
//! Use one owner per port. A hardware IRQ may acknowledge status in
//! parallel if the adapter supports it. The owner must service both
//! directions, including while waiting for peer flow control.
//!
//! ## Lifecycle
//!
//! Configure the running port, use synchronous partial reads and writes,
//! then [`drain`] before detaching. Only resume a cancelled transfer when
//! the port and peer have retained their state. An adapter error can
//! mean that a prefix already left the port. Follow that adapter's
//! recovery procedure before retrying.
//!
//! ## Wiring it into a kernel
//!
//! Use [`Transfer::finish`] for finite setup messages, and call
//! [`Uart::write`] and [`Uart::read`] from a poll loop during steady
//! traffic. Sleep is only needed on the control path.
//!
//! linux: `include/linux/serdev.h` and `drivers/tty/serdev/core.c`,
//! serdev_device_write, serdev_device_wait_until_sent and serdev_device_set_rts.
#![no_std]
#![forbid(unsafe_code)]
use core::{future::Future, time::Duration};
use hw::{Bound, Diag, Kind, Sleep, error::BusError, wait};

#[cfg(kani)]
mod proofs;

/// Diagnostic label.
pub const DEVICE: &str = "uart";

hw::errors! {
    /// Bounded operations.
    pub enum Wait {
        /// Receive an exact number of characters.
        Read => "serial input",
        /// Transfer all bytes to the transmitter.
        Write => "serial FIFO space",
        /// Shift out the last stop bit.
        Drain => "serial transmitter idle",
    }
    /// Failed serial operations.
    pub enum Fault {
        /// Adapter error, preserving its class.
        Port(Kind) => "serial adapter failed ({:?})",
        /// A driver returned more bytes than requested.
        Count => "serial adapter byte count",
    }
}

/// Automatic handshake, or ignore CTS and drive RTS manually.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Flow {
    /// Allow the FIFOs to negotiate in both directions.
    RtsCts,
    /// Clear RTS to hold back the peer, e.g. across a baud change.
    Hold,
    /// Assert RTS unconditionally.
    Ready,
}
/// Eight data bits, no parity, one stop bit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Line {
    /// Desired symbols per second. Zero is invalid.
    pub baud: u32,
    /// Receive readiness and CTS handling.
    pub flow: Flow,
}
impl Line {
    /// Construct a line request. The adapter checks the hardware range.
    pub const fn new(baud: u32, flow: Flow) -> Self {
        Self { baud, flow }
    }

    /// Check a selected rate against the request, in parts per million.
    /// Reject zero on either side.
    #[must_use]
    pub const fn accepts(self, actual: u32, ppm: u32) -> bool {
        self.baud != 0
            && actual != 0
            && (self.baud.abs_diff(actual) as u64) * 1_000_000 <= (self.baud as u64) * (ppm as u64)
    }

    /// Minimum ideal wire time rounded up to a nanosecond, including
    /// start and stop bits. Flow control and FIFO stalls can extend it.
    #[must_use]
    pub const fn duration(self, bytes: u32) -> Option<Duration> {
        if self.baud == 0 {
            return None;
        }
        let bits = bytes as u64 * 10;
        let baud = self.baud as u64;
        let nanos = ((bits % baud) * 1_000_000_000).div_ceil(baud);
        Some(Duration::new(bits / baud, nanos as u32))
    }
}

/// One running serial port. Byte operations never sleep. A zero-byte
/// result denotes backpressure or an empty input FIFO. A successful
/// count never exceeds the supplied buffer.
pub trait Uart {
    /// Detailed failure type kept by the adapter.
    type Error: BusError;
    /// Drain output and program the line, including manual RTS.
    /// An interrupted change may require restarting the controller.
    fn set_line<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        line: Line,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// Queue a prefix, returning the accepted length.
    fn write(&mut self, src: &[u8]) -> core::result::Result<usize, Self::Error>;
    /// Consume a prefix, returning the number of initialized bytes.
    fn read(&mut self, dst: &mut [u8]) -> core::result::Result<usize, Self::Error>;
    /// Both FIFO and shifter empty.
    fn tx_idle(&mut self) -> core::result::Result<bool, Self::Error>;
}

impl<P: Uart + ?Sized> Uart for &mut P {
    type Error = P::Error;
    fn set_line<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        line: Line,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>> {
        (**self).set_line(h, line)
    }
    #[inline]
    fn write(&mut self, src: &[u8]) -> core::result::Result<usize, Self::Error> {
        (**self).write(src)
    }
    #[inline]
    fn read(&mut self, dst: &mut [u8]) -> core::result::Result<usize, Self::Error> {
        (**self).read(dst)
    }
    #[inline]
    fn tx_idle(&mut self) -> core::result::Result<bool, Self::Error> {
        (**self).tx_idle()
    }
}

fn port(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        other => Fault::Port(other).into(),
    }
}

/// Wait for the shift register and FIFO to empty.
pub async fn drain<P: Uart + ?Sized, H: Sleep + Diag + ?Sized>(
    p: &mut P,
    h: &H,
    bound: Bound,
) -> Result<()> {
    wait::until(h, Wait::Drain, bound, || match p.tx_idle() {
        Ok(false) => None,
        Ok(true) => Some(Ok(())),
        Err(e) => Some(Err(port(e))),
    })
    .await?
}

enum Buffer<'a> {
    Write(&'a [u8]),
    Read(&'a mut [u8]),
}

/// Resumable cursor for finite transfers. Completion of a write means
/// every byte was accepted. Call [`drain`] for physical completion.
pub struct Transfer<'a> {
    buf: Buffer<'a>,
    done: usize,
}
impl<'a> Transfer<'a> {
    /// Start at the first byte of `src`.
    pub const fn write(src: &'a [u8]) -> Self {
        Self {
            buf: Buffer::Write(src),
            done: 0,
        }
    }
    /// Fill the entire destination, retaining any prefix across retries.
    pub const fn read(dst: &'a mut [u8]) -> Self {
        Self {
            buf: Buffer::Read(dst),
            done: 0,
        }
    }
    /// Length of the committed prefix.
    pub const fn transferred(&self) -> usize {
        self.done
    }
    /// Byte count still outstanding.
    pub const fn remaining(&self) -> usize {
        let total = match &self.buf {
            Buffer::Write(src) => src.len(),
            Buffer::Read(dst) => dst.len(),
        };
        total - self.done
    }
    /// Make at most one port call. Returns true once complete.
    #[inline]
    pub fn poll<P: Uart + ?Sized>(&mut self, p: &mut P) -> Result<bool> {
        let left = self.remaining();
        if left == 0 {
            return Ok(true);
        }
        let n = match &mut self.buf {
            Buffer::Write(src) => p.write(&src[self.done..]),
            Buffer::Read(dst) => p.read(&mut dst[self.done..]),
        }
        .map_err(port)?;
        if n > left {
            return Err(Fault::Count.into());
        }
        self.done += n;
        Ok(n == left)
    }
    /// Resume from the committed prefix under a fresh deadline.
    pub async fn finish<P: Uart + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        bound: Bound,
    ) -> Result<()> {
        let label = match self.buf {
            Buffer::Write(_) => Wait::Write,
            Buffer::Read(_) => Wait::Read,
        };
        wait::until(h, label, bound, || match self.poll(p) {
            Ok(false) => None,
            Ok(true) => Some(Ok(())),
            Err(e) => Some(Err(e)),
        })
        .await?
    }
}
