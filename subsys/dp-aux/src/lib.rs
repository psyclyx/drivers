//! DisplayPort native AUX and DPCD windows.
//!
//! ## Layers
//!
//! [`Aux`] is the single-command adapter. [`Window`] turns a
//! contiguous range or repeated FIFO address into validated native
//! requests. The wire encoding belongs to `dp::aux`.
//!
//! ## Who owns what
//!
//! The adapter owns timeouts, AUX DEFER handling, power, hotplug and
//! the physical wire. It supplies a bounded completion for each message.
//! Clients borrow the bus exclusively and lend their byte slices.
//!
//! ## Concurrency contract
//!
//! Serialize AUX with I²C-over-AUX and HPD work. A cancelled operation
//! may have changed the receiver. The adapter must drain any pending
//! command before touching the engine again. The client must reconcile
//! an interrupted transaction before replaying it.
//!
//! ## Lifecycle
//!
//! Acquire a live adapter after connector assignment, perform native
//! transactions and release it before powering the link down. There
//! is no separate bus registration or background polling.
//!
//! ## Wiring it into a kernel
//!
//! Pass a running source and HAL to [`Window::read`] or [`Window::write`].
//! Forward the adapter error and its [`Error::confirmed`] prefix to the
//! client. For EDID use the source's `i2c::I2c` adapter instead.
//!
//! linux: `drm_dp_helper.c` drm_dp_dpcd_read, drm_dp_dpcd_write and
//! `hdcp/samsung/auth13.c` read_ksv_list.
#![no_std]
#![forbid(unsafe_code)]
#[cfg(kani)]
mod proofs;
use core::{future::Future, ops::Range};
use dp::aux::{Command, LAST_DPCD, MAX_PAYLOAD, Request};
use hw::{Diag, Kind, Sleep, error::BusError};

/// Diagnostic component name.
pub const DEVICE: &str = "dp-aux";

/// A failed multi-command transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    /// Bad length, FIFO width or address span detected before I/O.
    Invalid(dp::Error),
    /// A command failed. The receiver may have acted on that command.
    Transport {
        /// Bytes completed by preceding successful commands.
        confirmed: usize,
        /// Adapter's original error.
        cause: E,
    },
}
impl<E> Error<E> {
    /// Byte count of the successful prefix.
    pub const fn confirmed(&self) -> usize {
        match self {
            Self::Invalid(_) => 0,
            Self::Transport { confirmed, .. } => *confirmed,
        }
    }
}
impl<E: BusError> BusError for Error<E> {
    fn bus_kind(&self) -> Kind {
        match self {
            Self::Invalid(_) => Kind::Invalid,
            Self::Transport { cause, .. } => cause.bus_kind(),
        }
    }
}

/// User bytes for an AUX transfer.
pub enum Data<'a> {
    /// Fill the entire buffer from the receiver.
    Read(&'a mut [u8]),
    /// Write the entire buffer to the receiver.
    Write(&'a [u8]),
}
impl Data<'_> {
    /// Byte count.
    pub const fn len(&self) -> usize {
        match self {
            Self::Read(b) => b.len(),
            Self::Write(b) => b.len(),
        }
    }
    /// Native AUX forbids an empty payload.
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }
    fn slice(&mut self, range: Range<usize>) -> Data<'_> {
        match self {
            Self::Read(b) => Data::Read(&mut b[range]),
            Self::Write(b) => Data::Write(&b[range]),
        }
    }
}
/// One validated native message. The length and direction always
/// agree with the supplied bytes.
pub struct Message<'a> {
    request: Request,
    data: Data<'a>,
}
impl<'a> Message<'a> {
    /// Construct a single command of one to sixteen bytes.
    pub fn new(address: u32, data: Data<'a>) -> dp::Result<Self> {
        let command = match data {
            Data::Read(_) => Command::NativeRead,
            Data::Write(_) => Command::NativeWrite,
        };
        let request = Request::new(command, address, data.len())?;
        Ok(Self { request, data })
    }
    /// Header for submission to the adapter.
    pub const fn request(&self) -> Request {
        self.request
    }
    /// Bytes matching [`Self::request`].
    pub fn into_data(self) -> Data<'a> {
        self.data
    }
}

/// Native AUX adapter. No short success is permitted.
pub trait Aux {
    /// Error type preserving adapter details.
    type Error: BusError;
    /// Complete a single command including any adapter-local retries.
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msg: Message<'_>,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}
impl<A: Aux + ?Sized> Aux for &mut A {
    type Error = A::Error;
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msg: Message<'_>,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).transfer(h, msg)
    }
}

/// Addressing for one contiguous transfer or a FIFO drained in chunks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Window {
    base: u32,
    width: Option<u8>,
}
impl Window {
    /// Increment the DPCD address by each completed command's length.
    pub const fn linear(base: u32) -> Self {
        Self { base, width: None }
    }
    /// Repeat the starting address, issuing at most `width` bytes per
    /// command. The last command may be shorter.
    pub const fn fifo(base: u32, width: u8) -> Self {
        Self {
            base,
            width: Some(width),
        }
    }
    /// Check the whole transfer before the first externally visible effect.
    pub fn validate(self, count: usize) -> dp::Result<()> {
        if count == 0 {
            return Err(dp::Error::Length(count));
        }
        let span = match self.width {
            Some(n) if n == 0 || usize::from(n) > MAX_PAYLOAD => {
                return Err(dp::Error::Length(usize::from(n)));
            }
            Some(n) => count.min(usize::from(n)),
            None => count,
        };
        if self.base > LAST_DPCD || span > (LAST_DPCD + 1 - self.base) as usize {
            Err(dp::Error::Address(self.base))
        } else {
            Ok(())
        }
    }
    fn part(self, offset: usize, remaining: usize) -> (u32, usize) {
        match self.width {
            Some(n) => (self.base, remaining.min(usize::from(n))),
            None => (self.base + offset as u32, remaining.min(MAX_PAYLOAD)),
        }
    }
    /// Transfer all bytes, stopping on the first failed command.
    pub async fn transfer<A: Aux + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        a: &mut A,
        h: &H,
        mut bytes: Data<'_>,
    ) -> Result<(), Error<A::Error>> {
        let total = bytes.len();
        self.validate(total).map_err(Error::Invalid)?;
        let mut confirmed = 0;
        while confirmed < total {
            let (address, len) = self.part(confirmed, total - confirmed);
            let end = confirmed + len;
            let message =
                Message::new(address, bytes.slice(confirmed..end)).map_err(Error::Invalid)?;
            a.transfer(h, message)
                .await
                .map_err(|cause| Error::Transport { confirmed, cause })?;
            confirmed = end;
        }
        Ok(())
    }
    /// Fill a nonempty destination.
    pub async fn read<A: Aux + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        a: &mut A,
        h: &H,
        dst: &mut [u8],
    ) -> Result<(), Error<A::Error>> {
        self.transfer(a, h, Data::Read(dst)).await
    }
    /// Publish a nonempty source.
    pub async fn write<A: Aux + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        a: &mut A,
        h: &H,
        src: &[u8],
    ) -> Result<(), Error<A::Error>> {
        self.transfer(a, h, Data::Write(src)).await
    }
}
