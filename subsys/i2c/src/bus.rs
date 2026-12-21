//! The adapter traits (`struct i2c_algorithm`) and the client handle
//! (`struct i2c_client` with the `i2c_smbus_*` helpers).
//!
//! An adapter driver implements [`Adapter`] and one or both of [`I2c`]
//! (`master_xfer`) and [`Smbus`] (`smbus_xfer`). A client driver is
//! generic over the trait it needs and is handed the adapter by `&mut` on
//! every call, so the caller decides who owns the bus and how it is
//! shared; nothing here holds a reference to it.
//!
//! Both transfer methods are `async` for the same reason every control
//! path in this workspace is: the adapter polls its hardware and sleeps
//! between polls through [`Sleep::sleep`]. They are generic over the caller's
//! [`Sleep`] + [`Diag`]. An adapter that publishes DMA binds its own
//! [`hw::Barrier`] or a DMA controller environment.

use core::future::Future;

use hw::{Diag, Sleep};

use crate::addr::Addr;
use crate::error::{BusError, ErrorKind};
use crate::msg::{Func, Msg};
use crate::smbus::{Data, I2C_SMBUS_BLOCK_MAX, Protocol, ReadWrite, Xfer};

/// What every adapter has: an error type and a functionality mask.
pub trait Adapter {
    /// The adapter's error.
    type Error: BusError;
    /// `i2c_algorithm.functionality`.
    fn functionality(&self) -> Func;
}

/// An adapter that executes plain I2C messages (`master_xfer`).
pub trait I2c: Adapter {
    /// Execute `msgs` as one combined transaction: START, each message
    /// with a repeated START between, STOP. `Ok` means every message
    /// completed; Linux's partial count is not reported (it is always an
    /// error for the callers here).
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        msgs: &mut [Msg<'_>],
    ) -> impl Future<Output = Result<(), Self::Error>>;

    /// Update selected bits of an 8-bit register with an 8-bit address.
    /// A firmware adapter can use a single masked write. By default this
    /// is a read and conditional write, so ensure exclusive register
    /// access and avoid read-to-clear or write-one-to-clear fields.
    fn write_masked8<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        addr: Addr,
        reg: u8,
        mask: u8,
        bits: u8,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        async move {
            Client::new(addr)
                .update_reg8(self, hal, reg, mask, bits)
                .await
                .map(|_| ())
        }
    }
}

/// An adapter that executes SMBus operations natively (`smbus_xfer`).
pub trait Smbus: Adapter {
    /// Execute one SMBus operation. `data` carries the write data in and
    /// the read data out, laid out like `union i2c_smbus_data`.
    fn smbus_xfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        xfer: &Xfer,
        data: &mut Data,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}

impl<A: Adapter + ?Sized> Adapter for &mut A {
    type Error = A::Error;
    #[inline]
    fn functionality(&self) -> Func {
        (**self).functionality()
    }
}

impl<A: I2c + ?Sized> I2c for &mut A {
    #[inline]
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        msgs: &mut [Msg<'_>],
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).transfer(hal, msgs)
    }

    #[inline]
    fn write_masked8<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        addr: Addr,
        reg: u8,
        mask: u8,
        bits: u8,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).write_masked8(hal, addr, reg, mask, bits)
    }
}

impl<A: Smbus + ?Sized> Smbus for &mut A {
    #[inline]
    fn smbus_xfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        xfer: &Xfer,
        data: &mut Data,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).smbus_xfer(hal, xfer, data)
    }
}

/// Why a [`Client`] helper failed: the adapter's error, or a check the
/// helper itself makes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SmbusError<E> {
    /// The adapter failed.
    Bus(E),
    /// The helper refused or rejected the result.
    Smbus(ErrorKind),
}

impl<E: BusError> BusError for SmbusError<E> {
    fn bus_kind(&self) -> ErrorKind {
        match self {
            Self::Bus(e) => e.bus_kind(),
            Self::Smbus(k) => *k,
        }
    }
}

impl<E: core::fmt::Display> core::fmt::Display for SmbusError<E> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Bus(e) => e.fmt(f),
            Self::Smbus(k) => k.fmt(f),
        }
    }
}

impl<E: core::fmt::Debug + core::fmt::Display> core::error::Error for SmbusError<E> {}

/// A target on a bus: its address and whether it speaks PEC
/// (`struct i2c_client`'s `addr` and `flags`), with the `i2c_smbus_*`
/// helpers as methods. Holds no reference to the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Client {
    /// The target's address.
    pub addr: Addr,
    /// `I2C_CLIENT_PEC`.
    pub pec: bool,
}

impl Client {
    /// A client at `addr` without PEC.
    #[inline]
    #[must_use]
    pub const fn new(addr: Addr) -> Self {
        Self { addr, pec: false }
    }

    /// With PEC.
    #[inline]
    #[must_use]
    pub const fn with_pec(self, pec: bool) -> Self {
        Self { pec, ..self }
    }

    /// The [`Xfer`] for an operation on this client.
    #[inline]
    #[must_use]
    pub const fn xfer(&self, rw: ReadWrite, command: u8, protocol: Protocol) -> Xfer {
        Xfer {
            addr: self.addr,
            pec: self.pec,
            rw,
            command,
            protocol,
        }
    }

    async fn run<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        rw: ReadWrite,
        command: u8,
        protocol: Protocol,
        data: &mut Data,
    ) -> Result<(), SmbusError<B::Error>> {
        bus.smbus_xfer(hal, &self.xfer(rw, command, protocol), data)
            .await
            .map_err(SmbusError::Bus)
    }

    /// SMBus Quick Command: the R/W# bit is the data. With
    /// `ReadWrite::Write` this is the usual "is anything there" probe
    /// (`i2c_smbus_xfer(.., I2C_SMBUS_WRITE, 0, I2C_SMBUS_QUICK, NULL)`).
    pub async fn quick<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        rw: ReadWrite,
    ) -> Result<(), SmbusError<B::Error>> {
        let mut d = Data::new();
        self.run(bus, hal, rw, 0, Protocol::Quick, &mut d).await
    }

    /// `i2c_smbus_read_byte` (Receive Byte).
    pub async fn read_byte<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
    ) -> Result<u8, SmbusError<B::Error>> {
        let mut d = Data::new();
        self.run(bus, hal, ReadWrite::Read, 0, Protocol::Byte, &mut d)
            .await?;
        Ok(d.byte())
    }

    /// `i2c_smbus_write_byte` (Send Byte).
    pub async fn write_byte<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        value: u8,
    ) -> Result<(), SmbusError<B::Error>> {
        let mut d = Data::new();
        self.run(bus, hal, ReadWrite::Write, value, Protocol::Byte, &mut d)
            .await
    }

    /// `i2c_smbus_read_byte_data`.
    pub async fn read_byte_data<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        command: u8,
    ) -> Result<u8, SmbusError<B::Error>> {
        let mut d = Data::new();
        self.run(
            bus,
            hal,
            ReadWrite::Read,
            command,
            Protocol::ByteData,
            &mut d,
        )
        .await?;
        Ok(d.byte())
    }

    /// `i2c_smbus_write_byte_data`.
    pub async fn write_byte_data<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        command: u8,
        value: u8,
    ) -> Result<(), SmbusError<B::Error>> {
        let mut d = Data::from_byte(value);
        self.run(
            bus,
            hal,
            ReadWrite::Write,
            command,
            Protocol::ByteData,
            &mut d,
        )
        .await
    }

    /// `i2c_smbus_read_word_data`.
    pub async fn read_word_data<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        command: u8,
    ) -> Result<u16, SmbusError<B::Error>> {
        let mut d = Data::new();
        self.run(
            bus,
            hal,
            ReadWrite::Read,
            command,
            Protocol::WordData,
            &mut d,
        )
        .await?;
        Ok(d.word())
    }

    /// `i2c_smbus_write_word_data`.
    pub async fn write_word_data<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        command: u8,
        value: u16,
    ) -> Result<(), SmbusError<B::Error>> {
        let mut d = Data::from_word(value);
        self.run(
            bus,
            hal,
            ReadWrite::Write,
            command,
            Protocol::WordData,
            &mut d,
        )
        .await
    }

    /// `i2c_smbus_process_call`: write `value`, read a word back.
    pub async fn process_call<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        command: u8,
        value: u16,
    ) -> Result<u16, SmbusError<B::Error>> {
        let mut d = Data::from_word(value);
        self.run(
            bus,
            hal,
            ReadWrite::Write,
            command,
            Protocol::ProcCall,
            &mut d,
        )
        .await?;
        Ok(d.word())
    }

    /// `i2c_smbus_read_block_data`: the target says how many bytes; they
    /// land at the front of `out`. Returns the count; `Overflow`
    /// (`-EMSGSIZE`) if `out` is shorter.
    pub async fn read_block_data<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        command: u8,
        out: &mut [u8],
    ) -> Result<usize, SmbusError<B::Error>> {
        let mut d = Data::new();
        self.run(
            bus,
            hal,
            ReadWrite::Read,
            command,
            Protocol::BlockData,
            &mut d,
        )
        .await?;
        copy_block(&d, out)
    }

    /// `i2c_smbus_write_block_data` (at most 32 bytes; longer is truncated
    /// as Linux does).
    pub async fn write_block_data<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        command: u8,
        bytes: &[u8],
    ) -> Result<(), SmbusError<B::Error>> {
        let n = bytes.len().min(I2C_SMBUS_BLOCK_MAX);
        let mut d = Data::from_block(&bytes[..n]).unwrap_or_default();
        self.run(
            bus,
            hal,
            ReadWrite::Write,
            command,
            Protocol::BlockData,
            &mut d,
        )
        .await
    }

    /// `i2c_smbus_block_process_call`: write `bytes` (1..=32), read a
    /// block back into `out`.
    pub async fn block_process_call<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        command: u8,
        bytes: &[u8],
        out: &mut [u8],
    ) -> Result<usize, SmbusError<B::Error>> {
        let mut d = Data::from_block(bytes).ok_or(SmbusError::Smbus(ErrorKind::Invalid))?;
        self.run(
            bus,
            hal,
            ReadWrite::Write,
            command,
            Protocol::BlockProcCall,
            &mut d,
        )
        .await?;
        copy_block(&d, out)
    }

    /// `i2c_smbus_read_i2c_block_data`: `out.len()` bytes (at most 32)
    /// from register `command`. Returns the count read.
    pub async fn read_i2c_block_data<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        command: u8,
        out: &mut [u8],
    ) -> Result<usize, SmbusError<B::Error>> {
        let n = out.len().min(I2C_SMBUS_BLOCK_MAX);
        let mut d = Data::with_len(n as u8);
        self.run(
            bus,
            hal,
            ReadWrite::Read,
            command,
            Protocol::I2cBlockData,
            &mut d,
        )
        .await?;
        copy_block(&d, out)
    }

    /// `i2c_smbus_write_i2c_block_data` (at most 32 bytes).
    pub async fn write_i2c_block_data<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        command: u8,
        bytes: &[u8],
    ) -> Result<(), SmbusError<B::Error>> {
        let n = bytes.len().min(I2C_SMBUS_BLOCK_MAX);
        let mut d = Data::from_block(&bytes[..n]).unwrap_or_default();
        self.run(
            bus,
            hal,
            ReadWrite::Write,
            command,
            Protocol::I2cBlockData,
            &mut d,
        )
        .await
    }

    /// `i2c_smbus_read_i2c_block_data_or_emulated`: an I2C block read if
    /// the adapter has one, else words then bytes from consecutive
    /// registers.
    pub async fn read_i2c_block_data_or_emulated<B: Smbus + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        command: u8,
        out: &mut [u8],
    ) -> Result<usize, SmbusError<B::Error>> {
        let len = out.len().min(I2C_SMBUS_BLOCK_MAX);
        let f = bus.functionality();
        if f.contains(Func::SMBUS_READ_I2C_BLOCK) {
            return self
                .read_i2c_block_data(bus, hal, command, &mut out[..len])
                .await;
        }
        if !f.contains(Func::SMBUS_READ_BYTE_DATA) {
            return Err(SmbusError::Smbus(ErrorKind::Unsupported));
        }
        let mut i = 0usize;
        if f.contains(Func::SMBUS_READ_WORD_DATA) {
            while i + 2 <= len {
                let w = self
                    .read_word_data(bus, hal, command.wrapping_add(i as u8))
                    .await?;
                out[i..i + 2].copy_from_slice(&w.to_le_bytes());
                i += 2;
            }
        }
        while i < len {
            out[i] = self
                .read_byte_data(bus, hal, command.wrapping_add(i as u8))
                .await?;
            i += 1;
        }
        Ok(i)
    }

    /// Write then read in one combined I2C transaction (repeated START):
    /// the register-read idiom every I2C client uses.
    pub async fn write_read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        wr: &[u8],
        rd: &mut [u8],
    ) -> Result<(), B::Error> {
        let mut msgs = [Msg::write(self.addr, wr), Msg::read(self.addr, rd)];
        bus.transfer(hal, &mut msgs).await
    }

    /// One write message (`i2c_master_send`).
    pub async fn send<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        wr: &[u8],
    ) -> Result<(), B::Error> {
        bus.transfer(hal, &mut [Msg::write(self.addr, wr)]).await
    }

    /// One read message (`i2c_master_recv`).
    pub async fn recv<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        rd: &mut [u8],
    ) -> Result<(), B::Error> {
        bus.transfer(hal, &mut [Msg::read(self.addr, rd)]).await
    }
}

fn copy_block<E>(d: &Data, out: &mut [u8]) -> Result<usize, SmbusError<E>> {
    let n = usize::from(d.len());
    if n > I2C_SMBUS_BLOCK_MAX {
        return Err(SmbusError::Smbus(ErrorKind::Protocol));
    }
    if n > out.len() {
        return Err(SmbusError::Smbus(ErrorKind::Overflow));
    }
    out[..n].copy_from_slice(&d.block[1..=n]);
    Ok(n)
}
