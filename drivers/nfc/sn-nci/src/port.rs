//! Line and frame operations. linux: i2c_drv.c i2c_read, i2c_write and
//! common.c gpio_set_ven.
use crate::{Buffer, Controller, Error, Fault, Result, Wait, ctrl::Pins};
use gpio::{Gpio, Line};
use hw::{Bound, Diag, Sleep, error::BusError, wait::Paced, wait::delay};
use i2c::{BusError as _, ErrorKind, I2c};
use nci::{Packet, Tag};

/// Everything one operation borrows from the host. The adapter and the
/// pin controller may be shared with other devices between operations.
pub struct Io<'a, B: ?Sized, G: ?Sized, H: ?Sized> {
    /// I2C adapter.
    pub bus: &'a mut B,
    /// Pin controller owning all lines of [`Pins`].
    pub gpio: &'a mut G,
    /// Clock and diagnostics.
    pub hal: &'a H,
    /// Packet scratch. Contents are undefined after an operation.
    pub scratch: &'a mut Buffer,
}

pub(crate) fn gpio_error(e: impl BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Gpio(k).into(),
    }
}
pub(crate) fn wire(e: nci::Error) -> Error {
    Fault::Wire(e).into()
}

impl<B, G, H> Io<'_, B, G, H>
where
    B: I2c + ?Sized,
    G: Gpio<Error: BusError> + ?Sized,
    H: Sleep + Diag + ?Sized,
{
    pub(crate) fn level(&self, line: Line<G::Pin>) -> Result<bool> {
        line.read(self.gpio).map_err(gpio_error)
    }
    pub(crate) fn drive(&mut self, line: Line<G::Pin>, on: bool) -> Result<()> {
        line.write(self.gpio, on).map_err(gpio_error)
    }
    pub(crate) async fn ready(&self, pins: &Pins<G::Pin>, what: Wait, bound: Bound) -> Result<()> {
        let mut wait = Paced::start(self.hal, what, bound);
        while !self.level(pins.irq)? {
            wait.not_yet(0_u32).await?;
        }
        wait.ready(());
        Ok(())
    }
}

impl<P: Copy> Controller<P> {
    /// Set VEN and wait only if it changes, or if an earlier change did
    /// not get its full settling time.
    pub(crate) async fn ven<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>, on: bool) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        let line = self.config.pins.enable;
        if io.level(line)? != on {
            self.settling = true;
            io.drive(line, on)?;
        }
        if self.settling {
            delay(io.hal, self.config.timeouts.enable).await;
            self.settling = false;
        }
        if !on {
            // Power loss ends any unfinished exchange.
            self.partial = false;
            self.open = false;
        }
        Ok(())
    }
    /// Give a packet in flight a short chance to be read, then send the
    /// frame in one transfer. A sleeping chip ignores its address once.
    pub(crate) async fn put<B, G, H>(
        &mut self,
        io: &mut Io<'_, B, G, H>,
        frame: Frame<'_>,
        retries: u8,
    ) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        let t = self.config.timeouts;
        for _ in 0..self.config.retries.quiet {
            if !io.level(self.config.pins.irq)? {
                break;
            }
            delay(io.hal, t.retry).await;
        }
        let mut left = retries;
        loop {
            self.partial = true;
            let bytes = match frame {
                Frame::Scratch(n) => &io.scratch[..n],
                Frame::Raw(bytes) => bytes,
            };
            let sent = self.config.client.send(io.bus, io.hal, bytes).await;
            let kind = match sent {
                Ok(()) => {
                    self.partial = false;
                    return Ok(());
                }
                Err(e) => e.bus_kind(),
            };
            match kind {
                ErrorKind::Gone => return Err(Error::Gone),
                // Nothing was transferred, so the endpoint stays usable.
                ErrorKind::NoAck => self.partial = false,
                _ => {}
            }
            if left == 0 || !matches!(kind, ErrorKind::NoAck | ErrorKind::DataNak) {
                return Err(Fault::Bus(kind).into());
            }
            left -= 1;
            delay(io.hal, t.retry).await;
        }
    }
    pub(crate) async fn put_packet<B, G, H>(
        &mut self,
        io: &mut Io<'_, B, G, H>,
        packet: Packet<'_>,
        retries: u8,
    ) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        let n = packet.encode(io.scratch).map_err(wire)?.len();
        self.put(io, Frame::Scratch(n), retries).await
    }
    /// Read one packet into the scratch buffer with data ready.
    pub(crate) async fn get<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>) -> Result<usize>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        let client = self.config.client;
        self.partial = true;
        let mut header = [0; 3];
        let r = client.recv(io.bus, io.hal, &mut header).await;
        r.map_err(bus)?;
        if matches!(Tag::decode(header).map_err(wire)?, Tag::Command(_)) {
            return Err(Fault::Response.into());
        }
        let len = 3 + usize::from(header[2]);
        io.scratch[..3].copy_from_slice(&header);
        if len > 3 {
            let bound = self.config.timeouts.response;
            io.ready(&self.config.pins, Wait::Body, bound).await?;
            let r = client.recv(io.bus, io.hal, &mut io.scratch[3..len]).await;
            r.map_err(bus)?;
        }
        self.partial = false;
        Ok(len)
    }
}

/// Bytes to send.
#[derive(Clone, Copy)]
pub(crate) enum Frame<'a> {
    /// Prefix of the scratch buffer.
    Scratch(usize),
    /// Caller memory.
    Raw(&'a [u8]),
}

pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        ErrorKind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
