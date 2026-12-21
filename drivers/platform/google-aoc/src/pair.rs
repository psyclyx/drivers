//! A single connection backed by separate firmware service descriptors.
//! Each direction retains its own IRQ route and ring push policy.
use crate::{Controller, Error, Invalid, Kind, Port, Result, Service, Unsupported};
use gs_mailbox::{Mailbox, channel};
use hw::{Barrier, DmaBuffer, Mmio};
use ipc::{Occupancy, Packet, Stream};

/// Firmware service and platform routing for one half of a connection.
/// Resolve a fresh index after each firmware boot.
pub struct Route<'a, M> {
    /// Index in the current directory.
    pub index: u16,
    /// Window serving this endpoint's IRQ.
    pub mailbox: &'a Mailbox<M>,
    /// Bit in the mailbox window.
    pub bit: u8,
}
impl<M> Copy for Route<'_, M> {}
impl<M> Clone for Route<'_, M> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<'a, M> Route<'a, M> {
    /// Arguments of [`Controller::open`] for this half.
    pub const fn new(index: u16, mailbox: &'a Mailbox<M>, bit: u8) -> Self {
        Self {
            index,
            mailbox,
            bit,
        }
    }
}

/// Pair of one firmware-to-host and one host-to-firmware endpoint.
/// The port's exclusive memory borrow prevents an intervening reset.
/// Each operation delegates to the ordinary [`Port`] protocol.
#[must_use]
pub struct Pair<'a, D, R, W, H: ?Sized> {
    reader: Port<'a, D, R, H>,
    tx: Service,
    mailbox: &'a Mailbox<W>,
    mask: u16,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Join two directional services, for example separate CHRE RX and
    /// TX queues. Both must be queues or both rings. The unused direction
    /// of each descriptor remains untouched. Pass routes in host order.
    pub fn pair<'a, R: Mmio, W: Mmio, H: Barrier + ?Sized>(
        &'a mut self,
        rx: Route<'a, R>,
        tx: Route<'a, W>,
        h: &'a H,
    ) -> Result<Pair<'a, D, R, W, H>> {
        let mask = channel(tx.bit).ok_or(Error::Invalid(Invalid::Channel))?;
        let mut output = self.service(tx.index)?;
        let mut reader = self.open(rx.index, rx.mailbox, rx.bit, h)?;
        if reader.service.kind != output.kind || output.kind == Kind::Buffer {
            return Err(Error::Unsupported(Unsupported::Protocol));
        }
        if reader.service.up.is_none() || output.down.is_none() {
            return Err(Error::Unsupported(Unsupported::Direction));
        }
        reader.service.down = None;
        output.up = None;
        Ok(Pair {
            reader,
            tx: output,
            mailbox: tx.mailbox,
            mask,
        })
    }
}
impl<D, R, W, H: ?Sized> Pair<'_, D, R, W, H> {
    /// Access input counters and operations such as [`Port::discard`].
    pub fn reader(&mut self) -> Port<'_, D, R, H> {
        Port {
            generation: self.reader.generation,
            mem: self.reader.mem,
            service: self.reader.service,
            base: self.reader.base,
            mailbox: self.reader.mailbox,
            mask: self.reader.mask,
            h: self.reader.h,
        }
    }
    /// Access output counters and ring-specific operations.
    pub fn writer(&mut self) -> Port<'_, D, W, H> {
        Port {
            generation: self.reader.generation,
            mem: self.reader.mem,
            service: self.tx,
            base: self.reader.base,
            mailbox: self.mailbox,
            mask: self.mask,
            h: self.reader.h,
        }
    }
}
impl<D: DmaBuffer, R: Mmio, W: Mmio, H: Barrier + ?Sized> Packet for Pair<'_, D, R, W, H> {
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        Some(self.reader.generation)
    }
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool> {
        self.writer().try_send(bytes)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>> {
        self.reader.try_recv(bytes)
    }
}
impl<D: DmaBuffer, R: Mmio, W: Mmio, H: Barrier + ?Sized> Stream for Pair<'_, D, R, W, H> {
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        Some(self.reader.generation)
    }
    fn occupancy(&mut self) -> Result<Occupancy> {
        let input = self.reader.occupancy()?;
        Ok(Occupancy {
            writable: self.writer().occupancy()?.writable,
            ..input
        })
    }
    fn try_read(&mut self, bytes: &mut [u8]) -> Result<usize> {
        self.reader.try_read(bytes)
    }
    fn try_write(&mut self, bytes: &[u8]) -> Result<usize> {
        self.writer().try_write(bytes)
    }
}
