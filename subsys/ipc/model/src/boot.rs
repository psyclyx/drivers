//! Model transport boot identity across successive leases.

use ipc::{Occupancy, Packet, Stream};

/// Override a packet, datagram or stream endpoint's reported generation.
/// Change fields between leases to test restart handling.
pub struct Boot<P> {
    /// Transport fixture or mutable borrow of it.
    pub port: P,
    /// Use `None` to model a replacement without generation support.
    pub generation: Option<u64>,
}
impl<P> Boot<P> {
    /// Model a reporting transport.
    pub const fn new(port: P, generation: u64) -> Self {
        Self {
            port,
            generation: Some(generation),
        }
    }
}
impl<P: Packet> Packet for Boot<P> {
    type Error = P::Error;
    fn generation(&self) -> Option<u64> {
        self.generation
    }
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Self::Error> {
        self.port.try_send(bytes)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Self::Error> {
        self.port.try_recv(dst)
    }
}
impl<P: Stream> Stream for Boot<P> {
    type Error = P::Error;
    fn generation(&self) -> Option<u64> {
        self.generation
    }
    fn occupancy(&mut self) -> Result<Occupancy, Self::Error> {
        self.port.occupancy()
    }
    fn try_read(&mut self, dst: &mut [u8]) -> Result<usize, Self::Error> {
        self.port.try_read(dst)
    }
    fn try_write(&mut self, bytes: &[u8]) -> Result<usize, Self::Error> {
        self.port.try_write(bytes)
    }
}

impl<D: ipc::Datagram> ipc::Datagram for Boot<D> {
    type Address = D::Address;
    type Error = D::Error;
    fn generation(&self) -> Option<u64> {
        self.generation
    }
    fn try_send_to(&mut self, dest: Self::Address, bytes: &[u8]) -> Result<bool, Self::Error> {
        self.port.try_send_to(dest, bytes)
    }
    fn try_recv_from(
        &mut self,
        dst: &mut [u8],
    ) -> Result<Option<(Self::Address, usize)>, Self::Error> {
        self.port.try_recv_from(dst)
    }
}
