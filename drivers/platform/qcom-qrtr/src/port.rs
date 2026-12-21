//! Short-lived endpoint adapters. Each operation services the router.
use crate::{Address, Controller, Error, Invalid, Result, State};
use hw::Diag;
use ipc::{Datagram, Packet};
/// An unconnected server or datagram socket.
pub struct Socket<'s, 'a, P: ?Sized, H: ?Sized, const S: usize, const F: usize> {
    ctrl: &'s mut Controller<'a, S, F>,
    p: &'s mut P,
    h: &'s H,
    index: usize,
}
/// Connected peer on one remote port.
pub struct Port<'s, 'a, P: ?Sized, H: ?Sized, const S: usize, const F: usize> {
    socket: Socket<'s, 'a, P, H, S, F>,
    peer: Address,
}
impl<'a, const S: usize, const F: usize> Controller<'a, S, F> {
    /// Borrow a multi-peer socket.
    pub fn socket<'s, P: Packet + ?Sized, H: Diag + ?Sized>(
        &'s mut self,
        h: &'s H,
        p: &'s mut P,
        index: usize,
    ) -> Result<Socket<'s, 'a, P, H, S, F>> {
        if self.state() != State::Online
            || self.endpoint(index)?.departed
            || self.endpoint(index)?.peer().is_some()
        {
            return Err(Error::Invalid(Invalid::Endpoint));
        }
        self.verify(p)?;
        Ok(Socket {
            ctrl: self,
            h,
            p,
            index,
        })
    }
    /// Borrow a client connection after binding to a peer.
    pub fn port<'s, P: Packet + ?Sized, H: Diag + ?Sized>(
        &'s mut self,
        h: &'s H,
        p: &'s mut P,
        index: usize,
    ) -> Result<Port<'s, 'a, P, H, S, F>> {
        if self.state() != State::Online {
            return Err(Error::Invalid(Invalid::State));
        }
        let peer = self
            .endpoint(index)?
            .peer()
            .ok_or(Error::Invalid(Invalid::Endpoint))?;
        self.verify(p)?;
        Ok(Port {
            socket: Socket {
                ctrl: self,
                h,
                p,
                index,
            },
            peer,
        })
    }
}
impl<P: Packet + ?Sized, H: Diag + ?Sized, const S: usize, const F: usize>
    Socket<'_, '_, P, H, S, F>
{
    fn service(&mut self, peer: Option<Address>) -> Result<()> {
        if self.ctrl.state() != State::Online {
            return Err(Error::Gone);
        }
        self.ctrl.pump(self.h, self.p)?;
        if self.ctrl.state() != State::Online || self.ctrl.endpoint(self.index)?.peer() != peer {
            return Err(Error::Gone);
        }
        Ok(())
    }
}
impl<P: Packet + ?Sized, H: Diag + ?Sized, const S: usize, const F: usize> Datagram
    for Socket<'_, '_, P, H, S, F>
{
    type Address = Address;
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        self.p.generation()
    }
    #[inline]
    fn try_send_to(&mut self, dest: Address, b: &[u8]) -> Result<bool> {
        self.service(None)?;
        self.ctrl.send_to(self.p, self.index, dest, b)
    }
    #[inline]
    fn try_recv_from(&mut self, b: &mut [u8]) -> Result<Option<(Address, usize)>> {
        self.service(None)?;
        self.ctrl.recv_from(self.index, b)
    }
}
impl<P: Packet + ?Sized, H: Diag + ?Sized, const S: usize, const F: usize> Packet
    for Port<'_, '_, P, H, S, F>
{
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        self.socket.p.generation()
    }
    #[inline]
    fn try_send(&mut self, b: &[u8]) -> Result<bool> {
        self.socket.service(Some(self.peer))?;
        self.socket
            .ctrl
            .send_to(self.socket.p, self.socket.index, self.peer, b)
    }
    #[inline]
    fn try_recv(&mut self, b: &mut [u8]) -> Result<Option<usize>> {
        self.socket.service(Some(self.peer))?;
        Ok(self
            .socket
            .ctrl
            .recv_from(self.socket.index, b)?
            .map(|(_, n)| n))
    }
}
