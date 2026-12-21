//! Borrow a GLINK channel as a message transport.
use crate::{Controller, Error, Result, memory::Memory};
use hw::{Barrier, Diag, Mmio};
use ipc::Packet;
/// Exclusive, short-lived channel access. Each operation also services
/// the edge. A successful send queues a complete packet locally. Call
/// [Controller::flush] if a large staged packet must reach the FIFO
/// before the caller stops pumping.
pub struct Port<'s, 'a, M, T, H: ?Sized, const R: usize> {
    pub(crate) ctrl: &'s mut Controller<'a, M, R>,
    pub(crate) h: &'s H,
    pub(crate) m: &'s mut T,
    pub(crate) index: usize,
}
impl<M: Mmio, T: Memory, H: Barrier + Diag + ?Sized, const R: usize> Packet
    for Port<'_, '_, M, T, H, R>
{
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        Some(self.ctrl.generation())
    }
    #[inline]
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool> {
        self.ctrl.pump(self.h, self.m)?;
        self.ctrl.send(self.h, self.m, self.index, bytes)
    }
    #[inline]
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>> {
        if self.ctrl.channel(self.index)?.pending().is_none() {
            self.ctrl.pump(self.h, self.m)?;
        }
        let result = self.ctrl.recv(self.m, self.index, dst)?;
        if result.is_some() {
            self.ctrl.service(self.h, self.m)?;
        }
        Ok(result)
    }
}
