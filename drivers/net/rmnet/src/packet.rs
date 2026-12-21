//! MAP endpoints with distinct data and dedicated control lifetimes.

use crate::{
    Command, Controller, Error, Invalid, Path, Receive, Result,
    error::{LENGTH, transport},
};
use hw::{Clock, Diag, Kind};
use ipc::{BusError, Packet};

impl Controller<'_> {
    /// Pin or check one endpoint's boot generation before any DMA or
    /// packet access. Pin both paths when attaching them. Packet helpers
    /// also check on first use and every retry. For a legacy endpoint
    /// pass `None` and signal [Self::lost] explicitly on replacement.
    ///
    /// Replacing either bound generation or changing whether the path
    /// reports a generation invalidates both paths, all flow state and
    /// outstanding QMI exchanges. A change of controller or service within
    /// one generation still requires an explicit [Self::lost].
    pub fn bind_path(
        &mut self,
        h: &(impl Diag + ?Sized),
        path: Path,
        generation: Option<u64>,
    ) -> Result<()> {
        self.online()?;
        if !self.paths[path as usize].bind(generation) {
            self.lost(h);
            return Err(Error::Gone);
        }
        Ok(())
    }
    pub(crate) fn send_packet(
        &mut self,
        h: &(impl Diag + ?Sized),
        path: Path,
        p: &mut (impl Packet + ?Sized),
        bytes: &[u8],
    ) -> Result<bool> {
        self.bind_path(h, path, p.generation())?;
        p.try_send(bytes).map_err(|e| {
            self.lost(h);
            transport(e)
        })
    }
    fn packet<'a>(
        &mut self,
        h: &(impl Diag + ?Sized),
        path: Path,
        p: &mut (impl Packet + ?Sized),
        bytes: &'a mut [u8],
    ) -> Result<Option<&'a [u8]>> {
        self.bind_path(h, path, p.generation())?;
        if path == Path::Control {
            self.ready()?;
        }
        match p.try_recv(bytes) {
            Ok(Some(n)) if n > bytes.len() => {
                self.lost(h);
                Err(LENGTH)
            }
            Ok(Some(n)) => Ok(Some(&bytes[..n])),
            Ok(None) => Ok(None),
            Err(e) if e.bus_kind() == Kind::Invalid => Err(Invalid::Receive.into()),
            Err(e) => {
                self.lost(h);
                Err(transport(e))
            }
        }
    }
    /// Poll the data endpoint. A short buffer leaves the aggregate queued
    /// and returns [Invalid::Receive]. Apply frames with [Receive::next].
    pub fn try_receive<'a>(
        &mut self,
        h: &(impl Diag + ?Sized),
        p: &mut (impl Packet + ?Sized),
        bytes: &'a mut [u8],
    ) -> Result<Option<Receive<'a, [u8]>>> {
        self.packet(h, Path::Data, p, bytes)?
            .map(|src| self.receive(src))
            .transpose()
    }
    /// Poll and apply one dedicated MAP control command. Pending feedback
    /// blocks the read. A short buffer leaves the message queued and
    /// returns [Invalid::Receive].
    pub fn try_control<'a>(
        &mut self,
        h: &(impl Clock + Diag + ?Sized),
        p: &mut (impl Packet + ?Sized),
        bytes: &'a mut [u8],
    ) -> Result<Option<Command<'a, [u8]>>> {
        self.packet(h, Path::Control, p, bytes)?
            .map(|src| self.control(h.now(), src))
            .transpose()
    }
}
