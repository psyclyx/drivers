//! Nonblocking transport for the AoC queue and the GPIO handshake.
use crate::{Error, Event, Fault, Request, Response, Result, error::transport, wire::MAX_EVENT};
use gpio::{Gpio, Line};
use ipc::{BusError, Packet};

/// One ordered, exclusively owned point-to-point transport.
pub trait Link {
    /// Stable transport generation for this lease, if available.
    fn boot_generation(&self) -> Option<u64> {
        None
    }
    /// Return false when nothing was published due to backpressure.
    fn publish(&mut self, request: Request) -> Result<bool>;
    /// Read one event. GPIO sampling needs the active request to
    /// determine the target level. Return None when nothing is ready.
    fn event(&mut self, expected: Option<Request>) -> Result<Option<Event>>;
}
impl<P: Packet + ?Sized> Link for P {
    fn boot_generation(&self) -> Option<u64> {
        self.generation()
    }
    fn publish(&mut self, request: Request) -> Result<bool> {
        self.try_send(&request.encode()).map_err(transport)
    }
    fn event(&mut self, _: Option<Request>) -> Result<Option<Event>> {
        let mut bytes = [0; MAX_EVENT];
        let Some(n) = self.try_recv(&mut bytes).map_err(transport)? else {
            return Ok(None);
        };
        let packet = bytes.get(..n).ok_or(Error::Device(Fault::Length(n)))?;
        Event::parse(packet).map(Some)
    }
}

/// GPIO alternative. Configure the output and input before borrowing
/// them. A logical high requests or reports hub ownership. Both lines
/// may have independent electrical inversion.
pub struct Pins<'a, G: Gpio + ?Sized> {
    /// GPIO controller.
    pub gpio: &'a mut G,
    /// AP to coprocessor output.
    pub request: Line<G::Pin>,
    /// Coprocessor to AP acknowledgement input.
    pub acknowledge: Line<G::Pin>,
}
impl<G: Gpio + ?Sized> Link for Pins<'_, G>
where
    G::Error: BusError,
{
    fn publish(&mut self, request: Request) -> Result<bool> {
        self.request
            .write(self.gpio, request.owner.level())
            .map_err(transport)?;
        Ok(true)
    }
    fn event(&mut self, expected: Option<Request>) -> Result<Option<Event>> {
        let Some(request) = expected else {
            return Ok(None);
        };
        let value = self.acknowledge.read(self.gpio).map_err(transport)?;
        Ok(
            (value == request.owner.level()).then_some(Event::Response(Response {
                request,
                status: 0,
                woke: false,
            })),
        )
    }
}
