//! Temporary binding for serialized NCI transactions. Gate the first
//! header read of each packet on the active interrupt line when present.
//! Never resample between a partial ST header and the packet body.
use crate::{Buffer, Controller, Result, error::gpio};
use gpio::{Gpio, Line};
use hw::{Diag, Sleep, error::BusError};
use i2c::I2c;
use nci::Packet;

/// Borrow an adapter, clock and complete packet scratch buffer. Holding
/// this binding across requests keeps the data-ready gate consistent.
pub struct Port<'a, B: ?Sized, H: ?Sized, R = fn() -> Result<bool>> {
    pub(crate) bus: &'a mut B,
    pub(crate) h: &'a H,
    pub(crate) scratch: &'a mut Buffer,
    ready: R,
}
impl<'a, B: ?Sized, H: ?Sized> Port<'a, B, H> {
    /// Poll for the ST idle character. Prefer [`Self::line`] on a
    /// dedicated controller whose IRQ level is readable.
    pub fn new(bus: &'a mut B, h: &'a H, scratch: &'a mut Buffer) -> Self {
        Self {
            bus,
            h,
            scratch,
            ready: || Ok(true),
        }
    }
    /// Test a caller-supplied data-ready predicate before each header.
    pub fn gate<R: FnMut() -> Result<bool>>(self, ready: R) -> Port<'a, B, H, R> {
        Port {
            bus: self.bus,
            h: self.h,
            scratch: self.scratch,
            ready,
        }
    }
    /// Sample a line through an independent read-only pin handle when
    /// the same GPIO controller owns the reset output. For example,
    /// `port.sample(data, |pin| handle.level(pin))`. Supply physical
    /// levels. This function applies the polarity and maps bus errors.
    pub fn sample<P: Copy, E: BusError>(
        self,
        line: Line<P>,
        mut level: impl FnMut(P) -> core::result::Result<bool, E>,
    ) -> Port<'a, B, H, impl FnMut() -> Result<bool>> {
        self.gate(move || {
            level(line.pin)
                .map(|v| line.invert_if_needed(v))
                .map_err(gpio)
        })
    }
    /// Use the actual data-ready level, including active-low inversion.
    pub fn line<'g, G: Gpio<Pin: 'g, Error: BusError> + ?Sized>(
        self,
        g: &'g G,
        line: Line<G::Pin>,
    ) -> Port<'a, B, H, impl FnMut() -> Result<bool> + 'g> {
        self.gate(move || line.read(g).map_err(gpio))
    }
}
impl<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, R: FnMut() -> Result<bool>> Port<'_, B, H, R> {
    pub(crate) async fn read(&mut self, c: &mut Controller) -> Result<usize> {
        if !(self.ready)()? {
            return Ok(0);
        }
        c.read(self.bus, self.h, self.scratch).await
    }
    pub(crate) async fn write(&mut self, c: &mut Controller, packet: Packet<'_>) -> Result<()> {
        c.write(self.bus, self.h, packet, self.scratch).await
    }
}
