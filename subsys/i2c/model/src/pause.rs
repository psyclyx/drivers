//! Completion boundaries for cancellation and recovery tests.
use core::{future::pending, time::Duration};
use hw::{Diag, Sleep};
use i2c::{Adapter, Addr, Data, Func, I2c, Msg, Smbus, Xfer};

enum Timing {
    Once(usize),
    Every(Duration),
}

/// Add a suspension point after a successful adapter operation. The
/// target has already observed the transfer when the future suspends.
/// Failed operations propagate immediately without advancing the count.
/// Each combined transfer, masked update or SMBus transaction counts
/// once. The wrapped adapter keeps its native operation semantics.
pub struct PauseAfter<B> {
    bus: B,
    timing: Timing,
}

impl<B> PauseAfter<B> {
    /// Hold the `nth` successful completion indefinitely. Zero disables
    /// the pause. Poll once with [`hw::exec::step`] on a synchronous
    /// model and drop the suspended future to simulate cancellation.
    pub const fn new(bus: B, nth: usize) -> Self {
        Self {
            bus,
            timing: Timing::Once(nth),
        }
    }

    /// Delay each successful completion by at least `delay` on the
    /// caller's clock. Useful when sequencing a bus with GPIOs or rails.
    pub const fn every(bus: B, delay: Duration) -> Self {
        Self {
            bus,
            timing: Timing::Every(delay),
        }
    }

    /// Drive the underlying device or inspect its counters between calls.
    pub fn inner_mut(&mut self) -> &mut B {
        &mut self.bus
    }

    /// Recover the original adapter after dropping a suspended operation.
    pub fn into_inner(self) -> B {
        self.bus
    }

    async fn pause<H: Sleep + ?Sized>(&mut self, h: &H) {
        match &mut self.timing {
            Timing::Once(n) if *n != 0 => {
                *n -= 1;
                if *n == 0 {
                    pending::<()>().await;
                }
            }
            Timing::Once(_) => {}
            Timing::Every(delay) => hw::wait::delay(h, *delay).await,
        }
    }
}

impl<B: Adapter> Adapter for PauseAfter<B> {
    type Error = B::Error;
    fn functionality(&self) -> Func {
        self.bus.functionality()
    }
}
impl<B: I2c> I2c for PauseAfter<B> {
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msgs: &mut [Msg<'_>],
    ) -> Result<(), B::Error> {
        self.bus.transfer(h, msgs).await?;
        self.pause(h).await;
        Ok(())
    }
    async fn write_masked8<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        addr: Addr,
        reg: u8,
        mask: u8,
        bits: u8,
    ) -> Result<(), B::Error> {
        self.bus.write_masked8(h, addr, reg, mask, bits).await?;
        self.pause(h).await;
        Ok(())
    }
}
impl<B: Smbus> Smbus for PauseAfter<B> {
    async fn smbus_xfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        xfer: &Xfer,
        data: &mut Data,
    ) -> Result<(), B::Error> {
        self.bus.smbus_xfer(h, xfer, data).await?;
        self.pause(h).await;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Eeprom, Fault, SimI2c, TargetBus};
    use core::pin::pin;
    use hw::{exec::step, time::us};
    use i2c::{Client, Emulated, ErrorKind};
    use sim::{DMA_BASE, FlatRegs, Sim};

    const ADDRESS: Addr = Addr::new(0x52);
    fn adapter() -> SimI2c {
        SimI2c::new(TargetBus::new().with(ADDRESS, Eeprom::default()))
    }

    #[test]
    fn only_successful_calls_advance_the_one_shot() {
        let s = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut bus = adapter();
        let client = Client::new(ADDRESS);
        let mut b = PauseAfter::new(&mut bus, 2);
        assert_eq!(b.functionality(), b.inner_mut().functionality());
        b.inner_mut().inject(Fault::Fail {
            kind: ErrorKind::Timeout,
            times: 1,
        });
        assert_eq!(
            s.run(client.read_reg8(&mut b, &s, 5)),
            Err(ErrorKind::Timeout)
        );
        s.run(client.write_reg8(&mut b, &s, 5, 0xb0)).unwrap();
        assert!(step(pin!(b.write_masked8(&s, ADDRESS, 5, 0xf, 7))).is_pending());
        assert_eq!(s.run(client.read_reg8(&mut b, &s, 5)), Ok(0xb7));
        assert_eq!(b.into_inner().transfers, 5);
        assert_eq!(
            s.run(client.read_reg8(&mut PauseAfter::new(&mut bus, 0), &s, 5)),
            Ok(0xb7)
        );
    }

    #[test]
    fn smbus_write_and_delayed_combined_read() {
        let s = Sim::new(FlatRegs::new(0), DMA_BASE);
        let client = Client::new(ADDRESS);
        let mut b = PauseAfter::new(Emulated(adapter()), 1);
        assert!(step(pin!(client.write_byte_data(&mut b, &s, 5, 0x76))).is_pending());
        let mut b = PauseAfter::every(b.into_inner(), us(10));
        assert!(
            s.run_within(us(4), client.read_byte_data(&mut b, &s, 5))
                .is_none()
        );
        let before = s.now();
        assert_eq!(s.run(client.read_reg8(&mut b, &s, 5)), Ok(0x76));
        assert_eq!(s.now().since(before), us(10));
    }
}
