//! External chip-select line around one SPI message.
//!
//! linux: spi.c spi_set_cs, spi-s3c64xx.c enable_cs and disable_cs.
//! The caller preconfigures the GPIO inactive and supplies a synchronous
//! setter taking a logical assertion. The adapter still toggles its own
//! internal select. Keep that signal disconnected from any other target.
//!
//! Keep the bus and GPIO exclusive through [`State::Idle`]. A dropped
//! transfer can leave clocks running and the line asserted. Recover the
//! underlying master before [`Select::release`]. Never replay the message
//! based on an error deasserting CS.

use crate::{BusError, Client, Spi, Transfer, Word, WordCursor, Words};
use core::time::Duration;
use hw::{Diag, Kind, Sleep, wait::delay};

/// Controller capability check before external pin activity.
pub trait Preflight: Spi {
    /// Check that the master is idle and can accept the settings and
    /// total byte count. Zero denotes clockless GPIO control. The caller
    /// has checked phase lengths, alignment and arithmetic. Reject invalid
    /// settings before I/O. Establish idle SCK polarity before returning
    /// success so asserting the GPIO cannot expose a mode change.
    fn preflight(&mut self, client: Client, word: Word, bytes: usize) -> Result<(), Self::Error>;
}
impl<B: Preflight + ?Sized> Preflight for &mut B {
    fn preflight(&mut self, client: Client, word: Word, bytes: usize) -> Result<(), Self::Error> {
        (**self).preflight(client, word, bytes)
    }
}

/// External output mapping and minimum delays around data clocks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Only this client index drives the output.
    pub cs: u8,
    /// From confirmed assertion to starting the master.
    pub setup: Duration,
    /// From completion or recovery of the master to release.
    pub hold: Duration,
}

/// External pin ownership across temporary master borrows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No release outstanding.
    Idle,
    /// A clockless assertion may still be active.
    Held,
    /// Data transfer in progress or release unconfirmed.
    Busy,
}

/// Keep one instance per output. No I/O on drop.
#[must_use]
pub struct Select {
    config: Config,
    state: State,
}
impl Select {
    /// Adopt a line configured as an inactive GPIO output.
    pub const fn new(config: Config) -> Self {
        Self {
            config,
            state: State::Idle,
        }
    }
    /// Current ownership of the output.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Join the master and a synchronous setter. For example, pass
    /// `|on| line.write(&mut bank, on)` for a logical GPIO line.
    /// Reuse the same pin and master until release succeeds.
    pub fn port<'a, S: Preflight + ?Sized, E: BusError, F: FnMut(bool) -> Result<(), E>>(
        &'a mut self,
        bus: &'a mut S,
        drive: F,
    ) -> Port<'a, S, F> {
        Port {
            select: self,
            bus,
            drive,
        }
    }
    fn check(&self, client: Client) -> Result<(), Kind> {
        if client.cs != self.config.cs {
            return Err(Kind::Unsupported);
        }
        if client.max_hz == 0 || self.state != State::Idle {
            return Err(Kind::Invalid);
        }
        Ok(())
    }
    fn assert<E: BusError>(
        &mut self,
        state: State,
        drive: &mut impl FnMut(bool) -> Result<(), E>,
    ) -> Result<(), Kind> {
        self.state = state;
        if let Err(e) = drive(true) {
            // No data clocks yet. The setter may have failed after
            // changing the pin. Attempt release before returning.
            return combine(Err(e.bus_kind()), self.clear(drive));
        }
        Ok(())
    }
    fn clear<E: BusError>(
        &mut self,
        drive: &mut impl FnMut(bool) -> Result<(), E>,
    ) -> Result<(), Kind> {
        if self.state != State::Idle {
            drive(false).map_err(|e| e.bus_kind())?;
            self.state = State::Idle;
        }
        Ok(())
    }
    /// Release after the master is quiescent, including after cancellation.
    /// Observe the full hold time if data clocks were possible. Retry with
    /// the same output after a failed or interrupted release.
    pub async fn release<H: Sleep + ?Sized, E: BusError>(
        &mut self,
        h: &H,
        mut drive: impl FnMut(bool) -> Result<(), E>,
    ) -> Result<(), Kind> {
        if self.state == State::Busy {
            delay(h, self.config.hold).await;
        }
        self.clear(&mut drive)
    }
}
fn combine(result: Result<(), Kind>, release: Result<(), Kind>) -> Result<(), Kind> {
    if release == Err(Kind::Gone) {
        release
    } else {
        result.and(release)
    }
}

/// Temporary bus adapter. The GPIO surrounds all phases and FIFO packets.
/// With [`crate::Select`], only the GPIO changes during clockless holds.
pub struct Port<'a, S: ?Sized, F> {
    select: &'a mut Select,
    bus: &'a mut S,
    drive: F,
}
impl<S: Preflight + ?Sized, E: BusError, F: FnMut(bool) -> Result<(), E>> Port<'_, S, F> {
    async fn begin<H: Sleep + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        word: Word,
        ops: &mut [Transfer<'_>],
    ) -> Result<(), Kind> {
        self.select.check(client)?;
        let total = WordCursor::new(ops, word).ok_or(Kind::Invalid)?.total();
        self.bus
            .preflight(client, word, total)
            .map_err(|e| e.bus_kind())?;
        self.select.assert(State::Busy, &mut self.drive)?;
        delay(h, self.select.config.setup).await;
        Ok(())
    }
    async fn finish<H: Sleep + ?Sized>(
        &mut self,
        h: &H,
        result: Result<(), S::Error>,
    ) -> Result<(), Kind> {
        let release = self.select.release(h, &mut self.drive).await;
        combine(result.map_err(|e| e.bus_kind()), release)
    }
}
impl<S: Preflight + ?Sized, E: BusError, F: FnMut(bool) -> Result<(), E>> Spi for Port<'_, S, F> {
    type Error = Kind;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> Result<(), Kind> {
        self.begin(h, client, Word::Byte, ops).await?;
        let result = self.bus.transfer(h, client, ops).await;
        self.finish(h, result).await
    }
}
impl<S: Preflight + Words + ?Sized, E: BusError, F: FnMut(bool) -> Result<(), E>> Words
    for Port<'_, S, F>
{
    async fn transfer_words<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        word: Word,
        ops: &mut [Transfer<'_>],
    ) -> Result<(), Kind> {
        self.begin(h, client, word, ops).await?;
        let result = self.bus.transfer_words(h, client, word, ops).await;
        self.finish(h, result).await
    }
}
impl<S: Preflight + ?Sized, E: BusError, F: FnMut(bool) -> Result<(), E>> crate::Select
    for Port<'_, S, F>
{
    fn set_cs(
        &mut self,
        _: &(impl Diag + ?Sized),
        client: Client,
        asserted: bool,
    ) -> Result<(), Kind> {
        if asserted {
            self.select.check(client)?;
            self.bus
                .preflight(client, Word::Byte, 0)
                .map_err(|e| e.bus_kind())?;
            self.select.assert(State::Held, &mut self.drive)
        } else if client.cs != self.select.config.cs || self.select.state == State::Busy {
            Err(Kind::Invalid)
        } else {
            self.select.clear(&mut self.drive)
        }
    }
}

#[cfg(kani)]
#[kani::proof]
fn uncertain_gpio_requires_release() {
    let mut line = Select::new(Config {
        cs: 0,
        setup: Duration::ZERO,
        hold: Duration::ZERO,
    });
    let state = if kani::any() {
        State::Busy
    } else {
        State::Held
    };
    let assertion: bool = kani::any();
    let release: bool = kani::any();
    let mut active = false;
    let r = line.assert(state, &mut |on| {
        if on {
            active = true;
            assertion.then_some(()).ok_or(Kind::Device)
        } else if release {
            active = false;
            Ok(())
        } else {
            Err(Kind::Gone)
        }
    });
    assert_eq!(r.is_ok(), assertion);
    assert_eq!(line.state() != State::Idle, active);
    assert_eq!(r == Err(Kind::Gone), !assertion && !release);
    line.clear(&mut |on| {
        active = on;
        Ok::<(), Kind>(())
    })
    .unwrap();
    assert!(!active);
    assert_eq!(line.state(), State::Idle);
}
