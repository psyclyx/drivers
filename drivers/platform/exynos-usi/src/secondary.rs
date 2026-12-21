//! Secondary SPI client with GPIO select and forced native quiescence.
//!
//! linux: spi-s3c64xx.c enable_cs, disable_cs,
//! AUTO_CS_MODE_FORCE_QUIESCE. Keep the native signal inactive during
//! the external client's clocks. Restore manual mode after the message.
//! The caller owns the GPIO. Use [`spi::external::Select::port`] around
//! [`Secondary`] so the GPIO observes the full setup and hold intervals.
use crate::{Controller, Error, Invalid, Protocol, Result, State, Unsupported};
use hw::{Diag, Mmio, Sleep};
use spi::{Client, Spi, Transfer, Word, Words, external::Preflight};

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Route {
    Native,
    External,
}
impl Route {
    // SLAVE_AUTO, NSC_CNT_2 and SIG_INACT as left by disable_cs.
    pub(crate) const fn selection(self) -> u32 {
        match self {
            Self::Native => 0,
            Self::External => 1 | 2 | (2 << 4),
        }
    }
}

pub(crate) trait Routed: Preflight<Error = Error> {
    async fn routed<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        word: Word,
        ops: &mut [Transfer<'_>],
        route: Route,
    ) -> Result<()>;
}

/// Borrow one idle USI port for an external SPI target. This view
/// supplies data clocks and force-quiesce. The host drives the GPIO.
/// It shares serial frequency and feedback with the native port.
/// The host must recover both master and external selector after
/// cancellation before making the native port available again.
pub struct Secondary<'a, S> {
    master: &'a mut S,
    cs: u8,
    native: u8,
}
impl<'a, S> Secondary<'a, S> {
    pub(crate) fn new(master: &'a mut S, state: State, protocol: Protocol, cs: u8) -> Result<Self> {
        let Protocol::Spi { cs: native, .. } = protocol else {
            return Err(Invalid::State.into());
        };
        if state != State::Running {
            return Err(Invalid::State.into());
        }
        if cs == native {
            return Err(Unsupported::Select.into());
        }
        Ok(Self { master, cs, native })
    }
    fn client(&self, client: Client) -> Result<Client> {
        if client.cs != self.cs {
            return Err(Unsupported::Select.into());
        }
        Ok(Client {
            cs: self.native,
            ..client
        })
    }
}
impl<M: Mmio> Controller<M> {
    /// Borrow the SPI clock and data pins for a distinct GPIO-selected
    /// client. Wrap the returned view in [`spi::external::Select::port`].
    pub fn secondary(&mut self, cs: u8) -> Result<Secondary<'_, Self>> {
        Secondary::new(self, self.state, self.cfg.protocol, cs)
    }
}
impl<S: Routed> Spi for Secondary<'_, S> {
    type Error = Error;
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> impl Future<Output = Result<()>> {
        self.transfer_words(h, client, Word::Byte, ops)
    }
}
impl<S: Routed> Preflight for Secondary<'_, S> {
    fn preflight(&mut self, client: Client, word: Word, bytes: usize) -> Result<()> {
        self.master.preflight(self.client(client)?, word, bytes)
    }
}
impl<S: Routed> Words for Secondary<'_, S> {
    async fn transfer_words<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        word: Word,
        ops: &mut [Transfer<'_>],
    ) -> Result<()> {
        self.master
            .routed(h, self.client(client)?, word, ops, Route::External)
            .await
    }
}
