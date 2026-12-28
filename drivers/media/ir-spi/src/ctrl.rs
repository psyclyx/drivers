//! Burst submission.
use crate::{Burst, Error, Invalid, Result, error::bus};
use hw::{Diag, Sleep, lifecycle::enter};
use spi::{Client, Spi, Transfer};

/// Transmitter lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Dark and ready.
    Ready,
    /// A burst was submitted. The data line may be left high.
    Sending,
    /// The adapter reported an error with the same consequence.
    Failed,
}
hw::staged! {
    State {
        Ready => Running,
        Sending => Handoff,
        Failed => Failed,
    }
}

/// One infrared LED on an SPI data output. No I/O on drop.
#[must_use]
pub struct Blaster {
    client: Client,
    state: State,
}
impl Blaster {
    /// Adopt the client. The data line must be idle low.
    pub const fn new(client: Client) -> Self {
        Self {
            client,
            state: State::Ready,
        }
    }
    /// Current state. Anything but [`State::Ready`] needs [`Self::quiet`].
    pub const fn state(&self) -> State {
        self.state
    }
    async fn put<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        bytes: &[u8],
    ) -> Result<()> {
        enter(h, &mut self.state, State::Sending);
        let result = b
            .transfer(h, self.client, &mut [Transfer::Write(bytes)])
            .await
            .map_err(bus);
        let to = if result.is_ok() {
            State::Ready
        } else {
            State::Failed
        };
        enter(h, &mut self.state, to);
        result
    }
    /// Emit a burst as one message. linux: oplus_ir_spi_write.
    pub async fn send<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        burst: Burst<'_>,
    ) -> Result<()> {
        if self.state != State::Ready {
            return Err(Error::Invalid(Invalid::State));
        }
        self.put(b, h, burst.bytes()).await
    }
    /// Clock one dark byte after an interrupted burst. Many adapters hold
    /// the last data bit, which would leave the LED lit. Recover the
    /// adapter first. Linux has no counterpart.
    pub async fn quiet<B: Spi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.put(b, h, &[0]).await
    }
}
