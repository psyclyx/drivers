//! In-cell power and recovery using the caller's validated application.
use crate::{Command, Controller, Error, Firmware};
use hw::{Diag, Sleep};
use spi::Spi;
use touch::control::{Setting, Volatile};

/// Powered suspend policy for [`Panel`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Suspend {
    /// Stop event delivery.
    Sleep,
    /// Keep sensing gestures selected by the three firmware mask bytes.
    Gesture([u8; 3]),
}
/// In-cell worker for [`touch::power::Session`]. Configure
/// [`Suspend::Gesture`] for a retained IRQ and use
/// [`touch::power::Session::suspend_wake`].
pub type Panel<'a, 'fw> = touch::control::Panel<'a, Controller, Firmware<'fw>, Suspend>;

impl From<Setting> for Command {
    fn from(value: Setting) -> Self {
        match value {
            Setting::Edge(edge) => Self::Edge(edge),
            Setting::Charging(v) => Self::Charging(v),
            Setting::Headset(v) => Self::Headset(v),
            Setting::Game(v) => Self::Game(v),
        }
    }
}
impl<B: Spi + ?Sized> Volatile<B, Firmware<'_>> for Controller {
    type Error = Error;
    type Suspend = Suspend;
    fn download_retries(&self, error: &Error) -> u8 {
        match error {
            Error::Device(crate::Fault::Crc | crate::Fault::Ack(_)) | Error::Timeout { .. } => {
                self.config().retries.download
            }
            _ => 0,
        }
    }
    async fn download<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        image: &Firmware<'_>,
    ) -> Result<(), Error> {
        self.start(bus, h, image).await.map(drop)
    }
    async fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        v: Setting,
    ) -> Result<(), Error> {
        self.command(bus, h, v.into()).await
    }
    async fn sleep<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        suspend: Suspend,
    ) -> Result<(), Error> {
        let cmd = match suspend {
            Suspend::Sleep => Command::Sleep,
            Suspend::Gesture(mask) => Command::Gesture(mask),
        };
        self.command(bus, h, cmd).await
    }
}
