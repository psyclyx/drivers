//! In-cell controllers that lose SRAM when the display resets.
//! Keep each acknowledged mode until explicitly replaced. Restore
//! the selected modes after download and before rearming the IRQ.
//! linux: touchpanel_common_driver.c operate_mode_switch.
use crate::power::{self, Platform};
use core::future::Future;
use hw::{Diag, Sleep, error::BusError};

/// Firmware edge rejection orientation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Edge {
    /// Vertical display.
    Portrait,
    /// Landscape, turned 90 degrees.
    Landscape90,
    /// Landscape, turned 270 degrees.
    Landscape270,
}
/// A persistent setting independent of the panel's command IDs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Setting {
    /// Edge and palm rejection.
    Edge(Edge),
    /// External charger connected.
    Charging(bool),
    /// Headset connected.
    Headset(bool),
    /// Low-latency game mode.
    Game(bool),
}

/// Overrides to replay after firmware reset. None preserves each
/// image's default. Omit modes that should expire on screen blank.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Settings {
    /// Active rejection orientation.
    pub edge: Option<Edge>,
    /// Current charging state.
    pub charging: Option<bool>,
    /// Wired headset state.
    pub headset: Option<bool>,
    /// Game mode.
    pub game: Option<bool>,
}
impl Settings {
    /// Keep all image defaults.
    pub const NONE: Self = Self {
        edge: None,
        charging: None,
        headset: None,
        game: None,
    };
    /// Update a single acknowledged setting.
    pub fn record(&mut self, value: Setting) {
        match value {
            Setting::Edge(v) => self.edge = Some(v),
            Setting::Charging(v) => self.charging = Some(v),
            Setting::Headset(v) => self.headset = Some(v),
            Setting::Game(v) => self.game = Some(v),
        }
    }
    /// Ordered active overrides. Each control appears at most once.
    pub fn active(self) -> impl Iterator<Item = Setting> {
        [
            self.edge.map(Setting::Edge),
            self.charging.map(Setting::Charging),
            self.headset.map(Setting::Headset),
            self.game.map(Setting::Game),
        ]
        .into_iter()
        .flatten()
    }
}

/// Operations shared by volatile panel firmware. Each concrete driver
/// owns its image parser, transport protocol and suspend payloads.
pub trait Volatile<B: ?Sized, I: ?Sized> {
    /// Native panel errors.
    type Error: BusError;
    /// Deep sleep or chip-specific wake configuration.
    type Suspend: Copy;
    /// Maximum additional downloads after this error, each after
    /// a fresh dedicated reset. Shared display resets always return
    /// control to the display owner instead.
    fn download_retries(&self, _error: &Self::Error) -> u8 {
        0
    }
    /// Program a verified application.
    fn download<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        image: &I,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Change a mode on the running application.
    fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        v: Setting,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Enter low power with the requested sensing configuration.
    fn sleep<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        suspend: Self::Suspend,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}

/// Reset ownership at each firmware download.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reset {
    /// Pulse the touch reset line through the supplied platform.
    Pulse,
    /// The host has already handled the shared display reset.
    External,
}

/// Borrowed power worker for an in-cell touchscreen. Use with
/// [`power::Session`] while the caller holds the bus and display clocks.
pub struct Panel<'a, D, I: ?Sized, S> {
    /// Report and diagnostic interface.
    pub controller: &'a mut D,
    /// Validated firmware retained for recovery.
    pub image: &'a I,
    /// Active overrides to restore after reset.
    pub settings: Settings,
    /// Hardware-specific low power behavior.
    pub suspend: S,
    /// Dedicated or shared reset.
    pub reset: Reset,
}
impl<'a, D, I: ?Sized, S> Panel<'a, D, I, S> {
    /// Bind a controller and verified image, preserving firmware defaults.
    pub const fn new(controller: &'a mut D, image: &'a I, suspend: S, reset: Reset) -> Self {
        Self {
            controller,
            image,
            suspend,
            reset,
            settings: Settings::NONE,
        }
    }
    /// Issue one command and remember it only after success.
    pub async fn set<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        v: Setting,
    ) -> Result<(), D::Error>
    where
        D: Volatile<B, I, Suspend = S>,
    {
        self.controller.apply(bus, h, v).await?;
        self.settings.record(v);
        Ok(())
    }
}
impl<B: ?Sized, D: Volatile<B, I, Suspend = S>, I: ?Sized, S: Copy> power::Panel<B>
    for Panel<'_, D, I, S>
{
    type Error = D::Error;
    async fn start<P: Platform + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        p: &mut P,
    ) -> Result<(), power::Error<D::Error, P::Error>> {
        let mut retries = 0;
        loop {
            if self.reset == Reset::Pulse {
                p.reset(h).await.map_err(power::Error::Platform)?;
            }
            match self.controller.download(bus, h, self.image).await {
                Ok(()) => break,
                Err(e)
                    if self.reset == Reset::Pulse
                        && retries < self.controller.download_retries(&e) =>
                {
                    retries += 1;
                }
                Err(e) => return Err(power::Error::Panel(e)),
            }
        }
        for v in self.settings.active() {
            self.controller
                .apply(bus, h, v)
                .await
                .map_err(power::Error::Panel)?;
        }
        Ok(())
    }
    async fn suspend<P: Platform + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        _: &mut P,
    ) -> Result<(), power::Error<D::Error, P::Error>> {
        self.controller
            .sleep(bus, h, self.suspend)
            .await
            .map_err(power::Error::Panel)
    }
    async fn resume<P: Platform + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        p: &mut P,
    ) -> Result<(), power::Error<D::Error, P::Error>> {
        self.start(bus, h, p).await
    }
}
