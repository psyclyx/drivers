//! Linux rpm_smd_cooling_device.c and regulator_cdev.c.
use crate::{Invalid, Result, error::bus};
use hw::{Diag, Sleep};
use regulator::Standby;
use rpm::{Resource, Rpm, Set, Vote};
use thermal::Connection;

/// One cooling device's policy-independent properties.
pub trait Config {
    /// Initial request at attach. No request for an inactive rail.
    const INITIAL: Option<u32>;
    /// Highest valid cooling state.
    fn maximum(&self) -> u32;
    /// Resolve a thermal framework request before touching the bus.
    fn select(&self, state: u32) -> Result<u32>;
}
/// Apply one device's vote to a short-lived bus binding.
pub trait Target<B: ?Sized>: Config {
    /// `None` withdraws the client entirely.
    fn apply<H: Diag + Sleep + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        state: Option<u32>,
    ) -> impl core::future::Future<Output = Result<()>>;
}

/// RPM resource, little-endian THRM.
pub const RESOURCE: Resource = Resource::new(*b"thrm", 0);
/// Temperature band parameter.
pub const KEY: u32 = 1;

/// Firmware temperature band codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Band {
    /// Lowest band.
    CriticalCold = 1,
    /// Startup band.
    Cold = 2,
    /// Below normal.
    Cool = 3,
    /// Neutral setting.
    Normal = 4,
    /// Above normal.
    Warm = 5,
    /// High temperature.
    Hot = 6,
    /// Highest band.
    CriticalHot = 7,
}
impl Band {
    /// Linux rpm_smd_set_cur_state clamps excessive values. Zero is
    /// a separate logical state encoded as the normal band.
    #[inline]
    #[must_use]
    pub const fn from_state(state: u32) -> Self {
        match state {
            0 | 4 => Self::Normal,
            1 => Self::CriticalCold,
            2 => Self::Cold,
            3 => Self::Cool,
            5 => Self::Warm,
            6 => Self::Hot,
            _ => Self::CriticalHot,
        }
    }
}
/// Configuration for the single RPM SMD temperature resource.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Temperature;
impl Config for Temperature {
    const INITIAL: Option<u32> = Some(Band::Cold as u32);
    fn maximum(&self) -> u32 {
        Band::CriticalHot as u32
    }
    fn select(&self, state: u32) -> Result<u32> {
        Ok(state.min(self.maximum()))
    }
}
impl<B: Rpm + ?Sized> Target<B> for Temperature {
    async fn apply<H: Diag + Sleep + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        state: Option<u32>,
    ) -> Result<()> {
        let band = Band::from_state(state.unwrap_or(0));
        b.vote(h, Set::Active, RESOURCE, &[Vote::word(KEY, band as u32)])
            .await
            .map_err(bus)
    }
}
/// One supply's cooling levels. Entry zero is the standby level.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Rail<'a>(&'a [u16]);
impl<'a> Rail<'a> {
    /// At least one state is needed. Zero cannot encode an enabled level.
    pub fn new(levels: &'a [u16]) -> Result<Self> {
        if levels.is_empty() || levels.len() > u32::MAX as usize || levels[1..].contains(&0) {
            return Err(Invalid::Table.into());
        }
        Ok(Self(levels))
    }
    /// Provider-specific level for this cooling state.
    #[inline]
    pub fn level(&self, state: u32) -> Result<u16> {
        Ok(*self.0.get(state as usize).ok_or(Invalid::Level(state))?)
    }
}
impl Config for Rail<'_> {
    const INITIAL: Option<u32> = None;
    fn maximum(&self) -> u32 {
        self.0.len() as u32 - 1
    }
    fn select(&self, state: u32) -> Result<u32> {
        self.level(state).map(|_| state)
    }
}
impl<B: ?Sized, P: Standby<B> + ?Sized> Target<Connection<'_, P, B>> for Rail<'_> {
    async fn apply<H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Connection<'_, P, B>,
        h: &H,
        state: Option<u32>,
    ) -> Result<()> {
        match state {
            Some(0) => c.provider.standby(c.bus, h, self.0[0]).await,
            Some(v) => c.provider.level(c.bus, h, self.level(v)?).await,
            None => c.provider.level(c.bus, h, 0).await,
        }
        .map_err(bus)
    }
}
