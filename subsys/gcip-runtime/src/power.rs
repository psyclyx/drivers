use crate::{Change, Invalid, Provider, Result, error::failed};
use hw::Hal;

/// Firmware minimum interconnect requests in kHz.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Votes {
    /// Internal fabric floor.
    pub interconnect: u32,
    /// Memory fabric floor.
    pub memory: u32,
    /// Coherent bus floor.
    pub coherent: u32,
    /// DynamIQ shared unit floor.
    pub dsu: u32,
    /// Apply the dedicated TPU traffic shaping scenario.
    pub scenario: bool,
}

/// Ordered runtime power, thermal presence and frequency votes.
///
/// A failed enable can have partial effects. Always call `disable` in
/// cleanup after all hardware and DMA accesses have stopped.
#[derive(Debug, Default)]
pub struct Power {
    releasing: bool,
    block: bool,
    thermal: bool,
    clock: bool,
    confirmed: Option<u32>,
}
impl Power {
    /// True from the first attempt until confirmed complete release.
    pub const fn held(&self) -> bool {
        self.block
    }
    /// Last confirmed frequency floor. Ambiguous transitions invalidate it.
    pub const fn rate(&self) -> Option<u32> {
        self.confirmed
    }
    /// Enable the block, notify the thermal controller and set its
    /// initial operating rate. Starts from a fully released state.
    pub async fn enable<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        khz: u32,
    ) -> Result<()> {
        if self.held() {
            return Err(Invalid::State.into());
        }
        if khz == 0 {
            return Err(Invalid::Rate.into());
        }
        self.block = true;
        p.apply(h, Change::Block(true)).await.map_err(failed)?;
        self.thermal = true;
        p.apply(h, Change::Thermal(true)).await.map_err(failed)?;
        self.clock = true;
        self.set(h, p, khz).await
    }
    /// Replace the current rate request. Identical confirmed votes
    /// require no provider call.
    pub async fn set<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        khz: u32,
    ) -> Result<()> {
        if !self.clock || self.releasing {
            return Err(Invalid::State.into());
        }
        if khz == 0 {
            return Err(Invalid::Rate.into());
        }
        if self.confirmed != Some(khz) {
            self.confirmed = None;
            p.apply(h, Change::Rate(khz)).await.map_err(failed)?;
            self.confirmed = Some(khz);
        }
        Ok(())
    }
    /// Drop all requests in reverse order. Safe to retry after failures.
    pub async fn disable<H: Hal + ?Sized>(&mut self, h: &H, p: &mut impl Provider) -> Result<()> {
        self.releasing = true;
        self.confirmed = None;
        if self.clock {
            p.apply(h, Change::Rate(0)).await.map_err(failed)?;
            self.clock = false;
        }
        if self.thermal {
            p.apply(h, Change::Thermal(false)).await.map_err(failed)?;
            self.thermal = false;
        }
        if self.block {
            p.apply(h, Change::Block(false)).await.map_err(failed)?;
            self.block = false;
        }
        self.releasing = false;
        Ok(())
    }
}
