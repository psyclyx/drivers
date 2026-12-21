//! Shared and dedicated supply transitions.
//!
//! linux: qm35-spi.c qm35_regulators_set votes VDD1 through VDD4 in
//! order. Multiple consumer terminals may resolve to the same physical
//! output. Use one [`Supply`] per distinct provider and group all of
//! its terminals. A supplier shared with another peripheral can be a
//! dedicated [`regulator::shared::Port`] in the upstream vote manager.
//! Keep the supply objects between start, recovery and release.

use crate::{Controller, Invalid, Link, Rails, Result};
use hw::{Diag, Kind, Sleep, error::BusError};
use regulator::{Level, Manager};

/// One initially withdrawn provider and one request per terminal.
/// The provider defines the nonzero active level. See [`Controller::start_with`].
pub struct Supply<R> {
    provider: R,
    terminals: Rails,
    level: u16,
    manager: Manager<4>,
}
impl<R> Supply<R> {
    /// Bind a provider to one or more VDD terminals. Validate the
    /// collection against [`crate::Config::rails`] before the first vote.
    pub fn new(provider: R, terminals: Rails, level: u16) -> Result<Self> {
        if level == 0 || terminals.0 == 0 || terminals.0 & !15 != 0 {
            return Err(Invalid::Wiring.into());
        }
        Ok(Self {
            provider,
            terminals,
            level,
            manager: Manager::new(),
        })
    }
    /// Physical connections described by this entry.
    pub const fn terminals(&self) -> Rails {
        self.terminals
    }
    /// Last confirmed aggregate request.
    pub fn demand(&self) -> u16 {
        self.manager.demand()
    }
    /// Reconciliation required before the next request.
    pub const fn pending(&self) -> bool {
        self.manager.pending()
    }
    /// Inspect provider status without updating the supply behind
    /// the manager's back.
    pub const fn provider(&self) -> &R {
        &self.provider
    }
}

fn check<R>(rails: Rails, supplies: &[Supply<R>]) -> Result<()> {
    let mut seen = 0;
    for s in supplies {
        if seen & s.terminals.0 != 0 {
            return Err(Invalid::Wiring.into());
        }
        seen |= s.terminals.0;
    }
    if seen != rails.0 {
        return Err(Invalid::Wiring.into());
    }
    Ok(())
}
pub(crate) trait Vote {
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        rail: Rails,
        on: bool,
    ) -> core::result::Result<bool, Kind>;
}
pub(crate) struct Callback<'a, F>(pub(crate) &'a mut F);
impl<F: AsyncFnMut(Rails, bool) -> bool> Vote for Callback<'_, F> {
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        rail: Rails,
        on: bool,
    ) -> core::result::Result<bool, Kind> {
        Ok((self.0)(rail, on).await)
    }
}
struct Levels<'a, R, B: ?Sized> {
    supplies: &'a mut [Supply<R>],
    bus: &'a mut B,
}
impl<R: Level<B>, B: ?Sized> Vote for Levels<'_, R, B> {
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        rail: Rails,
        on: bool,
    ) -> core::result::Result<bool, Kind> {
        let s = self
            .supplies
            .iter_mut()
            .find(|p| p.terminals.contains(rail))
            .ok_or(Kind::Invalid)?;
        s.manager
            .recover(&mut s.provider, self.bus, h)
            .await
            .map_err(|e| e.bus_kind())?;
        let mut port = s
            .manager
            .port(&mut s.provider, rail.0.trailing_zeros() as usize)
            .ok_or(Kind::Invalid)?;
        port.level(self.bus, h, if on { s.level } else { 0 })
            .await?;
        Ok(true)
    }
}

impl<P: Copy> Controller<P> {
    /// Start with [`regulator::Level`] providers on one transport. Check
    /// that every requested terminal has exactly one provider. On
    /// cancellation or failure use [`Self::stop_with`] with the same
    /// providers and transport. Recover any upstream bus first.
    pub async fn start_with<
        L: Link<Pin = P> + ?Sized,
        H: Sleep + Diag + ?Sized,
        R: Level<B>,
        B: ?Sized,
    >(
        &mut self,
        l: &mut L,
        h: &H,
        supplies: &mut [Supply<R>],
        b: &mut B,
    ) -> Result<()> {
        check(self.config.rails, supplies)?;
        self.power_on(l, h, &mut Levels { supplies, bus: b }).await
    }
    /// Hold reset, reconcile interrupted requests and remove the votes.
    /// A failed withdrawal retains the supply for a later retry.
    pub async fn stop_with<
        L: Link<Pin = P> + ?Sized,
        H: Sleep + Diag + ?Sized,
        R: Level<B>,
        B: ?Sized,
    >(
        &mut self,
        l: &mut L,
        h: &H,
        supplies: &mut [Supply<R>],
        b: &mut B,
    ) -> Result<()> {
        check(self.config.rails, supplies)?;
        self.power_off(l, h, &mut Levels { supplies, bus: b }).await
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(4)]
fn connections() {
    let a = Rails(kani::any());
    let b = Rails(kani::any());
    let targets = Rails(kani::any());
    if let (Ok(first), Ok(second)) = (Supply::new((), a, 1), Supply::new((), b, 1)) {
        assert!(a.0 > 0 && a.0 < 16 && b.0 > 0 && b.0 < 16);
        assert_eq!(
            check(targets, &[first, second]).is_ok(),
            a.0 & b.0 == 0 && a.0 | b.0 == targets.0
        );
    }
}
