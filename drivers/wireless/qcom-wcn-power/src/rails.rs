//! Supply votes of one radio, recorded before they are requested.
//!
//! linux: cnss2/power.c cnss_vreg_on_single, cnss_vreg_off_single,
//! cnss_vreg_unvote_single; btpower.c vreg_configure, vreg_disable.
use crate::{Board, Error, Fault, Rail, Result, Side};
use hw::{Diag, Kind, Sleep, error::BusError, wait::delay};
use regulator::demand::Demand;

/// Width of the ownership record.
pub(crate) const MAX: usize = 16;

pub(crate) struct Rails<'a> {
    pub(crate) plan: &'a [Rail],
    side: Side,
    held: u16,
}
impl<'a> Rails<'a> {
    pub(crate) const fn new(side: Side, plan: &'a [Rail]) -> Self {
        Self {
            plan,
            side,
            held: 0,
        }
    }
    /// Every accepted plan fits the record and asks for real windows.
    pub(crate) fn valid(&self) -> bool {
        self.plan.len() <= MAX && self.plan.iter().all(|r| r.demand(true).valid())
    }
    /// Assume every vote is held.
    pub(crate) fn adopt(&mut self) {
        for i in 0..self.plan.len() {
            self.held |= 1 << i;
        }
    }
    pub(crate) const fn held(&self) -> u16 {
        self.held
    }
    async fn vote<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        i: usize,
        request: Demand,
    ) -> Result<()> {
        b.demand(h, self.side, i, request)
            .await
            .map_err(|e| match e.bus_kind() {
                Kind::Gone => Error::Gone,
                kind => Fault::Rail(self.side, i as u8, kind).into(),
            })
    }
    pub(crate) async fn on<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        for (i, rail) in self.plan.iter().enumerate() {
            self.held |= 1 << i;
            if !rail.settle.is_zero() {
                self.vote(b, h, i, rail.demand(false)).await?;
                delay(h, rail.settle).await;
            }
            self.vote(b, h, i, rail.demand(true)).await?;
        }
        Ok(())
    }
    /// WLAN releases in reverse, Bluetooth in plan order.
    fn order(&self) -> impl Iterator<Item = usize> + use<> {
        let n = self.plan.len();
        let reverse = self.side == Side::Wlan;
        (0..n).map(move |i| if reverse { n - 1 - i } else { i })
    }
    /// Try every held supply. The first failure is reported, and what
    /// failed stays on record for another attempt.
    pub(crate) async fn off<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let mut result = Ok(());
        for i in self.order() {
            if self.held & (1 << i) != 0 {
                let vote = self.vote(b, h, i, Demand::OFF).await;
                if vote.is_ok() {
                    self.held &= !(1 << i);
                }
                result = result.and(vote);
            }
        }
        result
    }
    /// Drop or restore floors and loads with the supplies on.
    pub(crate) async fn relax<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        relaxed: bool,
    ) -> Result<()> {
        for i in self.order() {
            let rail = self.plan[i];
            if rail.relax {
                let full = rail.demand(true);
                let request = if relaxed { full.relaxed() } else { full };
                self.vote(b, h, i, request).await?;
            }
        }
        Ok(())
    }
}
