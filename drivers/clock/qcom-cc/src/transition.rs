//! Preserve parent clocks across mux changes and sequence the voltage rails.
use crate::{
    Power, Rail, Result,
    error::supply,
    hardware::Hardware,
    plan::Plan,
    tree::{Frequency, Kind, Root, Source},
};
use hw::{Diag, Mmio, Sleep};
struct Change<'a> {
    prior: &'a Plan,
    target: &'a Plan,
    replay: bool,
}
impl Change<'_> {
    async fn voltage<P: Power + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        power: &mut P,
        h: &H,
        raising: bool,
    ) -> Result<()> {
        for rail in if raising {
            [Rail::Mx, Rail::Cx]
        } else {
            [Rail::Cx, Rail::Mx]
        } {
            let old = self.prior.levels[rail as usize];
            let new = self.target.levels[rail as usize];
            if raising && (new > old || self.replay && new.max(old) != 0) {
                power.set(h, rail, old.max(new)).await.map_err(supply)?;
            } else if !raising && new < old {
                power.set(h, rail, new).await.map_err(supply)?;
            }
        }
        Ok(())
    }
    fn retuning(&self, hw: &Hardware<impl Mmio>, r: Root) -> Result<bool> {
        let f = self.prior.setting(r).f;
        let Source::Local(id) = r.parent(f.sel)? else {
            return Ok(false);
        };
        let pll = if let Kind::Post(post) = hw.block.clock(id)?.kind {
            post.parent
        } else {
            id
        };
        Ok(self.target.rate(pll) > 0 && self.prior.rate(pll) != self.target.rate(pll))
    }
    async fn park(
        &self,
        hw: &mut Hardware<impl Mmio>,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        // Disable leaves first. A replay includes gates whose previous
        // transition may have reached hardware before its future was dropped.
        for d in hw.block.clocks().iter().rev() {
            if let Kind::Branch(g) = d.kind
                && self.target.rate(d.id) == 0
                && self.prior.rate(d.id) != 0
            {
                hw.branch(h, g, false).await?;
            }
        }
        for d in hw.block.clocks() {
            if let Kind::Root(root) = d.kind
                && root.safe
                && self.prior.rate(d.id) != 0
                && self.prior.setting(root).dfs.is_none()
                && (self.target.rate(d.id) == 0 || self.retuning(hw, root)?)
            {
                hw.root(h, root, Frequency::XO, 1, 2).await?;
            }
        }
        Ok(())
    }
    async fn parents(
        &self,
        hw: &mut Hardware<impl Mmio>,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        for d in hw.block.clocks() {
            let Kind::Pll(p) = d.kind else { continue };
            let new = self.target.rate(d.id);
            let old = self.prior.rate(d.id);
            if new == 0 || !self.replay && new == old {
                continue;
            }
            let current = hw.factor(p)?.rate()?;
            if p.variable
                && (current < new || current.abs_diff(new) > 500 || self.replay && old != new)
            {
                hw.retune(h, p, new).await?;
            }
            if old == 0 || self.replay {
                hw.pll(h, p, true).await?;
            }
        }
        for d in hw.block.clocks() {
            if let Kind::Divider(div) = d.kind
                && !div.read_only
                && self.target.rate(d.id) != 0
                && (self.replay
                    || self.prior.rate(d.id) == 0
                    || self.prior.display_divisor != self.target.display_divisor)
            {
                hw.divide(div, self.target.display_divisor)?;
            }
        }
        Ok(())
    }
    async fn resume(
        &self,
        hw: &mut Hardware<impl Mmio>,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        for d in hw.block.clocks() {
            let Kind::Root(r) = d.kind else { continue };
            let new = self.target.setting(r);
            if self.target.rate(d.id) == 0 || new.dfs.is_some() {
                continue;
            }
            if self.replay
                || self.prior.rate(d.id) == 0
                || self.prior.setting(r) != new
                || self.retuning(hw, r)?
            {
                hw.root(h, r, new.f, new.duty.0, new.duty.1).await?;
            }
        }
        // Release old sources only after the new muxes latch.
        for d in hw.block.clocks() {
            if let Kind::Pll(p) = d.kind
                && self.prior.rate(d.id) != 0
                && self.target.rate(d.id) == 0
            {
                hw.pll(h, p, false).await?;
            }
        }
        for d in hw.block.clocks() {
            if let Kind::Branch(g) = d.kind
                && self.target.rate(d.id) != 0
                && (self.replay || self.prior.rate(d.id) == 0)
            {
                hw.branch(h, g, true).await?;
            }
        }
        Ok(())
    }
}
pub(crate) async fn drive<M: Mmio, P: Power + ?Sized, H: Sleep + Diag + ?Sized>(
    hw: &mut Hardware<M>,
    power: &mut P,
    h: &H,
    prior: &Plan,
    target: &Plan,
    replay: bool,
) -> Result<()> {
    let change = Change {
        prior,
        target,
        replay,
    };
    change.voltage(power, h, true).await?;
    change.park(hw, h).await?;
    change.parents(hw, h).await?;
    change.resume(hw, h).await?;
    change.voltage(power, h, false).await
}
