//! Preserve parent clocks across mux changes and sequence the voltage rails.
use crate::{
    Block, Power, Rail, Result,
    error::supply,
    hardware::Hardware,
    plan::{Mask, Plan},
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
        floor: [u16; 3],
        raising: bool,
    ) -> Result<()> {
        for rail in if raising {
            [Rail::Mx, Rail::Cx, Rail::Gx]
        } else {
            [Rail::Gx, Rail::Cx, Rail::Mx]
        } {
            let old = self.prior.levels[rail as usize];
            let new = self.target.levels[rail as usize];
            let high = old.max(new).max(floor[rail as usize]);
            if raising && (high > old || self.replay && high != 0) {
                power.set(h, rail, high).await.map_err(supply)?;
            } else if !raising && new < high {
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
    /// PLLs whose multiplier this change writes, one bit per binding.
    fn retunes(&self, hw: &Hardware<impl Mmio>) -> Result<u32> {
        let mut set = 0;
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
                set |= 1 << d.id;
            }
        }
        Ok(set)
    }
    /// PLLs that must not feed a root while this change runs. Linux never
    /// parks an idle root before it stops the PLL behind it, and the other
    /// blocks keep to that.
    fn moving(&self, hw: &Hardware<impl Mmio>, retunes: u32) -> u32 {
        let mut set = retunes;
        if hw.block == Block::Gpucc {
            for d in hw.block.clocks() {
                if matches!(d.kind, Kind::Pll(_))
                    && self.prior.rate(d.id) != 0
                    && self.target.rate(d.id) == 0
                {
                    set |= 1 << d.id;
                }
            }
        }
        set
    }
    /// Is an idle root still fed by a running PLL that is about to move?
    /// An interrupted shutdown leaves the leaves gated and the root on
    /// its PLL, and firmware may hand over the same arrangement.
    fn exposed(hw: &Hardware<impl Mmio>, r: Root, moving: u32) -> Result<bool> {
        if moving == 0 || r.dfs {
            return Ok(false);
        }
        let Some(sel) = hw.selected(r)? else {
            return Ok(true);
        };
        let Source::Local(id) = r.parent(sel)? else {
            return Ok(false);
        };
        let (id, kind) = match hw.block.clock(id)?.kind {
            Kind::Post(post) => (post.parent, hw.block.clock(post.parent)?.kind),
            kind => (id, kind),
        };
        let Kind::Pll(p) = kind else {
            return Ok(false);
        };
        Ok(moving & (1 << id) != 0 && hw.pll_enabled(p)?)
    }
    /// The idle roots to park, and the levels that lets them run at.
    /// Parking spins a root up on its old source for a moment, at a rate
    /// no plan accounts for.
    fn strays(&self, hw: &Hardware<impl Mmio>, retunes: u32) -> Result<(Mask, [u16; 3])> {
        let moving = self.moving(hw, retunes);
        let mut set = Mask::default();
        let mut floor = [0; 3];
        for d in hw.block.clocks() {
            // Elsewhere look only at roots this driver itself was running.
            // Firmware may own the others, down to their registers.
            if let Kind::Root(root) = d.kind
                && root.safe
                && self.prior.rate(d.id) == 0
                && (hw.block == Block::Gpucc || self.replay && self.target.rate(d.id) != 0)
                && Self::exposed(hw, root, moving)?
            {
                set.set(d.id);
                let level = &mut floor[d.limits.supply as usize];
                *level = (*level).max(d.limits.levels.last().map_or(0, |l| l.1));
            }
        }
        Ok((set, floor))
    }
    async fn park(
        &self,
        hw: &mut Hardware<impl Mmio>,
        h: &(impl Sleep + Diag + ?Sized),
        strays: Mask,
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
            let Kind::Root(root) = d.kind else { continue };
            if !root.safe {
                continue;
            }
            let park = if self.prior.rate(d.id) == 0 {
                strays.contains(d.id)
            } else {
                self.prior.setting(root).dfs.is_none()
                    && (self.target.rate(d.id) == 0 || self.retuning(hw, root)?)
            };
            if park {
                hw.root(h, root, Frequency::XO, 1, 2).await?;
            }
        }
        Ok(())
    }
    async fn parents(
        &self,
        hw: &mut Hardware<impl Mmio>,
        h: &(impl Sleep + Diag + ?Sized),
        retunes: u32,
    ) -> Result<()> {
        for d in hw.block.clocks() {
            let Kind::Pll(p) = d.kind else { continue };
            let new = self.target.rate(d.id);
            let old = self.prior.rate(d.id);
            if new == 0 || !self.replay && new == old {
                continue;
            }
            if retunes & (1 << d.id) != 0 {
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
    let retunes = change.retunes(hw)?;
    let (strays, floor) = change.strays(hw, retunes)?;
    change.voltage(power, h, floor, true).await?;
    change.park(hw, h, strays).await?;
    change.parents(hw, h, retunes).await?;
    change.resume(hw, h).await?;
    change.voltage(power, h, floor, false).await
}
