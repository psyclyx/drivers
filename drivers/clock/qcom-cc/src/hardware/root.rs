//! RCG2 roots, M/N/D counters and read-only GENI performance levels.
use super::{Hardware, check, read, update};
use crate::{
    Error, Fault, Inputs, Invalid, Result, Wait,
    regs::{
        CFG_MASK, CFG_RCGR, CMD_RCGR, D_REG, HW_CLK_CTRL, M_REG, N_REG, PLL_USER_CTL, ROOT_EN,
        SE_CMD_DFSR, SE_PERF_DFSR, SE_PERF_M_DFSR, SE_PERF_N_DFSR, UPDATE,
    },
    tree::{Frequency, Kind, Layout, Post, Root, Source},
    wire,
};
use hw::{Diag, Field, Mmio, Sleep, Window, wait};
impl<M: Mmio> Hardware<M> {
    pub(crate) fn post_div(&self, post: Post) -> Result<u32> {
        let Some(shift) = post.shift else {
            return Ok(u32::from(post.div));
        };
        let Kind::Pll(p) = self.block.clock(post.parent)?.kind else {
            return Err(Error::Invalid(Invalid::Config));
        };
        if p.layout.evo() {
            // Linux divides by one for a code its table does not hold.
            let code = self.evo_post(p, shift, post.width)?;
            let known = code == u32::from(post.div) - 1;
            return Ok(if known { u32::from(post.div) } else { 1 });
        }
        let val = read(&self.regs, PLL_USER_CTL.at(p.base, 1))?;
        let code = (val >> shift) & ((1 << post.width) - 1);
        if p.layout == Layout::Agera {
            return Ok(1 << code.count_ones());
        }
        let expected = if post.div == 2 { 1 } else { 3 };
        if code == expected {
            Ok(u32::from(post.div))
        } else if code == 0 {
            Ok(1)
        } else {
            Err(Error::Device(Fault::Divider))
        }
    }
    pub(crate) fn source(&self, inputs: Inputs, src: Source) -> Result<u32> {
        match src {
            Source::Input(input) => inputs.rate(input),
            Source::Local(id) => {
                let (pll_id, div) = match self.block.clock(id)?.kind {
                    Kind::Post(p) => (p.parent, self.post_div(p)?),
                    Kind::Pll(_) => (id, 1),
                    _ => return Err(Error::Device(Fault::Parent)),
                };
                let Kind::Pll(p) = self.block.clock(pll_id)?.kind else {
                    return Err(Error::Device(Fault::Parent));
                };
                Ok(self.pll_rate(p)?.div_ceil(div))
            }
        }
    }
    pub(crate) fn dfs(&self, r: Root) -> Result<Option<u8>> {
        if !r.dfs {
            return Ok(None);
        }
        let cmd = read(&self.regs, SE_CMD_DFSR.at(r.cmd, 1))?;
        if cmd & 1 == 0 {
            return Ok(None);
        }
        let level = ((cmd >> 1) & 15) as u8;
        if level >= 8 {
            return Err(Error::Device(Fault::Dfs));
        }
        Ok(Some(level))
    }
    pub(crate) fn frequency(
        &self,
        r: Root,
        inputs: Inputs,
        level: Option<u8>,
    ) -> Result<Frequency> {
        let m = Window::new(&self.regs, r.cmd);
        let (cfg, num, den) = match level {
            Some(i) if i < 8 && r.dfs => {
                let at = usize::from(i);
                (
                    SE_PERF_DFSR.at(at, 4),
                    SE_PERF_M_DFSR.at(at, 4),
                    SE_PERF_N_DFSR.at(at, 4),
                )
            }
            Some(_) => return Err(Error::Invalid(Invalid::Config)),
            None => (CFG_RCGR, M_REG, N_REG),
        };
        let word = read(&m, cfg)?;
        let parent = self.source(inputs, r.parent(((word >> 8) & 7) as u8)?)?;
        let (numerator, diff) = if word & 0x3000 == 0 {
            (0, 0)
        } else {
            (read(&m, num)?, read(&m, den)?)
        };
        Frequency::decode(parent, r.mnd, word, numerator, diff)
    }
    pub(crate) fn rate(&self, mut id: u16, inputs: Inputs) -> Result<u32> {
        let mut div = 1u32;
        // Branch -> linear divider -> root. Post-dividers parent directly
        // to a PLL and are terminal here. Reject malformed chains.
        for _ in 0..4 {
            let desc = self.block.clock(id)?;
            if self.block.managed(id) {
                return Err(Error::Unsupported(crate::Unsupported::Managed(id)));
            }
            let hz = match desc.kind {
                Kind::Mux(s) => self.source(inputs, s.parent(self.chosen(s)?)?)?,
                Kind::Root(r) => self.frequency(r, inputs, self.dfs(r)?)?.hz,
                Kind::Pll(_) | Kind::Post(_) => self.source(inputs, Source::Local(id))?,
                Kind::Divider(d) => {
                    div *= self.divisor(d)?;
                    id = d.parent;
                    continue;
                }
                Kind::Branch(branch) => {
                    id = branch
                        .parent
                        .ok_or(Error::Unsupported(crate::Unsupported::Gate(id)))?;
                    continue;
                }
                Kind::Unused => return Err(Error::Invalid(Invalid::Clock(id))),
            };
            return Ok(hz.div_ceil(div));
        }
        Err(Error::Device(Fault::Parent))
    }
    /// The programmed mux selection, whether or not it has taken effect.
    pub(crate) fn programmed(&self, r: Root) -> Result<u8> {
        let m = Window::new(&self.regs, r.cmd);
        Ok(((read(&m, CFG_RCGR)? >> 8) & 7) as u8)
    }
    /// The live mux selection, or `None` while a change is still pending
    /// and either source may be in use.
    pub(crate) fn selected(&self, r: Root) -> Result<Option<u8>> {
        let m = Window::new(&self.regs, r.cmd);
        if read(&m, CMD_RCGR)? & UPDATE != 0 {
            return Ok(None);
        }
        Ok(Some(((read(&m, CFG_RCGR)? >> 8) & 7) as u8))
    }
    pub(crate) async fn root(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        r: Root,
        f: Frequency,
        high: u16,
        total: u16,
    ) -> Result<()> {
        let mut cfg = f.config()?;
        if r.safe && self.block.profile().canoe {
            // Every parked canoe root has HW_CLK_CTRL_MODE, and no other.
            cfg |= HW_CLK_CTRL;
        }
        let counters = r.counters(f, high, total)?;
        if self.dfs(r)?.is_some() {
            return Err(Error::Unsupported(crate::Unsupported::Dfs));
        }
        let m = Window::new(&self.regs, r.cmd);
        if r.safe {
            update(&m, CMD_RCGR, ROOT_EN, ROOT_EN)?;
            let cmd = wait::bit(
                h,
                Wait::Root,
                &m,
                CMD_RCGR,
                Field::bit(31),
                false,
                self.t.root,
            )
            .await?;
            // A cancelled call may have left its own change in flight.
            // Let it land before replacing the configuration under it.
            if cmd & UPDATE != 0 {
                wait::bit(
                    h,
                    Wait::Update,
                    &m,
                    CMD_RCGR,
                    Field::bit(0),
                    false,
                    self.t.root,
                )
                .await?;
            }
        }
        if let Some(v) = counters {
            let mask = wire::mask(r.mnd)?;
            for (reg, value) in [(M_REG, v.m), (N_REG, v.n), (D_REG, v.d)] {
                update(&m, reg, mask, value)?;
                check(&m, reg, mask, value)?;
            }
        }
        update(&m, CFG_RCGR, CFG_MASK, cfg)?;
        update(&m, CMD_RCGR, UPDATE, UPDATE)?;
        wait::bit(
            h,
            Wait::Update,
            &m,
            CMD_RCGR,
            Field::bit(0),
            false,
            self.t.root,
        )
        .await?;
        check(&m, CFG_RCGR, CFG_MASK, cfg)?;
        if r.safe {
            update(&m, CMD_RCGR, ROOT_EN, 0)?;
            check(&m, CMD_RCGR, ROOT_EN, 0)?;
        }
        Ok(())
    }
}
