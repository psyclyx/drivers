//! Register operations and bounded hardware transitions.
use crate::{
    Block, Error, Fault, Invalid, Result, Wait,
    ctrl::Retention,
    regs::{
        BCR, CBCR, CLK_OFF, DIV, GPUCC_PROBE, NOC_FSM_ON, NOC_FSM_STATUS, RETAIN_MEM,
        RETAIN_PERIPH, WORD_REG,
    },
    tree::{Branch, Divider, Halt, Memory, Poke, Selector},
};
use core::time::Duration;
use hw::{Bound, Diag, Field, Mmio, Reg, Sleep, time::us, wait};
mod evo;
mod pll;
mod root;
/// Bounded clock waits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Lock, active and latch acknowledgement.
    pub pll: Bound,
    /// Root enable and update.
    pub root: Bound,
    /// Branch CLK_OFF.
    pub branch: Bound,
    /// Voted disable or unobservable gate.
    pub gate: Duration,
    /// Agera bypass to reset.
    pub bypass: Duration,
    /// Two or more reference cycles.
    pub latch: Duration,
    /// Stabilization after PLL retune.
    pub settle: Duration,
    /// Minimum reset pulse.
    pub reset: Duration,
    /// Branch retention control to effect.
    pub retain: Duration,
}

impl Timeouts {
    /// clk-alpha-pll.c, clk-branch.c, clk-rcg2.c and reset.c.
    pub const LINUX: Self = Self {
        pll: Bound::new(us(100), us(1)),
        root: Bound::new(us(500), us(1)),
        branch: Bound::new(us(200), us(1)),
        gate: us(10),
        bypass: us(5),
        latch: us(1),
        settle: us(10),
        reset: us(1),
        retain: us(1),
    };
    /// The same files in the SM8850 kernel, which gives its PLLs longer to
    /// lock and to settle after a retune.
    pub const CANOE: Self = Self {
        pll: Bound::new(us(1500), us(1)),
        settle: us(100),
        ..Self::LINUX
    };
}
pub(crate) struct Hardware<M> {
    pub regs: M,
    pub block: Block,
    pub t: Timeouts,
    pub settling: wait::Delay,
}
#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    Error::live(m.read(r))
}
#[inline]
pub(crate) fn update(m: &impl Mmio, r: Reg<u32>, mask: u32, bits: u32) -> Result<()> {
    let old = read(m, r)?;
    m.write(r, (old & !mask) | (bits & mask));
    Ok(())
}
/// Read back a control field, flushing posted writes.
pub(crate) fn check(m: &impl Mmio, r: Reg<u32>, mask: u32, want: u32) -> Result<()> {
    let word = read(m, r)?;
    if (word ^ want) & mask == 0 {
        Ok(())
    } else {
        Err(Error::Device(Fault::Readback(word)))
    }
}
impl<M: Mmio> Hardware<M> {
    pub(crate) fn branch_enabled(&self, gate: Branch) -> Result<bool> {
        Ok(read(&self.regs, CBCR.at(gate.offset, 1))? & (1 << gate.bit) != 0)
    }
    /// Power a branch's memory up or let it down, and see it happen.
    /// linux: clk_branch2_mem_enable(), clk_branch2_mem_disable().
    async fn memory(&self, h: &(impl Sleep + Diag + ?Sized), mem: Memory, on: bool) -> Result<()> {
        let request = if on { 0 } else { mem.mask };
        update(&self.regs, WORD_REG.at(mem.offset, 1), mem.mask, request)?;
        let ack = WORD_REG.at(mem.ack, 1);
        self.watch(h, Wait::Memory, ack, |v| (v & mem.ack_mask != 0) == on)
            .await
    }
    /// Wait for a condition no single field expresses.
    async fn watch(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        label: Wait,
        reg: Reg<u32>,
        met: impl Fn(u32) -> bool,
    ) -> Result<()> {
        wait::until(h, label, self.t.branch, || match read(&self.regs, reg) {
            Ok(v) if !met(v) => None,
            other => Some(other.map(|_| ())),
        })
        .await?
    }
    pub(crate) async fn branch(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        id: u16,
        gate: Branch,
        on: bool,
    ) -> Result<()> {
        if let Some(mem) = self.block.memory(id) {
            self.memory(h, mem, on).await?;
        }
        let mask = 1 << gate.bit;
        let bit = if on { mask } else { 0 };
        let reg = CBCR.at(gate.offset, 1);
        let m = &self.regs;
        update(m, reg, mask, bit)?;
        if gate.check == Halt::Delay {
            // Linux never looks at these again, and some, such as Canoe's
            // `cam_cc_core_ahb_clk`, do not show what was written.
            read(m, reg)?;
        } else {
            check(m, reg, mask, bit)?;
        }
        let status = CBCR.at(gate.halt, 1);
        if gate.check == Halt::Skip || gate.hwcg && read(m, status)? & 2 != 0 {
            return Ok(());
        }
        if gate.check == Halt::Delay || !on && gate.check == Halt::Voted {
            self.settling.arm(h.now(), self.t.gate);
            self.settling.finish(h).await;
        } else if on && self.block.profile().canoe {
            // linux: clk_branch2_check_halt(). A branch behind a NoC
            // handshake may keep CLK_OFF set while the network is idle.
            self.watch(h, Wait::BranchOn, status, |v| {
                v & CLK_OFF == 0 || hw::Bits::get(v, NOC_FSM_STATUS) == NOC_FSM_ON
            })
            .await?;
        } else {
            let label = if on { Wait::BranchOn } else { Wait::BranchOff };
            wait::bit(h, label, m, status, Field::bit(31), !on, self.t.branch).await?;
        }
        Ok(())
    }
    /// Clear the graphics controller's probe word. Only the flush matters:
    /// Linux never reads it, so its implemented bits are unknown.
    /// linux: gpu_cc_holi_probe().
    pub(crate) fn probe_word(&self) -> Result<()> {
        self.regs.write(GPUCC_PROBE, 0);
        read(&self.regs, GPUCC_PROBE).map(|_| ())
    }
    /// Make one write of the vendor probe.
    pub(crate) fn poke(&self, p: Poke) -> Result<()> {
        let reg = WORD_REG.at(p.offset, 1);
        if p.mask == u32::MAX {
            self.regs.write(reg, p.value);
            return Ok(());
        }
        update(&self.regs, reg, p.mask, p.value)
    }
    pub(crate) fn chosen(&self, s: Selector) -> Result<u8> {
        Ok((read(&self.regs, WORD_REG.at(s.offset, 1))? & Selector::MASK) as u8)
    }
    pub(crate) fn choose(&self, s: Selector, sel: u8) -> Result<()> {
        let reg = WORD_REG.at(s.offset, 1);
        update(&self.regs, reg, Selector::MASK, u32::from(sel))?;
        check(&self.regs, reg, Selector::MASK, u32::from(sel))
    }
    pub(crate) fn retained(&self, gate: Branch) -> Result<Retention> {
        let word = read(&self.regs, CBCR.at(gate.halt, 1))?;
        Ok(Retention {
            periph: word & RETAIN_PERIPH != 0,
            mem: word & RETAIN_MEM != 0,
        })
    }
    /// Periphery first, then the array, a settle time after each.
    /// linux: clk_branch2_set_flags().
    pub(crate) async fn retain(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        gate: Branch,
        want: Retention,
    ) -> Result<()> {
        let reg = CBCR.at(gate.halt, 1);
        for (bit, on) in [(RETAIN_PERIPH, want.periph), (RETAIN_MEM, want.mem)] {
            self.settling.finish(h).await;
            update(&self.regs, reg, bit, if on { bit } else { 0 })?;
            // A flush. Not every branch implements both bits.
            read(&self.regs, reg)?;
            self.settling.arm(h.now(), self.t.retain);
        }
        self.settling.finish(h).await;
        Ok(())
    }
    pub(crate) fn divisor(&self, d: Divider) -> Result<u32> {
        Ok(1 + (read(&self.regs, DIV.at(d.offset, 1))? & ((1 << d.width) - 1)))
    }
    pub(crate) fn divide(&self, d: Divider, div: u32) -> Result<()> {
        if d.read_only || div == 0 || div > (1 << d.width) {
            return Err(Error::Invalid(Invalid::Rate));
        }
        let mask = (1 << d.width) - 1;
        let reg = DIV.at(d.offset, 1);
        update(&self.regs, reg, mask, div - 1)?;
        check(&self.regs, reg, mask, div - 1)
    }
    pub(crate) fn request_reset(&self, id: u16, assert: bool) -> Result<()> {
        let offset = *self
            .block
            .resets()
            .get(usize::from(id))
            .ok_or(Error::Invalid(Invalid::Reset(id)))?;
        let bit = 1 << self.block.reset_bit(id);
        update(
            &self.regs,
            BCR.at(offset, 1),
            bit,
            if assert { bit } else { 0 },
        )
    }
    /// Flush a reset write. The graphics controller's only reset is an
    /// interrupt clear that need not hold what is written, and
    /// qcom_reset_set_assert() does not look.
    pub(crate) fn confirm_reset(&self, id: u16, asserted: bool) -> Result<()> {
        let list = self.block.resets();
        let offset = *list
            .get(usize::from(id))
            .ok_or(Error::Invalid(Invalid::Reset(id)))?;
        let reg = BCR.at(offset, 1);
        if self.block == Block::Gpucc {
            read(&self.regs, reg).map(|_| ())
        } else {
            let bit = 1 << self.block.reset_bit(id);
            check(&self.regs, reg, bit, if asserted { bit } else { 0 })
        }
    }
    pub(crate) fn reset(&self, id: u16, asserted: bool) -> Result<()> {
        self.request_reset(id, asserted)?;
        self.confirm_reset(id, asserted)
    }
}
