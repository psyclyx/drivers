//! The reset, isolation and memory reset steps around the graphics core.
//! linux: gdsc-regulator.c gdsc_enable() and gdsc_disable() with sw_reset,
//! domain_addr and reset_aon.
use crate::{
    Controller, Error, Graphics, Result,
    layout::open,
    regs::{BCR_BLK_ARES, GDSCR, GMEM_CLAMP_IO, GMEM_RESET, WORD},
};
use hw::{Mmio, Reg, Sleep};

impl<M: Mmio> Controller<M> {
    pub(crate) fn word(&self, reg: Reg<u32>) -> Result<u32> {
        match self.mmio.read(reg) {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    /// Change some bits and flush. What reads back is not judged: Linux
    /// does not look, and a part may leave a bit out.
    fn adjust(&self, offset: usize, clear: u32, set: u32) -> Result<()> {
        let reg = WORD.at(offset, 1);
        let old = self.word(reg)?;
        let new = old & !clear | set;
        if new != old {
            self.mmio.write(reg, new);
            self.word(reg)?;
        }
        Ok(())
    }
    pub(crate) fn opened(&self, g: Graphics) -> Result<bool> {
        let [a, b, c] = g.resets().map(|o| self.word(WORD.at(o, 1)));
        Ok(open(
            self.word(GDSCR.at(self.cfg.layout.gdscr, 1))?,
            [a?, b?, c?],
            self.word(WORD.at(g.domain, 1))?,
        ))
    }
    /// Reset the collapsed core and connect it, ready to switch on. The
    /// resets cross to the sleep clock, hence the long pulse.
    pub(crate) async fn prepare(&mut self, h: &(impl Sleep + ?Sized), g: Graphics) -> Result<()> {
        for o in g.resets() {
            self.adjust(o, 0, BCR_BLK_ARES)?;
        }
        self.settling.arm(h.now(), self.cfg.timeouts.block_reset);
        self.settling.finish(h).await;
        for o in g.resets() {
            self.adjust(o, BCR_BLK_ARES, 0)?;
        }
        self.adjust(g.domain, 0, GMEM_RESET)?;
        self.settling.arm(h.now(), self.cfg.timeouts.memory_reset);
        self.settling.finish(h).await;
        self.adjust(g.domain, GMEM_RESET, 0)?;
        self.adjust(g.domain, GMEM_CLAMP_IO, 0)
    }
    /// First step of a collapse.
    pub(crate) fn hold_acd(&self, g: Graphics) -> Result<()> {
        self.adjust(g.acd_misc_reset, 0, BCR_BLK_ARES)
    }
    /// Last step of a collapse. Also clears what an interrupted enable
    /// left, so that every collapse ends in the same state.
    pub(crate) fn isolate(&self, g: Graphics) -> Result<()> {
        self.adjust(g.domain, GMEM_RESET, GMEM_CLAMP_IO)?;
        self.adjust(g.sw_reset, BCR_BLK_ARES, 0)?;
        self.adjust(g.acd_reset, BCR_BLK_ARES, 0)
    }
}
