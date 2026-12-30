//! clk-alpha-pll.c Taycan, Rivian and Pongo EKO_T, the PLL types of canoe.
use super::{Hardware, check, read, update};
use crate::{
    Error, Fault, Result, Wait,
    regs::{
        EVO_ACK_LATCH, EVO_L_MASK, EVO_L_VAL, EVO_LATCH, EVO_MODE, EVO_OPMODE, EVO_PCAL_NOT_DONE,
        OUTCTRL, PLL_OUT_MASK, PONGO_CLOCK_SELECT, PONGO_L_MASK, PONGO_OUT_MASK, PONGO_XO_PRESENT,
        RESET_N, RIVIAN_CONFIG_CTL, RIVIAN_TEST_CTL, RIVIAN_USER_CTL, RIVIAN_USER_CTL_U,
        RIVIAN_VOTE_RUN, TAYCAN_ALPHA_VAL, TAYCAN_CONFIG_CTL, TAYCAN_TEST_CTL, TAYCAN_USER_CTL,
        TAYCAN_USER_CTL_U, TAYCAN_VOTE_RUN, WORD_REG,
    },
    tree::{Inputs, Layout, Pll, Trim},
    wire::Multiplier,
};
use hw::{Diag, Field, Mmio, Reg, Sleep, Window, wait};
/// Process calibration factor in the top byte of L.
/// linux: TRION_PLL_CAL_VAL, LUCID_OLE_PLL_PROCESS_CAL_L_VAL_SHIFT.
const PROCESS_CAL: u32 = 0x44 << 24;
const RUN: u32 = 1;
const STANDBY: u32 = 0;
const fn user(p: Pll) -> Reg<u32> {
    match p.layout {
        Layout::Taycan(_) => TAYCAN_USER_CTL,
        _ => RIVIAN_USER_CTL,
    }
}
const fn l_mask(p: Pll) -> u32 {
    match p.layout {
        Layout::Pongo(_) => PONGO_L_MASK,
        _ => EVO_L_MASK,
    }
}
/// Is the output on without a shared vote?
/// linux: trion_pll_is_enabled().
fn running(m: &impl Mmio) -> Result<bool> {
    Ok(read(m, EVO_OPMODE)? & RUN != 0 && read(m, EVO_MODE)? & OUTCTRL != 0)
}
impl<M: Mmio> Hardware<M> {
    pub(super) fn evo_factor(&self, p: Pll) -> Result<Multiplier> {
        let m = Window::new(&self.regs, p.base);
        let l = read(&m, EVO_L_VAL)? & l_mask(p);
        if l == 0 {
            return Err(Error::Device(Fault::Pll));
        }
        let alpha = match p.layout {
            Layout::Taycan(_) => read(&m, TAYCAN_ALPHA_VAL)? as u16,
            _ => 0,
        };
        Ok(Multiplier { l, alpha })
    }
    pub(super) fn evo_post(&self, p: Pll, shift: u8, width: u8) -> Result<u32> {
        let word = read(&Window::new(&self.regs, p.base), user(p))?;
        Ok((word >> shift) & ((1 << width) - 1))
    }
    /// The shared vote bit, if the PLL is in vote mode.
    fn evo_vote(&self, p: Pll) -> Result<Option<u32>> {
        let mode = match p.layout {
            Layout::Taycan(_) => TAYCAN_VOTE_RUN,
            Layout::Rivian(_) => RIVIAN_VOTE_RUN,
            _ => return Ok(None),
        };
        if read(&Window::new(&self.regs, p.base), user(p))? & mode == 0 {
            return Ok(None);
        }
        p.vote
            .map(|bit| Some(1 << bit))
            .ok_or(Error::Device(Fault::Pll))
    }
    pub(super) fn evo_enabled(&self, p: Pll) -> Result<bool> {
        if let Some(bit) = self.evo_vote(p)? {
            let votes = WORD_REG.at(self.block.pll_votes(), 1);
            return Ok(read(&self.regs, votes)? & bit != 0);
        }
        running(&Window::new(&self.regs, p.base))
    }
    /// Load the trim unless the firmware already runs or configured the
    /// PLL. Pongo also calibrates, see [`Self::calibrate`].
    pub(super) fn evo_init(&self, p: Pll) -> Result<()> {
        let m = Window::new(&self.regs, p.base);
        let mode = EVO_MODE;
        match p.layout {
            // linux: clk_lucid_evo_pll_configure().
            Layout::Taycan(Some(t)) => {
                update(&m, TAYCAN_USER_CTL, PLL_OUT_MASK, PLL_OUT_MASK)?;
                if running(&m)? {
                    return Ok(());
                }
                if t.off {
                    update(&m, mode, RESET_N, 0)?;
                }
                if read(&m, EVO_L_VAL)? & EVO_L_MASK != 0 {
                    return Ok(());
                }
                let l = t.l | t.cal << 16 | PROCESS_CAL;
                m.write(EVO_L_VAL, l);
                m.write(TAYCAN_ALPHA_VAL, t.alpha);
                for (i, &word) in t.config[..3].iter().enumerate() {
                    m.write(TAYCAN_CONFIG_CTL.at(i, 4), word);
                }
                m.write(TAYCAN_USER_CTL, t.user[0] | PLL_OUT_MASK);
                m.write(TAYCAN_USER_CTL_U, t.user[1]);
                for (i, &word) in t.test[..2].iter().enumerate() {
                    m.write(TAYCAN_TEST_CTL.at(i, 4), word);
                }
                update(&m, mode, OUTCTRL, 0)?;
                // SM8850 does not keep PROCESS_CAL, the top byte.
                check(&m, EVO_L_VAL, u32::MAX >> 8, l)?;
                check(&m, TAYCAN_ALPHA_VAL, 0xffff, t.alpha)
            }
            // linux: clk_rivian_evo_pll_configure(). A running PLL keeps
            // the trim it has: the vendor rewrites it even then.
            Layout::Rivian(t) => {
                if running(&m)? {
                    return Ok(());
                }
                for (i, &word) in t.config.iter().enumerate() {
                    m.write(RIVIAN_CONFIG_CTL.at(i, 4), word);
                }
                for (i, &word) in t.test[..2].iter().enumerate() {
                    m.write(RIVIAN_TEST_CTL.at(i, 4), word);
                }
                m.write(EVO_L_VAL, t.l);
                m.write(RIVIAN_USER_CTL, t.user[0]);
                m.write(RIVIAN_USER_CTL_U, t.user[1]);
                m.write(EVO_OPMODE, STANDBY);
                let start = RESET_N | crate::regs::BYPASSNL;
                update(&m, mode, start | OUTCTRL, start)?;
                check(&m, EVO_L_VAL, EVO_L_MASK, t.l)
            }
            _ => Ok(()),
        }
    }
    /// One run against the crystal before a Pongo PLL is first used.
    /// linux: clk_pongo_elu_pll_configure(), which goes on without a lock.
    pub(crate) async fn calibrate(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        p: Pll,
        t: &Trim,
    ) -> Result<()> {
        let m = Window::new(&self.regs, p.base);
        update(&m, RIVIAN_USER_CTL, PONGO_OUT_MASK, PONGO_OUT_MASK)?;
        // The source select is the last step, so a calibration that was
        // dropped halfway is run again although L is already loaded.
        let done = read(&m, EVO_MODE)? & PONGO_CLOCK_SELECT != 0;
        if running(&m)? || done && read(&m, EVO_L_VAL)? & PONGO_L_MASK != 0 {
            return Ok(());
        }
        m.write(EVO_L_VAL, t.l);
        for (i, &word) in t.config.iter().enumerate() {
            m.write(RIVIAN_CONFIG_CTL.at(i, 4), word);
        }
        m.write(RIVIAN_USER_CTL, t.user[0] | PONGO_OUT_MASK);
        m.write(RIVIAN_USER_CTL_U, t.user[1]);
        for (i, &word) in t.test.iter().enumerate() {
            m.write(RIVIAN_TEST_CTL.at(i, 4), word);
        }
        update(&m, EVO_MODE, OUTCTRL, 0)?;
        m.write(EVO_OPMODE, RUN);
        update(&m, EVO_MODE, RESET_N, RESET_N)?;
        update(&m, EVO_MODE, PONGO_XO_PRESENT, PONGO_XO_PRESENT)?;
        let lock = self.locked(h, &m).await;
        if !matches!(lock, Err(Error::Timeout { .. })) {
            lock?;
        }
        m.write(EVO_OPMODE, STANDBY);
        update(&m, EVO_MODE, PONGO_CLOCK_SELECT, PONGO_CLOCK_SELECT)?;
        check(&m, EVO_L_VAL, PONGO_L_MASK, t.l)
    }
    async fn locked(&self, h: &(impl Sleep + Diag + ?Sized), m: &impl Mmio) -> Result<()> {
        let lock = Field::bit(31);
        wait::bit(h, Wait::PllLock, m, EVO_MODE, lock, true, self.t.pll).await?;
        Ok(())
    }
    /// The rate the supply must allow while the PLL starts, beside the one
    /// it will run at: calibration uses its own multiplier.
    /// linux: _alpha_pll_lucid_evo_prepare().
    pub(crate) fn calibration(&self, p: Pll) -> Result<Option<u32>> {
        let Layout::Taycan(trim) = p.layout else {
            return Ok(None);
        };
        let m = Window::new(&self.regs, p.base);
        let boost = trim.is_some_and(|t| t.boost);
        if read(&m, EVO_MODE)? & EVO_PCAL_NOT_DONE == 0 && !boost {
            return Ok(None);
        }
        let l = (read(&m, EVO_L_VAL)? >> 16) & 0xff;
        Ok(Some(l * Inputs::XO))
    }
    pub(super) async fn evo_pll(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: Pll,
        on: bool,
    ) -> Result<()> {
        let m = Window::new(&self.regs, p.base);
        // Withdraw a load request left by a cancelled retune.
        if matches!(p.layout, Layout::Taycan(_)) && read(&m, EVO_MODE)? & EVO_LATCH != 0 {
            update(&m, EVO_MODE, EVO_LATCH, 0)?;
        }
        if let Some(bit) = self.evo_vote(p)? {
            let votes = WORD_REG.at(self.block.pll_votes(), 1);
            let value = if on { bit } else { 0 };
            update(&self.regs, votes, bit, value)?;
            check(&self.regs, votes, bit, value)?;
            return if on { self.locked(h, &m).await } else { Ok(()) };
        }
        let outputs = matches!(p.layout, Layout::Rivian(_));
        if !on {
            update(&m, EVO_MODE, OUTCTRL, 0)?;
            if outputs {
                update(&m, RIVIAN_USER_CTL, PLL_OUT_MASK, 0)?;
            }
            m.write(EVO_OPMODE, STANDBY);
            if let Layout::Taycan(Some(Trim { off: true, .. })) = p.layout {
                update(&m, EVO_MODE, RESET_N, 0)?;
            }
            return check(&m, EVO_MODE, OUTCTRL, 0);
        }
        if !running(&m)? {
            if read(&m, EVO_L_VAL)? & l_mask(p) == 0 {
                return Err(Error::Device(Fault::Pll));
            }
            update(&m, EVO_MODE, RESET_N, RESET_N)?;
            m.write(EVO_OPMODE, RUN);
        }
        self.locked(h, &m).await?;
        if outputs {
            update(&m, RIVIAN_USER_CTL, PLL_OUT_MASK, PLL_OUT_MASK)?;
        }
        update(&m, EVO_MODE, OUTCTRL, OUTCTRL)?;
        check(&m, EVO_MODE, OUTCTRL, OUTCTRL)
    }
    /// Load a Taycan multiplier. In reset the PLL takes it on its way out.
    /// linux: __alpha_pll_lucid_5lpe_set_rate().
    pub(super) async fn evo_retune(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: Pll,
        hz: u32,
    ) -> Result<()> {
        let m = Window::new(&self.regs, p.base);
        let mult = p.multiplier(hz)?;
        update(&m, EVO_MODE, EVO_LATCH, 0)?;
        update(&m, EVO_L_VAL, EVO_L_MASK, mult.l)?;
        m.write(TAYCAN_ALPHA_VAL, u32::from(mult.alpha));
        check(&m, EVO_L_VAL, EVO_L_MASK, mult.l)?;
        check(&m, TAYCAN_ALPHA_VAL, 0xffff, u32::from(mult.alpha))?;
        if read(&m, EVO_MODE)? & RESET_N != 0 {
            update(&m, EVO_MODE, EVO_LATCH, EVO_LATCH)?;
            self.settling.arm(h.now(), self.t.latch);
            self.settling.finish(h).await;
            let ack = Field::bit(EVO_ACK_LATCH.trailing_zeros());
            wait::bit(h, Wait::Latch, &m, EVO_MODE, ack, true, self.t.pll).await?;
            update(&m, EVO_MODE, EVO_LATCH, 0)?;
        }
        if self.evo_enabled(p)? {
            self.locked(h, &m).await?;
        }
        self.settling.arm(h.now(), self.t.settle);
        self.settling.finish(h).await;
        Ok(())
    }
}
