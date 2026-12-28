//! clk-alpha-pll.c Fabia and Agera. An FSM vote and direct analog
//! control are mutually exclusive.
use super::{Hardware, check, read, update};
use crate::{
    Error, Fault, Invalid, Result, Wait,
    regs::{
        ACK_LATCH, ACTIVE, AGERA_ALPHA_VAL, AGERA_CONFIG_CTL, AGERA_CONFIG_CTL_U, AGERA_TEST_CTL,
        AGERA_TEST_CTL_U, AGERA_USER_CTL, APCS_PLL_ENA_VOTE, BYPASSNL, FSM_ENA, FSM_LEGACY, LOCK,
        OUTCTRL, PLL_CAL_L_VAL, PLL_CONFIG_CTL, PLL_CONFIG_CTL_U, PLL_FRAC, PLL_L_VAL, PLL_MODE,
        PLL_OPMODE, PLL_TEST_CTL, PLL_TEST_CTL_U, PLL_UPDATE, PLL_USER_CTL, PLL_USER_CTL_U,
        RESET_N, UPDATE_BYPASS,
    },
    tree::{Layout, Pll},
    wire::Multiplier,
};
use hw::{Diag, Field, Mmio, Sleep, Window, wait};
const BAD: Error = Error::Invalid(Invalid::Rate);
impl<M: Mmio> Hardware<M> {
    /// Output rate as programmed.
    pub(crate) fn pll_rate(&self, p: Pll) -> Result<u32> {
        let factor = self.factor(p)?;
        if let Layout::Pongo(_) = p.layout {
            return factor.l.checked_mul(Pll::SLEEP).ok_or(BAD);
        }
        factor.rate()
    }
    pub(crate) fn factor(&self, p: Pll) -> Result<Multiplier> {
        if p.layout.evo() {
            return self.evo_factor(p);
        }
        let m = Window::new(&self.regs, p.base);
        let l = read(&m, PLL_L_VAL)?;
        if l == 0 {
            return Err(Error::Device(Fault::Pll));
        }
        Ok(Multiplier {
            l,
            alpha: read(
                &m,
                if p.layout == Layout::Agera {
                    AGERA_ALPHA_VAL
                } else {
                    PLL_FRAC
                },
            )? as u16,
        })
    }
    pub(crate) fn pll_enabled(&self, p: Pll) -> Result<bool> {
        if p.layout.evo() {
            return self.evo_enabled(p);
        }
        let mode = read(&self.regs, PLL_MODE.at(p.base, 1))?;
        if mode & FSM_ENA == 0 {
            return Ok(mode & OUTCTRL != 0);
        }
        let bit = p.vote.ok_or(Error::Device(Fault::Pll))?;
        Ok(read(&self.regs, APCS_PLL_ENA_VOTE)? & (1 << bit) != 0)
    }
    pub(crate) fn init(&self, p: Pll) -> Result<()> {
        if p.layout.evo() {
            return self.evo_init(p);
        }
        let Some(cfg) = p.init else { return Ok(()) };
        let m = Window::new(&self.regs, p.base);
        let mode = read(&m, PLL_MODE)?;
        // Preserve boot splash and any live firmware-owned clock.
        if mode & (OUTCTRL | ACTIVE | LOCK) != 0 {
            return Ok(());
        }
        m.write(PLL_L_VAL, cfg.l);
        if p.layout == Layout::Agera {
            m.write(AGERA_ALPHA_VAL, u32::from(cfg.alpha));
            m.write(AGERA_CONFIG_CTL, cfg.config);
            m.write(AGERA_CONFIG_CTL_U, cfg.config_hi);
            update(&m, AGERA_USER_CTL, 0x309, cfg.user)?;
            m.write(AGERA_TEST_CTL, cfg.test);
            m.write(AGERA_TEST_CTL_U, cfg.test_hi);
        } else {
            m.write(PLL_CAL_L_VAL, cfg.cal);
            m.write(PLL_FRAC, u32::from(cfg.alpha));
            m.write(PLL_CONFIG_CTL, cfg.config);
            m.write(PLL_CONFIG_CTL_U, cfg.config_hi);
            m.write(PLL_USER_CTL, cfg.user);
            m.write(PLL_USER_CTL_U, cfg.user_hi);
            m.write(PLL_TEST_CTL, cfg.test);
            m.write(PLL_TEST_CTL_U, cfg.test_hi);
            let flags = UPDATE_BYPASS | RESET_N | if p.vote.is_some() { FSM_LEGACY } else { 0 };
            update(&m, PLL_MODE, flags, flags)?;
        }
        check(&m, PLL_L_VAL, u32::MAX, cfg.l)?;
        let frac = if p.layout == Layout::Agera {
            AGERA_ALPHA_VAL
        } else {
            PLL_FRAC
        };
        check(&m, frac, 0xffff, u32::from(cfg.alpha))
    }
    pub(crate) async fn pll(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: Pll,
        on: bool,
    ) -> Result<()> {
        if p.layout.evo() {
            return self.evo_pll(h, p, on).await;
        }
        let m = Window::new(&self.regs, p.base);
        let mode = read(&m, PLL_MODE)?;
        // Withdraw a load request left by a cancelled retune.
        if mode & PLL_UPDATE != 0 {
            update(&m, PLL_MODE, PLL_UPDATE, 0)?;
        }
        if mode & FSM_ENA != 0 {
            let bit = 1 << p.vote.ok_or(Error::Device(Fault::Pll))?;
            let value = if on { bit } else { 0 };
            update(&self.regs, APCS_PLL_ENA_VOTE, bit, value)?;
            check(&self.regs, APCS_PLL_ENA_VOTE, bit, value)?;
            if on {
                wait::bit(
                    h,
                    Wait::PllActive,
                    &m,
                    PLL_MODE,
                    Field::bit(30),
                    true,
                    self.t.pll,
                )
                .await?;
            }
            return Ok(());
        }
        if !on {
            update(&m, PLL_MODE, OUTCTRL, 0)?;
            if p.layout == Layout::Agera {
                update(&m, PLL_MODE, BYPASSNL | RESET_N, 0)?;
            } else {
                update(&m, PLL_USER_CTL, 7, 0)?;
                m.write(PLL_OPMODE, 0);
            }
            return check(&m, PLL_MODE, OUTCTRL, 0);
        }
        if mode & OUTCTRL == 0 {
            if p.layout == Layout::Agera {
                update(&m, PLL_MODE, BYPASSNL, BYPASSNL)?;
                check(&m, PLL_MODE, BYPASSNL, BYPASSNL)?;
                self.settling.arm(h.now(), self.t.bypass);
                self.settling.finish(h).await;
                update(&m, PLL_MODE, RESET_N, RESET_N)?;
            } else {
                if read(&m, PLL_CAL_L_VAL)? == 0 || read(&m, PLL_L_VAL)? == 0 {
                    return Err(Error::Device(Fault::Pll));
                }
                m.write(PLL_OPMODE, 0);
                update(&m, PLL_MODE, RESET_N, RESET_N)?;
                m.write(PLL_OPMODE, 1);
            }
        }
        wait::bit(
            h,
            Wait::PllLock,
            &m,
            PLL_MODE,
            Field::bit(31),
            true,
            self.t.pll,
        )
        .await?;
        if p.layout != Layout::Agera {
            update(&m, PLL_USER_CTL, 7, 7)?;
        }
        update(&m, PLL_MODE, OUTCTRL, OUTCTRL)?;
        check(&m, PLL_MODE, OUTCTRL, OUTCTRL)
    }
    pub(crate) async fn retune(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: Pll,
        hz: u32,
    ) -> Result<()> {
        if p.layout.evo() {
            return self.evo_retune(h, p, hz).await;
        }
        let m = Window::new(&self.regs, p.base);
        let mult = p.multiplier(hz)?;
        let mode = read(&m, PLL_MODE)?;
        if mode & PLL_UPDATE != 0 {
            update(&m, PLL_MODE, PLL_UPDATE, 0)?;
        }
        // A cancelled load may still be acknowledged. Changing the
        // multiplier before the release could satisfy the next latch
        // wait with the stale acknowledgement.
        if p.layout != Layout::Agera && mode & (PLL_UPDATE | ACK_LATCH) != 0 {
            wait::bit(
                h,
                Wait::Release,
                &m,
                PLL_MODE,
                Field::bit(29),
                false,
                self.t.pll,
            )
            .await?;
        }
        m.write(PLL_L_VAL, mult.l);
        let frac = if p.layout == Layout::Agera {
            AGERA_ALPHA_VAL
        } else {
            PLL_FRAC
        };
        m.write(frac, u32::from(mult.alpha));
        check(&m, PLL_L_VAL, u32::MAX, mult.l)?;
        check(&m, frac, 0xffff, u32::from(mult.alpha))?;
        if p.layout == Layout::Agera {
            if mode & (OUTCTRL | ACTIVE) != 0 {
                wait::bit(
                    h,
                    Wait::PllLock,
                    &m,
                    PLL_MODE,
                    Field::bit(31),
                    true,
                    self.t.pll,
                )
                .await?;
            }
        } else {
            update(&m, PLL_MODE, PLL_UPDATE, PLL_UPDATE)?;
            self.settling.arm(h.now(), self.t.latch);
            self.settling.finish(h).await;
            if mode & UPDATE_BYPASS != 0 {
                wait::bit(
                    h,
                    Wait::Latch,
                    &m,
                    PLL_MODE,
                    Field::bit(29),
                    true,
                    self.t.pll,
                )
                .await?;
                update(&m, PLL_MODE, PLL_UPDATE, 0)?;
            } else {
                wait::bit(
                    h,
                    Wait::Latch,
                    &m,
                    PLL_MODE,
                    Field::bit(22),
                    false,
                    self.t.pll,
                )
                .await?;
            }
            wait::bit(
                h,
                Wait::Release,
                &m,
                PLL_MODE,
                Field::bit(29),
                false,
                self.t.pll,
            )
            .await?;
            self.settling.arm(h.now(), self.t.settle);
            self.settling.finish(h).await;
        }
        Ok(())
    }
}
