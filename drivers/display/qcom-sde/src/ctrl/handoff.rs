//! Ordinary video scanout already latched by the previous owner.
//! linux: sde_kms_cont_splash_config, sde_hw_sspp_get_source_addr,
//! sde_hw_ctl.c and sde_hw_intf.c.
use super::{Controller, DONE, MAIN, State, TEAR, UNDERRUN};
use crate::{
    Error, Fault, Frame, Invalid, Result, Unsupported,
    color::Histogram,
    read,
    regs::{
        CTL_FLUSH, CTL_START, CTL_SW_RESET, IGC_OPMODE, INTF_MISR_CTRL, INTF_STATUS,
        INTF_TIMING_ENGINE_EN, INTR_EN, INTR_STATUS, LM_MISR_CTRL, PA_DITH, PA_LUTV_CTRL,
        PA_OPMODE, PCC_OP_MODE, PGC_OP_MODE, SSPP_SRC_ADDR_SW_STATUS, TEAR_INTR_EN,
        TEAR_INTR_STATUS, VBIF_XIN_HALT_CTRL1,
    },
    security::{Content, DENIED},
};
use dsi::handoff::Setup;
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, dma::memory::Memory, lifecycle::enter};

impl<M: Mmio, V: Mmio, D: DmaBuffer> Controller<M, V, D> {
    // CTL_START and CTL_FLUSH report the outstanding trigger and latch.
    // A pending video VSYNC is harmless. Do not acknowledge any event.
    fn live_video(&self) -> Result<(u32, u32)> {
        let revision = self.revision()?;
        let m = &self.m;
        if read(m, CTL_SW_RESET)? & 1 != 0
            || read(m, CTL_FLUSH)? != 0
            || read(m, CTL_START)? & 1 != 0
            || read(m, INTF_STATUS)? & 1 == 0
            || read(m, INTF_TIMING_ENGINE_EN)? & 1 == 0
            || read(&self.vbif, VBIF_XIN_HALT_CTRL1)? & 0x30000 != 0
        {
            return Err(Error::Invalid(Invalid::Busy));
        }
        for i in 0..2 {
            if read(m, SSPP_SRC_ADDR_SW_STATUS.at(i, 0x20000))? & 15 != 0 {
                return Err(DENIED);
            }
        }
        let irq = read(m, INTR_STATUS)?;
        if irq & UNDERRUN != 0 {
            return Err(Error::Device(Fault::Underrun));
        }
        let mask = read(m, INTR_EN)? & MAIN;
        if (mask | irq) & DONE != 0
            || (read(m, TEAR_INTR_EN)? | read(m, TEAR_INTR_STATUS)?) & TEAR != 0
            || !Histogram::idle(m)?
        {
            return Err(Error::Invalid(Invalid::Busy));
        }
        self.bus_errors(false)?;
        Ok((revision, mask))
    }

    /// Take over matching ordinary video from [State::Attached] or
    /// [State::Handoff]. This operation performs no writes.
    ///
    /// The caller must own the complete path exclusively. Firmware must
    /// have finished its last frame and left no unposted shadow updates.
    /// Keep clocks, supplies, bandwidth and address translations active.
    /// Each component in `frame` needs exactly one ordinary lease in
    /// `storage`. Keep those leases until the first replacement completes
    /// or an orderly [Self::stop] drains fetches, including on rejection.
    ///
    /// Only a bypassed DSPP with no active capture or corner mask is
    /// accepted. Retain IRQ masks for polling or call [Self::arm_interrupts].
    /// Deliver pending events before publishing a new frame. On mismatch
    /// keep the current state and use [Self::stop] before reconfiguration.
    pub fn adopt(
        &mut self,
        h: &(impl Barrier + Diag),
        frame: &Frame<'_>,
        storage: &[impl Memory],
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Handoff) {
            return Err(Error::Invalid(Invalid::State));
        }
        if self.cfg.tear.is_some() {
            return Err(Error::Unsupported(Unsupported::Mode));
        }
        if !self.attached() {
            return Err(DENIED);
        }
        frame.validate(self.timing.bounds)?;
        Content::ordinary(frame, storage)?;
        h.fence(Fence::Full);
        let live = self.live_video()?;
        let m = Setup::Verify(&self.m);
        Self::bus(&Setup::Verify(&self.vbif))?;
        self.display(h, &m)?;
        // Coefficient memories can be indirect or write-only. Require
        // bypass and avoid accessing table ports, swap bits and SRAM.
        for (r, mask) in [
            (IGC_OPMODE, 1),
            (PCC_OP_MODE, 1),
            (PGC_OP_MODE, 1),
            (PA_OPMODE, u32::MAX),
            (PA_DITH, 1),
            (PA_LUTV_CTRL, 1),
            (LM_MISR_CTRL, 1 << 8),
            (INTF_MISR_CTRL, 1 << 8),
        ] {
            m.set(r, mask, 0)?;
        }
        frame.program(
            &m,
            self.timing.bounds,
            self.cfg.bank,
            self.timing.refresh > 60,
        )?;
        h.fence(Fence::Full);
        if self.live_video()? != live {
            return Err(Error::Invalid(Invalid::Busy));
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }

    /// Arm completion and underrun after a read-only takeover, without
    /// acknowledging any pending status. A failed write requires a stop.
    pub fn arm_interrupts(&mut self, h: &impl Diag) -> Result<()> {
        if self.state != State::Running || self.pending() {
            return Err(Error::Invalid(Invalid::State));
        }
        let result = self.interrupts(true);
        self.fail(h, result)
    }
}
