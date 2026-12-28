//! Read-only takeover of one running video engine.
//! linux: dsi_display_cont_splash_config, dsi_ctrl_hw_cmn_cmd_engine_en.
use super::{CLOCKS, Core, ERR, ERR_MASK, FORCE, FRAMES, STATUS_BITS, VIDEO_DONE, video};
use crate::{
    Controller, Error, Fault, Invalid, Result, State, read,
    regs::{
        ACK_ERR_STATUS, CLK_CTRL, CLK_STATUS, CTRL, DEBUG_CTRL, DLN0_PHY_ERR, DMA_SCHEDULE_CTRL,
        ERR_INT_MASK0, FIFO_STATUS, HS_TIMER_CTRL, HW_VERSION, INT_CTRL, LANE_CTRL, LANE_SWAP_CTRL,
        MISR_VIDEO_CTRL, PHY_SW_RESET, SOFT_RESET, SPLIT_LINK, STATUS, TIMEOUT_STATUS,
        TIMING_DB_MODE, TPG_CTRL, TPG_DMA_FIFO_RESET, VERSION, VIDEO_COMPRESSION, VIDEO_MODE_CTRL,
        VIDEO_MODE_DATA_CTRL,
    },
    update, wire,
};
use dsi::Traffic;
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, lifecycle::enter};

const ENGINE_FIELDS: u32 = 0x0110_01f7;

/// Expected controller revision words from the hardware description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Revision {
    /// VERSION.
    pub version: u32,
    /// HW_VERSION.
    pub hardware: u32,
}

impl<M: Mmio, B: DmaBuffer, F: Barrier> Controller<M, B, F> {
    /// Sample both identification registers while the host has clocks.
    pub fn revision(&self) -> Result<Revision> {
        Ok(Revision {
            version: read(&self.regs, VERSION)?,
            hardware: read(&self.regs, HW_VERSION)?,
        })
    }

    // Video busy and DSI busy can stay set continuously. Require all
    // command engines idle and the command DMA FIFO empty (dsi.xml.h).
    fn live_video(&self) -> Result<(u32, u32)> {
        let m = &self.regs;
        let ctrl = read(m, CTRL)? & ENGINE_FIELDS;
        if ctrl & !4 != self.cfg.ctrl() | 3 {
            return Err(Error::Device(Fault::Engines(ctrl)));
        }
        let fifo = read(m, FIFO_STATUS)?;
        if read(m, STATUS)? & 0x8000_0007 != 0 || fifo & (1 << 12) == 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        if fifo & 0xcccc_0480 != 0 {
            return Err(Error::Device(Fault::Fifo(fifo)));
        }
        let irq = read(m, INT_CTRL)? & (STATUS_BITS | (STATUS_BITS << 1));
        if irq & !(VIDEO_DONE | ((ERR | FRAMES) << 1)) != 0 {
            return Err(Error::Device(Fault::Interrupts(irq)));
        }
        Ok((ctrl, irq & (STATUS_BITS << 1)))
    }

    /// Adopt a matching, running video host without writing any registers.
    /// Take exclusive ownership from firmware first. Hold clocks, rails
    /// and the old scanout mapping throughout. Supply a matching PHY and
    /// display source and serialize their takeover with this snapshot.
    ///
    /// Frame events and masks remain live. Drain old events before a mode
    /// change. The first command enables the command gate if necessary.
    /// On rejection this controller remains attached. Drain the display
    /// source before [Self::stop] and normal reset.
    pub fn adopt(&mut self, h: &(impl Barrier + Diag + ?Sized), revision: Revision) -> Result<()> {
        self.take_over(h, revision, true)
    }

    /// [Self::adopt] for boot firmware that is not set up like this driver.
    /// Leaves out what neither the picture nor commands depend on: host lane
    /// swap (the PHY routes lanes too), the source of high-speed requests,
    /// the high-speed timer, the video signature and the error mask.
    ///
    /// All of them stay as found, so errors that firmware masks go unseen.
    pub fn inherit(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        revision: Revision,
    ) -> Result<()> {
        self.take_over(h, revision, false)
    }

    fn take_over(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        revision: Revision,
        strict: bool,
    ) -> Result<()> {
        if self.state != State::Attached || self.cfg.link.traffic == Traffic::Command {
            return Err(Error::Invalid(Invalid::State));
        }
        h.fence(Fence::Full);
        let m = &self.regs;
        if self.revision()? != revision {
            return Err(Error::Invalid(Invalid::Link));
        }
        let live = self.live_video()?;
        let c = self.cfg;
        let setup = dsi::handoff::Setup::Verify(m);
        for (r, value, mask) in c.host() {
            if (!strict || c.core == Core::V2_10) && r.offset == LANE_SWAP_CTRL.offset {
                continue;
            }
            if r.offset == DMA_SCHEDULE_CTRL.offset {
                // An idle engine can retain the line used by its last command.
                let line = read(m, r)? & mask;
                if line != 0 {
                    let mode = c.link.mode;
                    let front = mode.vsync_start - mode.vdisplay;
                    let offset = (line as u16).saturating_sub(mode.vtotal - front);
                    if line != wire::schedule(mode.vtotal, front, offset)? {
                        return Err(Error::Device(Fault::Handoff(r.offset as u32)));
                    }
                }
            } else {
                setup.set(r, mask, value)?;
            }
        }
        // linux: dsi_ctrl_hw_cmn.c and dsi_ctrl_hw_2_2.c. Compare
        // only documented controls. In particular a single link must
        // not inherit SPLIT_LINK.EN, AVR or widebus from a prior owner.
        for (r, mask, value) in [
            (CTRL, ENGINE_FIELDS, live.0),
            (CLK_CTRL, FORCE, CLOCKS),
            (
                LANE_CTRL,
                if strict { 0x1100_0000 } else { 1 << 28 },
                u32::from(c.link.continuous) << 28,
            ),
            (VIDEO_MODE_CTRL, 0xb311_9373, self.frame.video),
            (VIDEO_MODE_DATA_CTRL, 0x7111, 0),
            (TIMING_DB_MODE, 1, 0),
            (SPLIT_LINK, 1, 0),
            (
                ERR_INT_MASK0,
                if strict { 0x7fff_3bff } else { 0 },
                ERR_MASK,
            ),
            (TPG_CTRL, 0x33_3337, 0),
            (TPG_DMA_FIFO_RESET, 1, 0),
            (SOFT_RESET, 1, 0),
            (PHY_SW_RESET, 0x100_0001, 0),
        ] {
            setup.set(r, mask, value)?;
        }
        for (r, value) in video(self.frame) {
            // Only static control fields in the live signature register.
            let mask =
                if !strict && [MISR_VIDEO_CTRL.offset, HS_TIMER_CTRL.offset].contains(&r.offset) {
                    0
                } else if r.offset == MISR_VIDEO_CTRL.offset {
                    0x10100
                } else if r.offset == VIDEO_COMPRESSION.offset {
                    0xffff_fff1
                } else {
                    u32::MAX
                };
            setup.set(r, mask, value)?;
        }
        setup.set(DEBUG_CTRL, 1 << 28, u32::from(c.isolation) << 28)?;
        for (r, mask) in [
            (ACK_ERR_STATUS, 0x193_ffff),
            (TIMEOUT_STATUS, 0x111),
            (DLN0_PHY_ERR, 0x11111),
            (CLK_STATUS, 1 << 16),
        ] {
            setup.set(r, mask, 0)?;
        }
        h.fence(Fence::Full);
        if self.live_video()? != live || self.revision()? != revision {
            return Err(Error::Invalid(Invalid::Busy));
        }
        self.enabled = live.1;
        self.commands_off = live.0 & 4 == 0;
        enter(h, &mut self.state, State::Streaming);
        Ok(())
    }

    pub(crate) fn request_commands(&mut self) -> Result<()> {
        if self.commands_off {
            update(&self.regs, CTRL, 4, 4)?;
            self.engines(7)?;
            self.commands_off = false;
        }
        Ok(())
    }
}
