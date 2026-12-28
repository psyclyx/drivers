//! What the monitor and writeback paths have in common: a control path, a
//! pair of mixers with one or both in use, and their pixel merger.
use crate::{
    Error, Fault, Frame, Invalid, Pipes, Result, Timeouts, Unsupported, Wait, bus,
    mixer::{MAX_STAGE, VACANT},
    pipe::Usage,
    read,
    regs::{
        CTL, CTL_CDM_ACTIVE, CTL_CWB_ACTIVE, CTL_DSC_ACTIVE, CTL_FETCH_PIPE_ACTIVE, CTL_FLUSH,
        CTL_INTF_ACTIVE, CTL_INTF_MASTER, CTL_LAYER_ACTIVE, CTL_MERGE_3D_ACTIVE,
        CTL_MERGE_3D_FLUSH, CTL_PIPE_ACTIVE, CTL_START, CTL_SW_RESET, CTL_TOP, CTL_WB_ACTIVE,
        LM_BLEND0_FG_SRC_SEL, LM_BLEND0_OP, LM1_BLEND0_FG_SRC_SEL, LM1_BLEND0_OP, MDSS_HW_VERSION,
        MERGE, MERGE_3D_MODE, MERGE_3D_MUX, PAIR, PIPE, SSPP_UBWC_ERROR_STATUS, STAGE,
    },
};
use hw::{Diag, Field, Mmio, Sleep, Window, wait};
use scanout::Rect;

/// Widest output of one mixer. linux: qcom,sde-mixer-linewidth.
pub(crate) const MIXER_WIDTH: u32 = 2560;
/// Merger update bit of CTL_FLUSH. linux: MERGE_3D_IDX.
pub(crate) const MERGED: u32 = 1 << 23;

/// Check for revision 13.0, any stepping.
pub(crate) fn revision(m: &impl Mmio) -> Result<u32> {
    let v = read(m, MDSS_HW_VERSION)?;
    if v >> 16 != 0xd000 {
        return Err(Error::Unsupported(Unsupported::Revision(v)));
    }
    Ok(v)
}
/// Set or clear owned interrupt enables. The word is shared with the
/// other paths.
pub(crate) fn interrupts(m: &impl Mmio, r: hw::Reg<u32>, mask: u32, on: bool) -> Result<()> {
    let bits = if on { mask } else { 0 };
    crate::update(m, r, mask, bits)?;
    if read(m, r)? & mask != bits {
        return Err(Error::Device(Fault::InterruptMask));
    }
    Ok(())
}

/// One scene and its hardware. Path n owns CTLn, mixers and ping-pong buffers 2n and
/// 2n+1, and merger n.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Path {
    pub index: usize,
    pub mixers: usize,
    pub bounds: Rect,
    pub pipes: Pipes,
    pub usage: Usage,
}
impl Path {
    /// linux: sde_crtc.c takes a second mixer for wide modes.
    pub(crate) fn new(index: usize, bounds: Rect, pipes: Pipes, usage: Usage) -> Result<Self> {
        let (w, h) = (bounds.width(), bounds.height());
        if w == 0 || h == 0 || h > 0xffff || w > 2 * MIXER_WIDTH || w > MIXER_WIDTH && w % 2 != 0 {
            return Err(Error::Invalid(Invalid::Timing));
        }
        if pipes == Pipes::NONE {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(Self {
            index,
            mixers: if w > MIXER_WIDTH { 2 } else { 1 },
            bounds,
            pipes,
            usage,
        })
    }
    /// The first ping-pong buffer, input of the output block.
    pub(crate) const fn buffer(&self) -> u32 {
        2 * self.index as u32
    }
    pub(crate) fn ctl<'a, M: Mmio>(&self, m: &'a M) -> Window<&'a M> {
        Window::new(m, self.index * CTL)
    }
    /// Mixers and ping-pong buffers, seen as the first pair.
    pub(crate) fn pair<'a, M: Mmio>(&self, m: &'a M) -> Window<&'a M> {
        Window::new(m, self.index * PAIR)
    }
    /// linux: sde_hw_ctl_reset_control.
    pub(crate) async fn reset(
        &self,
        h: &(impl Sleep + Diag),
        m: &impl Mmio,
        t: &Timeouts,
    ) -> Result<()> {
        let ctl = self.ctl(m);
        ctl.write(CTL_SW_RESET, 1);
        wait::bit(
            h,
            Wait::Reset,
            &ctl,
            CTL_SW_RESET,
            Field::<u32>::bit(0),
            false,
            t.reset,
        )
        .await
        .map(|_| ())
        .map_err(Into::into)
    }
    /// Route the mixers to one output.
    /// linux: sde_hw_ctl_intf_cfg_v1 and _sde_hw_merge_3d_setup_blend_mode.
    pub(crate) fn route(&self, m: &impl Mmio, interfaces: u32, writers: u32) {
        let ctl = self.ctl(m);
        let both = self.mixers == 2;
        for (r, v) in [
            (CTL_TOP, 0xf000_0000),
            (CTL_WB_ACTIVE, writers),
            (CTL_CWB_ACTIVE, 0),
            (CTL_INTF_ACTIVE, interfaces),
            (CTL_CDM_ACTIVE, 0),
            (CTL_DSC_ACTIVE, 0),
            (CTL_MERGE_3D_ACTIVE, u32::from(both) << self.index),
            (CTL_INTF_MASTER, interfaces),
        ] {
            ctl.write(r, v);
        }
        // Rows from the left and the right mixer take turns.
        let merge = if both { 3 } else { 0 };
        m.write(MERGE_3D_MODE.at(self.index, MERGE), merge);
    }
    /// Write a checked frame to the shadow bank and return the flush bits.
    pub(crate) fn compose(&self, m: &impl Mmio, frame: &Frame<'_>) -> Result<u32> {
        let bits = frame.program(m, self)?;
        self.ctl(m).write(CTL_MERGE_3D_FLUSH, 1 << self.index);
        Ok(bits | MERGED)
    }
    pub(crate) fn busy(&self, m: &impl Mmio) -> Result<bool> {
        Ok(read(&self.ctl(m), CTL_FLUSH)? != 0)
    }
    /// Report and clear errors of the bus clients and decoders.
    pub(crate) fn check(&self, m: &impl Mmio, v: &impl Mmio, more: u32) -> Result<()> {
        bus::errors(v, self.pipes.clients() | more)?;
        for p in self.pipes.iter() {
            let r = SSPP_UBWC_ERROR_STATUS.at(p as usize, PIPE);
            let status = read(m, r)? & 0x7fff_ffff;
            if status != 0 {
                m.write(r, 1 << 31);
                return Err(Error::Device(Fault::Compression(status)));
            }
        }
        Ok(())
    }
    /// Empty the mixers and disconnect everything. Returns the flush bits.
    /// linux: sde_encoder_helper_phys_disable.
    pub(crate) fn clear(&self, m: &impl Mmio) -> u32 {
        let (ctl, pair) = (self.ctl(m), self.pair(m));
        for (op, source) in [
            (LM_BLEND0_OP, LM_BLEND0_FG_SRC_SEL),
            (LM1_BLEND0_OP, LM1_BLEND0_FG_SRC_SEL),
        ] {
            for i in 0..=usize::from(MAX_STAGE) {
                pair.write(op.at(i, STAGE), 0);
                pair.write(source.at(i, STAGE), VACANT);
            }
        }
        m.write(MERGE_3D_MODE.at(self.index, MERGE), 0);
        m.write(MERGE_3D_MUX.at(self.index, MERGE), 0);
        for r in [
            CTL_FETCH_PIPE_ACTIVE,
            CTL_PIPE_ACTIVE,
            CTL_LAYER_ACTIVE,
            CTL_MERGE_3D_ACTIVE,
            CTL_INTF_ACTIVE,
            CTL_INTF_MASTER,
            CTL_WB_ACTIVE,
        ] {
            ctl.write(r, 0);
        }
        ctl.write(CTL_MERGE_3D_FLUSH, 1 << self.index);
        Frame::flush(self.index) | MERGED
    }
    /// Latch the cleared state. If the output clock is gone the next reset
    /// drops this request.
    pub(crate) fn trigger(&self, m: &impl Mmio, bits: u32) {
        let ctl = self.ctl(m);
        ctl.write(CTL_FLUSH, bits);
        ctl.write(CTL_START, 1);
    }
}
