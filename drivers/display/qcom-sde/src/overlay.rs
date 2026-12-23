//! A picture above the one that firmware left running.
//!
//! [Controller](crate::Controller) wants the whole path, and adopting one
//! wants every setting to be what it would have chosen itself. Firmware
//! chooses differently. This leaves VIG0, the interface and compression as
//! they are, and adds DMA0 one stage above VIG0.
//! linux: sde_plane.c, sde_crtc.c, sde_encoder_phys_vid.c.
use crate::{
    Error, Fault, Invalid, Result, Unsupported,
    mixer::Factors,
    pipe::{self, Pipe, Plane},
    read,
    regs::{
        CTL_FETCH_PIPE_ACTIVE, CTL_FLUSH, CTL_LAYER, CTL_LAYER_EXT2, CTL_LAYER_EXT3, CTL_PREPARE,
        CTL_START, CTL_SW_RESET, CTL_TOP, INTF_STATUS, INTR_CLEAR, INTR_EN, INTR_STATUS,
        LM_BLEND0_CONST_ALPHA, LM_BLEND0_OP, LM_OUT_SIZE, MDSS_HW_VERSION,
    },
    update,
};
use dsi::handoff::Setup;
use hw::{Barrier, Fence, Mmio};
use scanout::Rect;

const VSYNC: u32 = 1 << 27;
const UNDERRUN: u32 = 1 << 26;
const MINE: u32 = VSYNC | UNDERRUN;
/// Mixer routing of DMA0.
const ROUTE: u32 = 7 << 18;
/// Control path, mixer and DMA0.
const FLUSH: u32 = 1 << 17 | 1 << 6 | 1 << 11;

/// What one interrupt was about.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Event {
    /// The last change is on the panel from this frame on. What was shown
    /// before is not read any more.
    pub done: bool,
    /// The panel wanted a pixel that was not there yet.
    pub underrun: bool,
}

/// DMA0 above a firmware picture on VIG0.
pub struct Overlay<M> {
    m: M,
    /// The mixer stage, counted like in [Plane::stage].
    stage: u8,
    bounds: Rect,
    /// Refreshes more than 60 times a second.
    high: bool,
    pending: bool,
}
impl<M: Mmio> Overlay<M> {
    /// Look at a running video path. Writes nothing.
    ///
    /// An overlay of an earlier owner may still be on. [Self::hide] ends it.
    pub fn new(m: M, high: bool) -> Result<Self> {
        let version = read(&m, MDSS_HW_VERSION)?;
        if version >> 16 != 0x6006 {
            return Err(Error::Unsupported(Unsupported::Revision(version)));
        }
        if read(&m, INTF_STATUS)? & 1 == 0
            || read(&m, CTL_SW_RESET)? & 1 != 0
            || read(&m, CTL_START)? & 1 != 0
        {
            return Err(Error::Invalid(Invalid::State));
        }
        let base = read(&m, CTL_LAYER)? & 7;
        let command = read(&m, CTL_TOP)? & 1 << 17 != 0;
        // Second rectangles would be a picture of somebody else.
        let more = read(&m, CTL_LAYER_EXT2)? & 15 << 8 | read(&m, CTL_LAYER_EXT3)? & 15;
        if command || more != 0 || !(1..=4).contains(&base) {
            return Err(Error::Unsupported(Unsupported::Mode));
        }
        let size = read(&m, LM_OUT_SIZE)?;
        Ok(Self {
            m,
            stage: base as u8,
            bounds: Rect::from_size(size & 0xffff, size >> 16),
            high,
            pending: false,
        })
    }
    /// The stage that a plane for [Self::show] has to name.
    #[must_use]
    pub const fn stage(&self) -> u8 {
        self.stage
    }
    /// Visible pixels.
    #[must_use]
    pub const fn bounds(&self) -> Rect {
        self.bounds
    }
    /// The last change, if it has happened, left DMA0 on.
    pub fn shown(&self) -> Result<bool> {
        Ok(read(&self.m, CTL_LAYER)? & ROUTE != 0)
    }
    /// A change waits for the next frame.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.pending
    }
    /// Show this from the next frame on. Its memory, and that of the plane
    /// before it, stay in use until [Self::service] says that it is done.
    pub fn show(&mut self, h: &impl Barrier, plane: Plane<'_>) -> Result<()> {
        plane.check(self.bounds)?;
        if plane.pipe != Pipe::Dma || plane.stage != self.stage {
            return Err(Error::Invalid(Invalid::Blend));
        }
        self.available()?;
        let m = &self.m;
        m.write(CTL_PREPARE, 1);
        pipe::program(&Setup::Program(m), plane, None, 0, self.high)?;
        let f = Factors::calculate(plane.blend);
        let blend = usize::from(self.stage) - 1;
        m.write(LM_BLEND0_CONST_ALPHA.at(blend, 0x18), f.alpha);
        m.write(LM_BLEND0_OP.at(blend, 0x18), f.op);
        update(m, CTL_LAYER, ROUTE, u32::from(self.stage + 1) << 18)?;
        // Firmware leaves this at zero, which means all of them.
        m.write(CTL_FETCH_PIPE_ACTIVE, 1 << 16 | 1);
        self.publish(h)
    }
    /// Only the firmware's picture from the next frame on.
    pub fn hide(&mut self, h: &impl Barrier) -> Result<()> {
        self.available()?;
        self.m.write(CTL_PREPARE, 1);
        update(&self.m, CTL_LAYER, ROUTE, 0)?;
        self.m.write(CTL_FETCH_PIPE_ACTIVE, 1 << 16);
        self.publish(h)
    }
    fn available(&self) -> Result<()> {
        if self.pending || read(&self.m, CTL_FLUSH)? != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        Ok(())
    }
    fn publish(&mut self, h: &impl Barrier) -> Result<()> {
        let m = &self.m;
        m.write(INTR_CLEAR, MINE);
        update(m, INTR_EN, MINE, MINE)?;
        if read(m, INTR_EN)? & MINE != MINE {
            return Err(Error::Device(Fault::InterruptMask));
        }
        h.fence(Fence::DmaWrite);
        m.write(CTL_FLUSH, FLUSH);
        self.pending = true;
        Ok(())
    }
    /// Serve one interrupt, or look without one. Nothing interrupts while
    /// no change waits.
    pub fn service(&mut self, h: &impl Barrier) -> Result<Event> {
        let m = &self.m;
        let status = read(m, INTR_STATUS)? & MINE;
        // A frame that began before the change was complete has not taken it.
        let latched = read(m, CTL_FLUSH)? == 0;
        if status != 0 {
            m.write(INTR_CLEAR, status);
        }
        let done = self.pending && latched && status & VSYNC != 0;
        if done {
            self.pending = false;
            update(m, INTR_EN, MINE, 0)?;
            h.fence(Fence::DmaRead);
        }
        Ok(Event {
            done,
            underrun: status & UNDERRUN != 0,
        })
    }
}
