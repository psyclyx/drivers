//! Power as the GPU sees it: the rails and clocks the embedder switches,
//! and SPTPRAC, which the driver switches through the wrapper registers.

use hw::Instant;

/// What the embedder controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rail {
    /// The CX power switch: wrapper registers, GBIF, the SMMU.
    Cx,
    /// The GX power switch: everything in the core window but GBIF.
    Gx,
    /// All clocks, including the ones registers need.
    Clocks,
}

/// SPTPRAC, on its way to `on` until `settled`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sptprac {
    pub(crate) on: bool,
    pub(crate) settled: Instant,
}

/// The state of everything with a switch.
#[derive(Debug)]
pub(crate) struct Power {
    pub(crate) cx: bool,
    pub(crate) gx: bool,
    pub(crate) clocks: bool,
    pub(crate) sptprac: Sptprac,
    /// `GPU_GMU_GX_SPTPRAC_CLOCK_CONTROL`. Running after power-up:
    /// upstream sees it running without having set it.
    pub(crate) sp_clock: bool,
}

impl Power {
    pub(crate) const OFF: Self = Self {
        cx: false,
        gx: false,
        clocks: false,
        sptprac: Sptprac {
            on: false,
            settled: Instant::ZERO,
        },
        sp_clock: true,
    };
    pub(crate) const fn cx_alive(&self) -> bool {
        self.cx && self.clocks
    }
    pub(crate) const fn gx_alive(&self) -> bool {
        self.cx && self.gx && self.clocks
    }
    pub(crate) fn sptprac_on(&self, now: Instant) -> bool {
        self.gx_alive() && self.sptprac.on && now >= self.sptprac.settled
    }
    /// `GMU_SPTPRAC_PWR_CLK_STATUS`.
    pub(crate) fn status(&self, now: Instant) -> u32 {
        let switch = match (self.sptprac.on, now >= self.sptprac.settled) {
            (false, false) => 1,
            (true, false) => 1 << 1 | 1 << 2,
            (false, true) => 1 << 2,
            (true, true) => 1 << 3,
        };
        let sp = self.sptprac_on(now) && self.sp_clock;
        let gx = if self.gx { 1 << 5 } else { 1 << 6 | 1 << 7 };
        switch | u32::from(!sp) << 4 | gx
    }
}
