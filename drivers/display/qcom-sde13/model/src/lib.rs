//! SDE 13.0 register model with separate shadow and live banks.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hw::{BusAddr, Mmio, Reg, Window};
use qcom_sde13::{
    Config, Controller, Result,
    regs::{
        CTL_FETCH_PIPE_ACTIVE, CTL_FLUSH, CTL_INTF_ACTIVE, CTL_LAYER_ACTIVE, CTL_PIPE_ACTIVE,
        CTL_PREPARE, CTL_START, CTL_SW_RESET, INTF_FRAME_COUNT, INTF_TEAR_TEAR_CHECK_EN,
        INTF_UNDERRUN_COUNT, INTR_CLEAR, INTR_EN, INTR_STATUS, INTR2_CLEAR, INTR2_EN, INTR2_STATUS,
        LM_BLEND0_CONST_ALPHA, LM_BLEND0_FG_SRC_SEL, LM_BLEND0_OP, LM_BORDER_COLOR_0,
        LM_BORDER_COLOR_1, LM_FG_COLOR_FILL_COLOR_0, LM_FG_COLOR_FILL_COLOR_1,
        LM_FG_COLOR_FILL_SIZE, LM_FG_COLOR_FILL_XY, LM_OP_MODE, LM_OUT_SIZE, MDSS_HW_VERSION,
        MIXER, PIPE, SSPP_CLK_CTRL, SSPP_OUT_SIZE, SSPP_OUT_XY, SSPP_SRC_FORMAT, SSPP_SRC_OP_MODE,
        SSPP_SRC_UNPACK_PATTERN, SSPP_SRC_XY, SSPP_SRC_YSTRIDE0, SSPP_SRC0_ADDR,
        SSPP_UBWC_ERROR_STATUS, STAGE, TEAR_INTR_CLEAR, TEAR_INTR_EN, TEAR_INTR_STATUS,
        UBWC_DEC_HW_VERSION, VBIF_XIN_CLR_ERR, VBIF_XIN_HALT_CTRL0, VBIF_XIN_HALT_CTRL1,
        VBIF_XIN_PND_ERR, VBIF_XIN_SRC_ERR,
    },
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Simulation-only placement of the bus window.
pub const BUS: usize = 0x30_0000;
/// Split one simulated mapping.
pub fn bind<M: Mmio + Clone>(m: M, cfg: Config) -> Result<Controller<M, Window<M>>> {
    Controller::new(m.clone(), Window::new(m, BUS), cfg)
}

/// Event the device never signals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stall {
    /// CTL reset clear.
    Reset,
    /// Consumption of the shadow registers.
    Flush,
    /// End of a transfer.
    Frame,
    /// Drain of the bus clients.
    Halt,
}

/// One scanout engine.
pub struct Display {
    presence: Presence,
    words: BTreeMap<usize, u32>,
    live: BTreeMap<usize, u32>,
    stall: Option<Stall>,
    late: Vec<usize>,
}
impl Default for Display {
    fn default() -> Self {
        Self::new(0xd000_0000)
    }
}
impl Display {
    /// A quiescent engine with the given revision word.
    #[must_use]
    pub fn new(revision: u32) -> Self {
        let mut d = Self {
            presence: Presence::new(BUS + 0x1074),
            words: BTreeMap::new(),
            live: BTreeMap::new(),
            stall: None,
            late: Vec::new(),
        };
        d.set(MDSS_HW_VERSION, revision);
        d.set(UBWC_DEC_HW_VERSION, 0x6000_0000);
        d
    }
    /// Suppress one kind of event.
    pub fn inject(&mut self, stall: Option<Stall>) {
        self.stall = stall;
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Seed a register.
    pub fn set(&mut self, r: Reg<u32>, v: u32) {
        self.words.insert(r.offset, v);
    }
    /// Value a read returns.
    #[must_use]
    pub fn reg(&self, r: Reg<u32>) -> u32 {
        self.words.get(&r.offset).copied().unwrap_or(0)
    }
    /// A register of the bus window.
    #[must_use]
    pub fn bus(&self, r: Reg<u32>) -> u32 {
        self.reg(r.at(1, BUS))
    }
    /// Value the last transfer used.
    #[must_use]
    pub fn active(&self, r: Reg<u32>) -> u32 {
        self.live.get(&r.offset).copied().unwrap_or(0)
    }
    /// Offsets written while their update was armed but not yet consumed.
    #[must_use]
    pub fn late(&self) -> &[usize] {
        &self.late
    }
    /// Raise sources independently of their enables.
    pub fn raise(&mut self, done: bool, underrun: bool, tear: u32) {
        self.set(INTR2_STATUS, self.reg(INTR2_STATUS) | u32::from(done));
        self.set(
            INTR_STATUS,
            self.reg(INTR_STATUS) | (u32::from(underrun) << 26),
        );
        self.set(TEAR_INTR_STATUS, self.reg(TEAR_INTR_STATUS) | tear);
        if underrun {
            let n = self.reg(INTF_UNDERRUN_COUNT).wrapping_add(1);
            self.set(INTF_UNDERRUN_COUNT, n);
        }
    }
    /// Consume an armed update when the pacing allows a transfer.
    pub fn latch(&mut self) {
        if self.stall == Some(Stall::Flush)
            || self.reg(CTL_FLUSH) == 0
            || self.reg(CTL_START) & 1 == 0
            || self.reg(INTF_TEAR_TEAR_CHECK_EN) & 1 == 0
            || self.reg(CTL_INTF_ACTIVE) == 0
        {
            return;
        }
        self.live = self.words.clone();
        self.set(CTL_FLUSH, 0);
        self.set(CTL_PREPARE, 0);
        if self.stall == Some(Stall::Frame) {
            return;
        }
        // Clients which are halted cannot fetch.
        let halted = self.bus(VBIF_XIN_HALT_CTRL0);
        let clients = [1, 5, 9, 13, 14, 15];
        let fetch = self.active(CTL_FETCH_PIPE_ACTIVE);
        let starved = (0..6).any(|i| fetch & (1 << i) != 0 && halted & (1 << clients[i]) != 0);
        self.set(CTL_START, 0);
        self.set(INTF_FRAME_COUNT, self.reg(INTF_FRAME_COUNT).wrapping_add(1));
        self.raise(true, starved, 0x0e);
    }
    fn clear(&mut self, r: Reg<u32>, bits: u32) {
        self.set(r, self.reg(r) & !bits);
    }
}
impl DwordRegs for Display {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.words.get(&o).copied().unwrap_or(0)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        for (clear, status) in [
            (INTR_CLEAR, INTR_STATUS),
            (INTR2_CLEAR, INTR2_STATUS),
            (TEAR_INTR_CLEAR, TEAR_INTR_STATUS),
            (VBIF_XIN_CLR_ERR.at(1, BUS), VBIF_XIN_PND_ERR.at(1, BUS)),
            (VBIF_XIN_CLR_ERR.at(1, BUS), VBIF_XIN_SRC_ERR.at(1, BUS)),
        ] {
            if o == clear.offset {
                self.clear(status, v);
            }
        }
        if (0..6).any(|i| o == SSPP_UBWC_ERROR_STATUS.at(i, PIPE).offset) && v >> 31 != 0 {
            self.words.insert(o, 0);
            return;
        }
        let shadow = (0x9_8000..0x11_c000).contains(&o);
        if shadow && self.reg(CTL_FLUSH) != 0 && self.reg(CTL_START) & 1 != 0 {
            self.late.push(o);
        }
        self.words.insert(o, v);
        if o == CTL_SW_RESET.offset && v == 1 && self.stall != Some(Stall::Reset) {
            self.words
                .retain(|&k, _| !(0x2_0000..0x2_1000).contains(&k));
            self.live.clear();
        } else if [
            CTL_FLUSH.offset,
            CTL_START.offset,
            INTF_TEAR_TEAR_CHECK_EN.offset,
        ]
        .contains(&o)
        {
            self.latch();
        } else if o == BUS + VBIF_XIN_HALT_CTRL0.offset && self.stall != Some(Stall::Halt) {
            self.set(VBIF_XIN_HALT_CTRL1.at(1, BUS), v << 16);
        }
    }
}
impl Device for Display {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (self.reg(INTR_STATUS) & self.reg(INTR_EN) != 0
                || self.reg(INTR2_STATUS) & self.reg(INTR2_EN) != 0
                || self.reg(TEAR_INTR_STATUS) & self.reg(TEAR_INTR_EN) != 0)
    }
}

// Reference sampler, independent of the driver's packing code. Components
// have ten bits and use the hardware order G, B, R, A.
fn region(x: u32, y: u32, origin: u32, size: u32) -> Option<(u32, u32)> {
    let col = x.checked_sub(origin & 0xffff)?;
    let row = y.checked_sub(origin >> 16)?;
    (col < size & 0xffff && row < size >> 16).then_some((col, row))
}
const fn color(gb: u32, ra: u32) -> [u32; 4] {
    [gb & 0x3ff, gb >> 16 & 0x3ff, ra & 0x3ff, ra >> 16 & 0x3ff]
}
impl Display {
    /// Clocks of pipes that software forces on.
    #[must_use]
    pub fn forced(&self) -> u32 {
        (0..6).fold(0, |v, i| v | (self.reg(SSPP_CLK_CTRL.at(i, PIPE)) & 1) << i)
    }
    fn sample_pipe(&self, cx: &Ctx, x: u32, y: u32, p: usize) -> Option<[u32; 4]> {
        let get = |r: Reg<u32>| self.active(r.at(p, PIPE));
        let size = get(SSPP_OUT_SIZE);
        let (mut col, mut row) = region(x, y, get(SSPP_OUT_XY), size)?;
        let (format, mode) = (get(SSPP_SRC_FORMAT), get(SSPP_SRC_OP_MODE));
        // Only linear 32-bit pixels.
        if format & 0xc080_80ff != 0xff || format >> 9 & 7 != 3 {
            return None;
        }
        if mode & (1 << 13) != 0 {
            col = (size & 0xffff) - 1 - col;
        }
        if mode & (1 << 14) != 0 {
            row = (size >> 16) - 1 - row;
        }
        let crop = get(SSPP_SRC_XY);
        let line = u64::from((crop >> 16) + row) * u64::from(get(SSPP_SRC_YSTRIDE0) & 0xffff);
        let at = u64::from(get(SSPP_SRC0_ADDR)) + line + u64::from((crop & 0xffff) + col) * 4;
        let pixel = cx.read_u32_le(BusAddr(at));
        let deep = format & (1 << 14) != 0;
        let mut out = [0; 4];
        for (i, part) in get(SSPP_SRC_UNPACK_PATTERN)
            .to_le_bytes()
            .into_iter()
            .enumerate()
        {
            out[(part & 3) as usize] = match (deep, i) {
                (true, 3) => (pixel >> 30) * 0x155,
                (true, _) => pixel >> (10 * i) & 0x3ff,
                (false, _) => {
                    let v = pixel >> (8 * i) & 0xff;
                    v << 2 | v >> 6
                }
            };
        }
        if format & (1 << 8) == 0 {
            out[3] = 0x3ff;
        }
        Some(out)
    }
    /// Blend the live scene at one position of the panel. The result has
    /// ten-bit red, green and blue. None is outside the panel, or an engine
    /// without mixers.
    #[must_use]
    pub fn sample(&self, cx: &Ctx, x: u32, y: u32) -> Option<[u32; 3]> {
        let width = self.active(LM_OUT_SIZE) & 0xffff;
        let side = x.checked_div(width)?;
        let i = side as usize;
        if self.active(CTL_LAYER_ACTIVE) & (1 << side) == 0
            || self.active(LM_OP_MODE.at(i, MIXER)) >> 31 != side
        {
            return None;
        }
        let local = x % width;
        region(local, y, 0, self.active(LM_OUT_SIZE.at(i, MIXER)))?;
        let lm = |r: Reg<u32>| self.active(r.at(i, MIXER));
        let mut dst = color(lm(LM_BORDER_COLOR_0), lm(LM_BORDER_COLOR_1));
        for stage in 0..11 {
            let get = |r: Reg<u32>| self.active(r.at(i, MIXER).at(stage, STAGE));
            let op = get(LM_BLEND0_OP);
            let source = get(LM_BLEND0_FG_SRC_SEL);
            let src = if op & (1 << 16) != 0 {
                let inside = region(
                    local,
                    y,
                    get(LM_FG_COLOR_FILL_XY),
                    get(LM_FG_COLOR_FILL_SIZE),
                )
                .is_some();
                (inside != (op & (1 << 17) != 0))
                    .then(|| color(get(LM_FG_COLOR_FILL_COLOR_0), get(LM_FG_COLOR_FILL_COLOR_1)))
            } else if source & 0xf0 == 0
                && (self.active(CTL_PIPE_ACTIVE) & self.active(CTL_FETCH_PIPE_ACTIVE))
                    >> (source & 15)
                    & 1
                    != 0
            {
                // Pipes use panel coordinates.
                self.sample_pipe(cx, x, y, (source & 15) as usize)
            } else {
                None
            };
            let Some(src) = src else { continue };
            let [fg, bg] =
                [get(LM_BLEND0_CONST_ALPHA) >> 16, get(LM_BLEND0_CONST_ALPHA)].map(|v| v & 0x3ff);
            // Select a constant or pixel alpha, invert, modulate, invert.
            let factor = |sel: u32, own: u32| {
                let mut a = [fg, bg, src[3], dst[3]][(sel & 3) as usize];
                if sel & 4 != 0 {
                    a = 0x3ff - a;
                }
                if sel & 0x18 != 0 {
                    a = (a * own + 0x1ff) / 0x3ff;
                }
                if sel & 16 != 0 { 0x3ff - a } else { a }
            };
            let (front, back) = (factor(op, fg), factor(op >> 8, bg));
            for (d, s) in dst.iter_mut().zip(src) {
                *d = ((s * front + *d * back + 0x1ff) / 0x3ff).min(0x3ff);
            }
        }
        Some([dst[2], dst[0], dst[1]])
    }
}
