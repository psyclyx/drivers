//! SDE 6.6 register model with independent shadow and live stages.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod color;
mod mdss;
mod security;
use color::Banks;
use hw::{BusAddr, Mmio, Reg, Window};
use qcom_sde::{
    Config, Controller, Result,
    regs::{
        CTL_FLUSH, CTL_LAYER, CTL_LAYER_EXT2, CTL_LAYER_EXT3, CTL_PREPARE, CTL_START, CTL_SW_RESET,
        CTL_TOP, HIST_INTR_CLEAR, HIST_INTR_EN, HIST_INTR_STATUS, INTF_FRAME_COUNT, INTF_MISR_CTRL,
        INTF_STATUS, INTF_TEAR_TEAR_CHECK_EN, INTF_TIMING_ENGINE_EN, INTF_UNDERRUN_COUNT,
        INTR_CLEAR, INTR_EN, INTR_STATUS, LM_BLEND0_CONST_ALPHA, LM_BLEND0_OP, LM_BORDER_COLOR_0,
        LM_BORDER_COLOR_1, LM_FG_COLOR_FILL_COLOR_0, LM_FG_COLOR_FILL_COLOR_1,
        LM_FG_COLOR_FILL_SIZE, LM_FG_COLOR_FILL_XY, LM_MISR_CTRL, LM_OUT_SIZE, MDSS_HW_VERSION,
        SDE_HW_RC_REG10, SSPP_EXCL_REC_CTL, SSPP_EXCL_REC_SIZE, SSPP_EXCL_REC_SIZE_REC1,
        SSPP_EXCL_REC_XY, SSPP_EXCL_REC_XY_REC1, SSPP_OUT_SIZE, SSPP_OUT_SIZE_REC1, SSPP_OUT_XY,
        SSPP_OUT_XY_REC1, SSPP_SRC_FORMAT, SSPP_SRC_FORMAT_REC1, SSPP_SRC_OP_MODE,
        SSPP_SRC_OP_MODE_REC1, SSPP_SRC_SIZE, SSPP_SRC_SIZE_REC1, SSPP_SRC_UNPACK_PATTERN,
        SSPP_SRC_UNPACK_PATTERN_REC1, SSPP_SRC_XY, SSPP_SRC_XY_REC1, SSPP_SRC_YSTRIDE0,
        SSPP_SRC0_ADDR, SSPP_SRC1_ADDR, SSPP_UBWC_ERROR_STATUS, TEAR_INTR_CLEAR, TEAR_INTR_EN,
        TEAR_INTR_STATUS, VBIF_XIN_CLR_ERR, VBIF_XIN_HALT_CTRL0, VBIF_XIN_HALT_CTRL1,
        VBIF_XIN_PND_ERR, VBIF_XIN_SRC_ERR,
    },
};
pub use security::Violation;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;
/// Simulation-only placement of the separate bus window.
pub const BUS: usize = 0x90000;
/// Split one simulated mapping.
pub fn bind<M: Mmio + Clone>(m: M, cfg: Config) -> Result<Controller<M, Window<M>>> {
    Controller::new(m.clone(), Window::new(m, BUS), cfg)
}
/// Drop an individual event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stall {
    /// CTL reset clear.
    Reset,
    /// Latch shadow registers.
    Flush,
    /// Frame complete.
    Frame,
    /// Timing engine disable.
    Drain,
    /// VBIF client drain.
    Halt,
}

/// Display identification and initial timing fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Initial MDSS hardware version including the stepping.
    pub revision: u32,
    /// Optional event to suppress at power-on.
    pub stall: Option<Stall>,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            revision: 0x6006_0001,
            stall: None,
        }
    }
}
/// One simulated scanout engine.
pub struct Display {
    cfg: ModelConfig,
    presence: Presence,
    words: BTreeMap<usize, u32>,
    live: BTreeMap<usize, u32>,
    maps: Option<blit_model::Domains>,
    violations: Vec<Violation>,
    loading: Banks,
    displayed: Banks,
    mask: Vec<u64>,
    pointer: usize,
    stall: Option<Stall>,
}
impl Default for Display {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Display {
    /// Construct a display with the supplied identification and timing behavior.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut d = Self {
            cfg,
            maps: None,
            violations: Vec::new(),
            presence: Presence::new(BUS + 0x2008),
            words: BTreeMap::new(),
            live: BTreeMap::new(),
            loading: Banks::default(),
            displayed: Banks::default(),
            mask: vec![],
            pointer: 0,
            stall: cfg.stall,
        };
        d.set(MDSS_HW_VERSION, cfg.revision);
        d
    }
    /// Original settings before fault injection.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Suppress one kind of transition.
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
    /// Inspect the software-visible value.
    #[must_use]
    pub fn reg(&self, r: Reg<u32>) -> u32 {
        self.get(r.offset)
    }
    fn get(&self, o: usize) -> u32 {
        let raw = self.words.get(&o).copied().unwrap_or(0);
        if o == qcom_sde::regs::HW_INTR_STATUS.offset {
            self.summary(raw)
        } else {
            raw
        }
    }
    /// Inspect an active shadowed register.
    #[must_use]
    pub fn active(&self, r: Reg<u32>) -> u32 {
        self.live.get(&r.offset).copied().unwrap_or(0)
    }
    /// Inspect one 36-bit corner SRAM location.
    #[must_use]
    pub fn mask(&self, i: usize) -> u64 {
        self.mask.get(i).copied().unwrap_or(0)
    }
    /// Inject sources independently of the enable mask.
    pub fn raise(&mut self, main: u32, tear: u32) {
        self.set(INTR_STATUS, self.reg(INTR_STATUS) | main);
        self.set(TEAR_INTR_STATUS, self.reg(TEAR_INTR_STATUS) | tear);
        if main & (1 << 26) != 0 {
            self.set(
                INTF_UNDERRUN_COUNT,
                self.reg(INTF_UNDERRUN_COUNT).wrapping_add(1),
            );
        }
    }
    fn irq(&self) -> bool {
        self.reg(INTR_STATUS) & self.reg(INTR_EN) != 0
            || self.reg(HIST_INTR_STATUS) & self.reg(HIST_INTR_EN) != 0
            || self.reg(TEAR_INTR_STATUS) & self.reg(TEAR_INTR_EN) != 0
    }
    /// Complete the current transfer or advance a video scan.
    pub fn complete(&mut self) {
        let cmd = self.reg(CTL_TOP) & (1 << 17) != 0;
        self.set(CTL_START, 0);
        self.set(INTF_FRAME_COUNT, self.reg(INTF_FRAME_COUNT).wrapping_add(1));
        if cmd {
            self.raise(1 << 8, 0x0e);
        } else {
            self.raise(1 << 27, 0);
        }
        self.histogram_done();
        for ctrl in [LM_MISR_CTRL, INTF_MISR_CTRL] {
            let v = self.reg(ctrl);
            if v & 256 != 0 {
                self.set(ctrl, if v & 255 > 1 { v - 1 } else { v | 512 });
            }
        }
    }
    /// Latch a pending bank when the selected trigger is available.
    pub fn latch(&mut self) {
        if self.stall == Some(Stall::Flush) || self.reg(CTL_FLUSH) == 0 {
            return;
        }
        let cmd = self.reg(CTL_TOP) & (1 << 17) != 0;
        if (cmd && (self.reg(CTL_START) == 0 || self.reg(INTF_TEAR_TEAR_CHECK_EN) == 0))
            || (!cmd && self.reg(INTF_STATUS) == 0)
        {
            return;
        }
        self.latch_color();
        if let Err(e) = self.check_fetches() {
            self.violations.push(e);
            self.raise(1 << 26, 0);
        }
        self.set(CTL_FLUSH, 0);
        self.set(CTL_PREPARE, 0);
        if self.stall != Some(Stall::Frame) {
            self.complete();
        }
    }
    fn corner(&mut self, v: u32) {
        if v & (1 << 30) != 0 {
            self.pointer = ((v as usize >> 18) & 4095) * 2;
        }
        let i = self.pointer / 2;
        if i >= 2720 {
            return;
        }
        if i >= self.mask.len() {
            self.mask.resize(i + 1, 0);
        }
        if self.pointer & 1 == 0 {
            self.mask[i] = u64::from(v & 0x3ffff);
        } else {
            self.mask[i] |= u64::from(v & 0x3ffff) << 18;
        }
        self.pointer += 1;
    }
    fn clear(&mut self, r: Reg<u32>, bits: u32) {
        self.set(r, self.reg(r) & !bits);
    }
}
impl DwordRegs for Display {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.get(o)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if o == qcom_sde::regs::HW_INTR_STATUS.offset {
            return;
        }
        if o == INTR_CLEAR.offset {
            self.clear(INTR_STATUS, v);
            return;
        }
        if o == HIST_INTR_CLEAR.offset {
            self.clear(HIST_INTR_STATUS, v);
            return;
        }
        if o == TEAR_INTR_CLEAR.offset {
            self.clear(TEAR_INTR_STATUS, v);
            return;
        }
        if o == BUS + VBIF_XIN_CLR_ERR.offset {
            for r in [VBIF_XIN_SRC_ERR, VBIF_XIN_PND_ERR] {
                self.clear(r.at(1, BUS), v);
            }
            return;
        }
        if [
            SSPP_UBWC_ERROR_STATUS.offset,
            SSPP_UBWC_ERROR_STATUS.offset + 0x20000,
        ]
        .contains(&o)
            && v >> 31 != 0
        {
            self.words.insert(o, 0);
            return;
        }
        self.loading.write(o, v);
        self.words.insert(o, v);
        if o == CTL_SW_RESET.offset && v == 1 && self.stall != Some(Stall::Reset) {
            self.words.retain(|&k, _| !(0x2000..0x2200).contains(&k));
            self.live.clear();
            self.displayed = Banks::default();
        } else if o == INTF_TIMING_ENGINE_EN.offset {
            if v != 0 || self.stall != Some(Stall::Drain) {
                self.set(INTF_STATUS, v);
            }
            if v != 0 {
                self.latch();
            }
        } else if o == CTL_FLUSH.offset || o == CTL_START.offset {
            self.latch();
        } else if o == BUS + VBIF_XIN_HALT_CTRL0.offset && self.stall != Some(Stall::Halt) {
            self.set(VBIF_XIN_HALT_CTRL1.at(1, BUS), v << 16);
        } else if o == SDE_HW_RC_REG10.offset {
            self.corner(v);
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
        self.presence.is_present() && self.reg(qcom_sde::regs::HW_INTR_STATUS) != 0
    }
}

// Reference sampler, deliberately independent of the driver's packing code.
// Components use the hardware order G, B, R, A.
fn region(x: u32, y: u32, origin: u32, size: u32) -> Option<(u32, u32)> {
    let col = x.checked_sub(origin & 65535)?;
    let row = y.checked_sub(origin >> 16)?;
    (col < size & 65535 && row < size >> 16).then_some((col, row))
}
fn color(gb: u32, ra: u32) -> [u32; 4] {
    [
        (gb >> 4) & 255,
        (gb >> 20) & 255,
        (ra >> 4) & 255,
        (ra >> 20) & 255,
    ]
}
impl Display {
    fn sample_pipe(&self, cx: &Ctx, pos: (u32, u32), p: usize, second: bool) -> Option<[u32; 4]> {
        let get = |r: Reg<u32>| self.active(r.at(p, 0x20000));
        let read = |first, other| get(if second { other } else { first });
        let size = read(SSPP_OUT_SIZE, SSPP_OUT_SIZE_REC1);
        let (col, row) = region(pos.0, pos.1, read(SSPP_OUT_XY, SSPP_OUT_XY_REC1), size)?;
        let fmt = read(SSPP_SRC_FORMAT, SSPP_SRC_FORMAT_REC1);
        if fmt & 0xc000_c0ff != 0xff || fmt >> 9 & 3 != 3 {
            return None;
        }
        let crop = read(SSPP_SRC_SIZE, SSPP_SRC_SIZE_REC1);
        let xy = read(SSPP_SRC_XY, SSPP_SRC_XY_REC1);
        let op = read(SSPP_SRC_OP_MODE, SSPP_SRC_OP_MODE_REC1);
        let sample = |index: u32, src: u32, dst: u32, bit: u32| {
            let j = index * src / dst;
            if op & bit == 0 { j } else { src - 1 - j }
        };
        let x = (xy & 65535) + sample(col, crop & 65535, size & 65535, 1 << 13);
        let y = (xy >> 16) + sample(row, crop >> 16, size >> 16, 1 << 14);
        if get(SSPP_EXCL_REC_CTL) & (1 << u32::from(second)) != 0
            && region(
                x,
                y,
                read(SSPP_EXCL_REC_XY, SSPP_EXCL_REC_XY_REC1),
                read(SSPP_EXCL_REC_SIZE, SSPP_EXCL_REC_SIZE_REC1),
            )
            .is_some()
        {
            return None;
        }
        let addr = u64::from(read(SSPP_SRC0_ADDR, SSPP_SRC1_ADDR));
        let pitch = u64::from((get(SSPP_SRC_YSTRIDE0) >> (16 * u32::from(second))) & 65535);
        let pixel = cx.read_u32_le(BusAddr(addr + u64::from(y) * pitch + u64::from(x) * 4));
        let mut out = [0; 4];
        let unpack = read(SSPP_SRC_UNPACK_PATTERN, SSPP_SRC_UNPACK_PATTERN_REC1);
        for (v, idx) in pixel.to_le_bytes().into_iter().zip(unpack.to_le_bytes()) {
            out[(idx & 3) as usize] = u32::from(v);
        }
        if fmt & 256 == 0 {
            out[3] = 255;
        }
        Some(out)
    }
    /// Sample the live mixer for linear 8888 sources and solid stages.
    /// Uses nearest-neighbor locations to test the scaler coordinates.
    #[must_use]
    pub fn sample(&self, cx: &Ctx, x: u32, y: u32) -> Option<u32> {
        region(x, y, 0, self.active(LM_OUT_SIZE))?;
        let route = self.active(CTL_LAYER);
        let inputs = [
            (route & 7, 0, false),
            (route >> 18 & 7, 1, false),
            (self.active(CTL_LAYER_EXT3) & 15, 0, true),
            (self.active(CTL_LAYER_EXT2) >> 8 & 15, 1, true),
        ];
        let mut dst = color(
            self.active(LM_BORDER_COLOR_0),
            self.active(LM_BORDER_COLOR_1),
        );
        for stage in 0_u32..=4 {
            let get = |r: Reg<u32>| self.active(r.at(stage.saturating_sub(1) as usize, 0x18));
            let op = if stage == 0 { 0 } else { get(LM_BLEND0_OP) };
            let src = if op & (1 << 16) != 0 {
                let hit =
                    region(x, y, get(LM_FG_COLOR_FILL_XY), get(LM_FG_COLOR_FILL_SIZE)).is_some();
                (hit == (op & (1 << 17) == 0))
                    .then(|| color(get(LM_FG_COLOR_FILL_COLOR_0), get(LM_FG_COLOR_FILL_COLOR_1)))
            } else {
                inputs
                    .iter()
                    .find(|a| a.0 == stage + 1)
                    .and_then(|a| self.sample_pipe(cx, (x, y), a.1, a.2))
            };
            let Some(src) = src else { continue };
            let opacity = if stage == 0 {
                255
            } else {
                get(LM_BLEND0_CONST_ALPHA) >> 16
            };
            let a = if op & 0x200 != 0 {
                (src[3] * opacity + 127) / 255
            } else {
                opacity
            };
            let fg = if op & 2 == 0 { opacity } else { a };
            for i in 0..3 {
                dst[i] = ((src[i] * fg + dst[i] * (255 - a) + 127) / 255).min(255);
            }
        }
        Some((dst[2] << 16) | (dst[0] << 8) | dst[1])
    }
}
