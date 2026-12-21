//! DECON trigger, shadow, composition and quality-engine model.
#![forbid(unsafe_code)]
use exynos_decon::{
    Config, Controller, Registers, Result,
    gamut::{ENTRIES, Gamut},
    quality::Dqe,
    regs::{
        CGC_BASE_ADDR_SET_0, CGC_ENABLE, CGC_IN_CTRL_1, CGC_IRQ, CON_WIN, DECON_INT_EN,
        DECON_INT_PEND, DECON_INT_PEND_EXTRA, DQE_CGC_CON, DQE_CGC_LUT_B, DQE_CGC_LUT_G,
        DQE_CGC_LUT_R, DSIMIF_SEL, FRAME_COUNT, GLOBAL_CON, GLOBAL_CON_IDLE_STATUS,
        GLOBAL_CON_OPERATION_MODE_CMD_F, GLOBAL_CON_RUN_STATUS, GLOBAL_CON_SRESET,
        GLOBAL_CON_TEN_BPC_MODE_F, HW_TE_CNT, HW_TRIG_EN, HW_TRIG_MASK_DECON, INT_PEND_EXTRA,
        INT_PEND_FRAME_DONE, INT_PEND_FRAME_START, SHD_REG_UP_REQ, SW_TRIG_EN, TRIG_CON,
        WIN_COLORMAP_0, WIN_COLORMAP_1, WIN_EN_F, WIN_END_POSITION, WIN_FUNC_CON_0, WIN_FUNC_CON_1,
        WIN_MAPCOLOR_EN_F, WIN_START_POSITION,
    },
};
use hw::{BusAddr, Mmio, Reg, Window};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;
pub mod histogram;
/// Shared clock block.
pub const CLOCKS: usize = 0x1000;
/// Mixer windows.
pub const WINDOWS: usize = 0x2000;
/// Per-mixer window selection.
pub const CONTROL: usize = 0x1_0000;
/// Shared selectors and encoders.
pub const SHARED: usize = 0x1_e000;
/// Quality engine.
pub const QUALITY: usize = 0x2_e000;
/// Gamut RAM.
pub const COLOR: usize = 0x3_4000;
/// Gamut DMA.
pub const TRANSFER: usize = 0x3_e000;
/// Bind the modeled display, with independently addressed resources.
pub fn bind<M: Mmio + Clone>(m: M, cfg: Config) -> Result<Controller<Window<M>>> {
    let w = |base| Window::new(m.clone(), base);
    Controller::new(
        Registers {
            main: w(0),
            win: w(WINDOWS),
            wincon: w(CONTROL),
            sub: w(SHARED),
            clock: w(CLOCKS),
        },
        cfg,
    )
}
/// Bind a DQE to the simulated register block.
pub fn quality<M: Mmio + Clone>(m: M) -> Dqe<Window<M>> {
    Dqe::new(Window::new(m.clone(), QUALITY), Window::new(m, QUALITY))
}
/// Bind a gamut uploader to the simulated transfer engine.
pub fn gamut<M: Mmio + Clone>(m: M) -> Result<Gamut<Window<M>>> {
    Gamut::new(
        Window::new(m.clone(), COLOR),
        Window::new(m, TRANSFER),
        Gamut::<Window<M>>::LINUX,
    )
}
/// Suppress a device transition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stall {
    /// Software reset.
    Reset,
    /// Start request.
    Run,
    /// Latch.
    Shadow,
    /// End of frame.
    Frame,
    /// Per-frame stop only.
    Drain,
    /// Both stop methods.
    Halt,
    /// Gamut request.
    Cgc,
    /// Reject bulk histogram transfer.
    Bulk,
    /// Firmware refuses histogram changes.
    Protected,
}

/// Free-running TE and optional suppressed event.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Automatically raise a TE edge when the trigger is unmasked.
    pub automatic_te: bool,
    /// Stuck hardware event.
    pub stall: Option<Stall>,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            automatic_te: true,
            stall: None,
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Plane {
    enable: u32,
    start: u32,
    end: u32,
    alpha: u32,
    blend: u32,
    color: [u32; 2],
}
/// Mixer with active and shadow windows.
pub struct Display {
    presence: Presence,
    cfg: ModelConfig,
    words: BTreeMap<usize, u32>,
    active: [Plane; 14],
    /// Recorded input frames for the simulated display monitor.
    pub calls: Vec<smccc::Registers>,
    reply: smccc::Registers,
}
impl Default for Display {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Display {
    /// All windows off. Both serial interfaces start disconnected.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut d = Self {
            cfg,
            presence: Presence::new(histogram::SERVICE + 8),
            calls: Vec::new(),
            reply: [0; 8],
            words: BTreeMap::new(),
            active: [Plane::default(); 14],
        };
        d.set(0, GLOBAL_CON, GLOBAL_CON_IDLE_STATUS);
        d.set(SHARED, DSIMIF_SEL, 0xf);
        d.set(SHARED, DSIMIF_SEL.at(1, 0x1000), 0xf);
        d
    }
    /// Current fault settings.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Suppress an event.
    pub fn inject(&mut self, stall: Option<Stall>) {
        self.cfg.stall = stall;
    }
    /// Simulate removal.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Seed bootloader state or simulated readbacks.
    pub fn set(&mut self, base: usize, reg: Reg<u32>, value: u32) {
        self.words.insert(base + reg.offset, value);
    }
    /// Inspect register state.
    #[must_use]
    pub fn reg(&self, base: usize, reg: Reg<u32>) -> u32 {
        self.get(base + reg.offset)
    }
    fn get(&self, off: usize) -> u32 {
        self.words.get(&off).copied().unwrap_or(0)
    }
    /// Inject a display interrupt.
    pub fn raise(&mut self, main: u32, extra: u32) {
        let bits = main | if extra == 0 { 0 } else { INT_PEND_EXTRA };
        self.set(0, DECON_INT_PEND, self.reg(0, DECON_INT_PEND) | bits);
        self.set(
            0,
            DECON_INT_PEND_EXTRA,
            self.reg(0, DECON_INT_PEND_EXTRA) | extra,
        );
    }
    fn irq(&self) -> bool {
        let en = self.reg(0, DECON_INT_EN);
        en & 1 != 0 && self.reg(0, DECON_INT_PEND) & en != 0
    }
    /// Deliver a tearing-effect pulse.
    pub fn te(&mut self) {
        let ctrl = self.reg(0, TRIG_CON);
        if ctrl & (HW_TRIG_MASK_DECON | HW_TRIG_EN) == HW_TRIG_EN {
            self.set(0, HW_TE_CNT, self.reg(0, HW_TE_CNT).wrapping_add(1));
            self.latch();
        }
    }
    fn latch(&mut self) {
        let req = self.reg(0, SHD_REG_UP_REQ);
        if self.cfg.stall == Some(Stall::Shadow)
            || req == 0
            || self.reg(0, GLOBAL_CON) & GLOBAL_CON_RUN_STATUS == 0
        {
            return;
        }
        for i in 0..14 {
            if req & (1 << i) == 0 {
                continue;
            }
            let win = WINDOWS + 0x1000 * i;
            self.active[i] = Plane {
                enable: self.reg(CONTROL, CON_WIN.at(i, 0x1000)),
                start: self.reg(win, WIN_START_POSITION),
                end: self.reg(win, WIN_END_POSITION),
                alpha: self.reg(win, WIN_FUNC_CON_0),
                blend: self.reg(win, WIN_FUNC_CON_1),
                color: [self.reg(win, WIN_COLORMAP_0), self.reg(win, WIN_COLORMAP_1)],
            };
        }
        self.set(0, SHD_REG_UP_REQ, 0);
        self.set(
            0,
            GLOBAL_CON,
            self.reg(0, GLOBAL_CON) & !GLOBAL_CON_IDLE_STATUS,
        );
        self.raise(INT_PEND_FRAME_START, 0);
        if self.cfg.stall != Some(Stall::Frame) {
            self.complete();
        }
    }
    /// Finish an already latched frame.
    pub fn complete(&mut self) {
        self.set(0, FRAME_COUNT, self.reg(0, FRAME_COUNT).wrapping_add(1));
        self.set(
            0,
            GLOBAL_CON,
            self.reg(0, GLOBAL_CON) | GLOBAL_CON_IDLE_STATUS,
        );
        self.raise(INT_PEND_FRAME_DONE, 0);
    }
    fn request(&mut self) {
        let control = self.reg(0, GLOBAL_CON);
        if control & 3 != 3 {
            if self.cfg.stall == Some(Stall::Halt)
                || (self.cfg.stall == Some(Stall::Drain) && control & 2 != 0)
            {
                return;
            }
            self.set(
                0,
                GLOBAL_CON,
                (control & !GLOBAL_CON_RUN_STATUS) | GLOBAL_CON_IDLE_STATUS,
            );
            self.set(0, SHD_REG_UP_REQ, 0);
            return;
        }
        if self.cfg.stall == Some(Stall::Run) {
            return;
        }
        self.set(0, GLOBAL_CON, control | GLOBAL_CON_RUN_STATUS);
        if control & GLOBAL_CON_OPERATION_MODE_CMD_F == 0 {
            self.latch();
        }
    }
    /// Evaluate one active RGB sample over a black background.
    /// The callback supplies ARGB8888 content from a logical DPP channel.
    pub fn sample(&self, x: u32, y: u32, mut fetch: impl FnMut(u8, u32, u32) -> u32) -> u32 {
        let mut result = 0;
        let ten = self.reg(0, GLOBAL_CON) & GLOBAL_CON_TEN_BPC_MODE_F != 0;
        for p in &self.active {
            let x0 = p.start & 0x3fff;
            let y0 = p.start >> 16;
            if p.enable & WIN_EN_F == 0 || x < x0 || x > p.end & 0x3fff || y < y0 || y > p.end >> 16
            {
                continue;
            }
            let src = if p.enable & WIN_MAPCOLOR_EN_F != 0 {
                let color = |v: u32| (v & 0x3ff) >> if ten { 2 } else { 0 };
                (p.color[0] >> 16) << 24
                    | color(p.color[0]) << 16
                    | color(p.color[1] >> 16) << 8
                    | color(p.color[1])
            } else {
                let ch = ((p.enable >> 4) & 15) as u8;
                fetch(if ch > 7 { ch - 1 } else { ch }, x - x0, y - y0)
            };
            let plane = (p.alpha >> 16) & 255;
            let pixel = src >> 24;
            let effective = (pixel * plane + 127) / 255;
            let factor = |n: u32| match n & 15 {
                1 => 255,
                6 => plane,
                10 => effective,
                11 => 255 - effective,
                _ => 0,
            };
            let fg = factor(p.blend >> 24);
            let bg = factor(p.blend >> 16);
            let mut next = 0;
            for shift in [0, 8, 16] {
                let src_component = (src >> shift) & 255;
                let dst_component = (result >> shift) & 255;
                let value: u32 = (src_component * fg + dst_component * bg + 127) / 255;
                next |= value.min(255) << shift;
            }
            result = next;
        }
        result
    }
    fn upload(&mut self, cx: &mut Ctx) {
        if self.cfg.stall == Some(Stall::Cgc)
            || self.reg(COLOR, DQE_CGC_CON) & 16 == 0
            || self.reg(TRANSFER, CGC_IN_CTRL_1) & 1 == 0
        {
            return;
        }
        let base = BusAddr(u64::from(self.reg(TRANSFER, CGC_BASE_ADDR_SET_0)));
        for n in 0..ENTRIES {
            let mut rgb = [0u8; 6];
            cx.bus().read(base.offset((n * 6) as u64), &mut rgb);
            for (reg, pair) in [DQE_CGC_LUT_R, DQE_CGC_LUT_G, DQE_CGC_LUT_B]
                .into_iter()
                .zip(rgb.as_chunks::<2>().0)
            {
                let dest = reg.at(n / 2, 4);
                let value = u32::from(u16::from_le_bytes([pair[0], pair[1]]));
                let bits = if n % 2 == 0 {
                    value
                } else {
                    self.reg(COLOR, dest) | (value << 16)
                };
                self.set(COLOR, dest, bits);
            }
        }
        self.set(COLOR, DQE_CGC_CON, self.reg(COLOR, DQE_CGC_CON) & !16);
        self.set(TRANSFER, CGC_IRQ, self.reg(TRANSFER, CGC_IRQ) | (1 << 16));
        self.set(TRANSFER, CGC_ENABLE, 0);
    }
}
impl DwordRegs for Display {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.get(o)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        let old = self.get(o);
        if o == histogram::SERVICE {
            self.monitor_call(cx, v);
        } else if o == GLOBAL_CON.offset {
            if v & GLOBAL_CON_SRESET != 0 && self.cfg.stall != Some(Stall::Reset) {
                self.words
                    .retain(|off, _| *off >= CLOCKS && !(CONTROL..SHARED).contains(off));
                self.set(0, GLOBAL_CON, GLOBAL_CON_IDLE_STATUS);
                self.active.fill(Plane::default());
            } else {
                let ro = GLOBAL_CON_RUN_STATUS | GLOBAL_CON_IDLE_STATUS;
                self.set(0, GLOBAL_CON, (v & !ro) | (old & ro));
            }
        } else if o == DECON_INT_PEND.offset || o == DECON_INT_PEND_EXTRA.offset {
            self.words.insert(o, old & !v);
        } else if o == TRANSFER + CGC_IRQ.offset {
            self.words
                .insert(o, (old & !v & 0xffff_0000) | (v & 0xffff));
        } else {
            self.words.insert(o, v);
            if o == SHD_REG_UP_REQ.offset {
                self.request();
            } else if o == TRIG_CON.offset {
                if v & SW_TRIG_EN != 0 {
                    self.latch();
                } else if self.cfg.automatic_te {
                    self.te();
                }
            } else if o == TRANSFER + CGC_ENABLE.offset && v & 1 != 0 {
                self.upload(cx);
            }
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
        self.presence.is_present() && (self.irq())
    }
}
