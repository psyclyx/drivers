//! Exynos display channel with shadow activation, interrupt and DMA behavior.
#![forbid(unsafe_code)]
use exynos_dpp::{
    Channel, Config, Controller, Path, Registers, Result,
    regs::{
        DPP_COM_CFG_ERROR_STATUS, DPP_COM_IRQ_CON, DPP_COM_IRQ_MASK, DPP_COM_IRQ_STATUS,
        DPP_COM_SCL_CTRL, DPP_COM_SCL_SCALED_IMG_SIZE, DPP_COM_SWRST_CON, IDMA_AFBC_EN,
        IDMA_FRAME_DONE_IRQ, IDMA_OP_STATUS, IDMA_SBWC_EN, IDMA_SFR_UPDATE_FORCE, IDMA_SRESET,
        RDMA_BASEADDR_P0, RDMA_ENABLE, RDMA_IMG_SIZE, RDMA_IN_CTRL_0, RDMA_IRQ, RDMA_MST_SECURITY,
        RDMA_SRC_OFFSET, RDMA_SRC_WIDTH,
    },
};
use fb::Format;
use hw::{BusAddr, Mmio, Reg, Window};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use smccc::Registers as Frame;
use smccc_model::{COMPLETE, Conduit, Endpoint};

/// DPP window.
pub const CORE: usize = 0x1000;
/// Line memory window.
pub const SRAM: usize = 0x2000;
/// HDR common window.
pub const COMMON: usize = 0x3000;
/// HDR window.
pub const COLOR: usize = 0x4000;
/// Coefficient banks.
pub const FILTER: usize = 0x5000;
/// Simulated SMC interface.
pub const SERVICE: usize = 0x9000;
const SIZE: usize = SERVICE + 8;
/// Provide a monitor that drives the selected RDMA master.
pub fn monitor<M: Mmio>(s: &sim::Sim<Engine>, m: M) -> Conduit<'_, Window<M>, Engine> {
    Conduit::new(s, Window::new(m, SERVICE))
}
/// Bind the resources corresponding to the requested channel.
pub fn bind<M: Mmio + Clone>(m: M, cfg: Config) -> Result<Controller<Window<M>>> {
    let w = |base| Window::new(m.clone(), base);
    let path = match cfg.channel {
        Channel::Corner => Path::Corner,
        Channel::Writeback => Path::Writeback(w(CORE)),
        _ => Path::Read {
            dpp: w(CORE),
            coef: w(FILTER),
            sram: w(SRAM),
            common: w(COMMON),
            hdr: w(COLOR),
        },
    };
    Controller::new(Registers { dma: w(0), path }, cfg)
}
/// Suppress an engine transition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stall {
    /// DMA reset.
    Dma,
    /// Core reset.
    Core,
    /// End of frame.
    Frame,
    /// Secure service rejects mode requests.
    Refuse,
    /// Secure service acknowledges without changing the master.
    Security,
}

/// Model fault controls.
#[derive(Clone, Copy, Default, Debug)]
pub struct ModelConfig {
    /// Hold the selected event pending.
    pub stall: Option<Stall>,
}
/// One set of channel registers.
pub struct Engine {
    presence: Presence,
    cfg: ModelConfig,
    words: Vec<u32>,
    active: Vec<u32>,
    /// Protection requests.
    pub calls: Vec<Frame>,
    reply: Frame,
}
impl Default for Engine {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Engine {
    /// Powered, idle channel.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut words = vec![0; SIZE / 4];
        words[CORE / 4] = 0x0702_0000;
        words[RDMA_MST_SECURITY.offset / 4] = 1;
        Self {
            presence: Presence::new(SIZE),
            cfg,
            calls: Vec::new(),
            reply: [0; 8],
            words,
            active: vec![0; (CORE + 0x100) / 4],
        }
    }
    /// Current fault switches.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject or clear a persistent stall.
    pub fn inject(&mut self, stall: Option<Stall>) {
        self.cfg.stall = stall;
    }
    /// Simulate surprise removal.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inspect one shadow register.
    #[must_use]
    pub fn reg(&self, base: usize, r: Reg<u32>) -> u32 {
        self.words[(base + r.offset) / 4]
    }
    /// Assert raw interrupt bits on either engine.
    pub fn raise(&mut self, dma: u32, core: u32, detail: u32) {
        self.words[RDMA_IRQ.offset / 4] |= dma & 0xffff_0000;
        self.words[(CORE + DPP_COM_IRQ_STATUS.offset) / 4] |= core & 3;
        self.words[(CORE + DPP_COM_CFG_ERROR_STATUS.offset) / 4] = detail;
    }
    /// Latch programmed DMA and DPP registers on a mixer trigger.
    pub fn trigger(&mut self) {
        if !self.presence.is_present() {
            return;
        }
        let len = self.active.len();
        self.active.copy_from_slice(&self.words[..len]);
        self.words[RDMA_ENABLE.offset / 4] |= IDMA_OP_STATUS;
        if self.reg(0, RDMA_IMG_SIZE) == 0 {
            self.raise(1 << 21, 2, 1);
        }
    }
    /// Simulate the end of the transfer.
    pub fn complete(&mut self) {
        if self.cfg.stall == Some(Stall::Frame) || self.reg(0, RDMA_ENABLE) & IDMA_OP_STATUS == 0 {
            return;
        }
        self.words[RDMA_ENABLE.offset / 4] &= !IDMA_OP_STATUS;
        self.raise(
            IDMA_FRAME_DONE_IRQ,
            u32::from(self.reg(CORE, DPP_COM_IRQ_CON) != 0),
            0,
        );
    }
    fn irq(&self) -> bool {
        let dma = self.reg(0, RDMA_IRQ);
        let core = self.reg(CORE, DPP_COM_IRQ_STATUS);
        dma & 1 != 0 && ((dma >> 16) & !(dma >> 1) & 0x1fff) != 0
            || self.reg(CORE, DPP_COM_IRQ_CON) & 1 != 0
                && core & !self.reg(CORE, DPP_COM_IRQ_MASK) != 0
    }
    fn active(&self, base: usize, r: Reg<u32>) -> u32 {
        self.active[(base + r.offset) / 4]
    }
    fn pixel_address(&self, x: u32, y: u32) -> Option<(BusAddr, Format)> {
        let ctrl = self.active(0, RDMA_IN_CTRL_0);
        if ctrl & (IDMA_AFBC_EN | IDMA_SBWC_EN) != 0 {
            return None;
        }
        let format = match (ctrl >> 8) & 63 {
            0 => Format::Bgra8888,
            1 => Format::Rgba8888,
            2 => Format::Abgr8888,
            3 => Format::Argb8888,
            4 => Format::Bgrx8888,
            5 => Format::Rgbx8888,
            6 => Format::Xbgr8888,
            7 => Format::Xrgb8888,
            8 => Format::Bgr565,
            9 => Format::Rgb565,
            18 => Format::Abgr2101010,
            19 => Format::Argb2101010,
            _ => return None,
        };
        let src = self.active(0, RDMA_IMG_SIZE);
        let (w, h) = (src & 0xffff, src >> 16);
        let dst = if self.active(CORE, DPP_COM_SCL_CTRL) & 1 == 0 {
            src
        } else {
            self.active(CORE, DPP_COM_SCL_SCALED_IMG_SIZE)
        };
        let (dw, dh) = (dst & 0xffff, dst >> 16);
        if x >= dw || y >= dh || w == 0 || h == 0 {
            return None;
        }
        let ox = if ctrl & 0x10 == 0 {
            x * w / dw
        } else {
            w - 1 - x * w / dw
        };
        let oy = if ctrl & 0x20 == 0 {
            y * h / dh
        } else {
            h - 1 - y * h / dh
        };
        let offset = self.active(0, RDMA_SRC_OFFSET);
        let addr = u64::from(self.active(0, RDMA_BASEADDR_P0));
        let line = u64::from(oy + (offset >> 16)) * u64::from(self.active(0, RDMA_SRC_WIDTH));
        let pos = line + u64::from(ox + (offset & 0xffff));
        Some((BusAddr(addr + pos * format.cpp() as u64), format))
    }
    /// Fetch one linear RGB sample from DMA, using nearest-neighbor scaling.
    /// Returns a straight ARGB8888 word, preserving eight-bit pixel alpha.
    pub fn sample(&self, cx: &mut Ctx, x: u32, y: u32) -> Option<u32> {
        let (addr, format) = self.pixel_address(x, y)?;
        let mut bytes = [0; 4];
        cx.bus().read(addr, &mut bytes[..format.cpp()]);
        let raw = u32::from_le_bytes(bytes);
        let rgb = format.unpack(raw)?.to_xrgb8888() & 0xff_ffff;
        let alpha = format.info().alpha;
        let a = if alpha.len == 0 {
            255
        } else {
            ((raw & alpha.mask()) >> alpha.offset) * 255 / ((1 << alpha.len) - 1)
        };
        Some(rgb | (a << 24))
    }
    /// Store a native packed word at one WDMA destination coordinate.
    pub fn store(&self, cx: &mut Ctx, x: u32, y: u32, pixel: u32) -> bool {
        if let Some((addr, format)) = self.pixel_address(x, y) {
            cx.bus().write(addr, &pixel.to_le_bytes()[..format.cpp()]);
            true
        } else {
            false
        }
    }
}
impl Endpoint for Engine {
    fn input(&mut self, r: Frame) {
        self.calls.push(r);
        self.words[(SERVICE + COMPLETE.offset) / 4] = 0;
    }
    fn output(&self) -> Frame {
        self.reply
    }
}
impl DwordRegs for Engine {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.words[o / 4]
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        let old = self.words[o / 4];
        if o == SERVICE {
            self.reply = [0; 8];
            match self.calls.last().copied() {
                Some([0x8200_2010, 0, 3..=9 | 25..=31, enable @ 0..=1, 0, 0, 0, 0])
                    if v == 0x8200_2010 =>
                {
                    match self.cfg.stall {
                        Some(Stall::Refuse) => self.reply[0] = 0xffff_fffd,
                        Some(Stall::Security) => {}
                        _ => self.words[RDMA_MST_SECURITY.offset / 4] = 1 - enable as u32,
                    }
                }
                _ => self.reply[0] = u64::MAX,
            }
            self.words[(SERVICE + COMPLETE.offset) / 4] = 1;
        } else if o == RDMA_MST_SECURITY.offset {
            // Firmware-owned.
        } else if o == RDMA_IRQ.offset {
            self.words[o / 4] = (old & !v & 0xffff_0000) | (v & 0xffff);
        } else if o == CORE + DPP_COM_IRQ_STATUS.offset {
            self.words[o / 4] = old & !v;
        } else if o == RDMA_ENABLE.offset
            && v & IDMA_SRESET != 0
            && self.cfg.stall != Some(Stall::Dma)
        {
            let security = self.words[RDMA_MST_SECURITY.offset / 4];
            self.words[..CORE / 4].fill(0);
            self.words[RDMA_MST_SECURITY.offset / 4] = security;
        } else if o == CORE + DPP_COM_SWRST_CON.offset
            && v & 1 != 0
            && self.cfg.stall != Some(Stall::Core)
        {
            self.words[CORE / 4 + 1..SRAM / 4].fill(0);
        } else {
            self.words[o / 4] = v;
            if o == RDMA_ENABLE.offset && v & IDMA_SFR_UPDATE_FORCE != 0 {
                self.words[o / 4] &= !IDMA_SFR_UPDATE_FORCE;
                self.trigger();
            }
        }
    }
}
impl Device for Engine {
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
