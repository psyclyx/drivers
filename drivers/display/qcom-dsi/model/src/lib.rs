//! Register-level DSI host, pattern FIFO, DMA reader and D-PHY model.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod power;
pub mod v7;
use dsi::Flags;
use dsi_model::{TargetBus, Wire};
use hw::{BusAddr, Reg};
use qcom_dsi::regs::{
    ACK_ERR_STATUS, CLK_CFG0, CLK_STATUS, CMD_DMA_SW_TRIGGER, CMD_MDP_SW_TRIGGER,
    COMMAND_MODE_DMA_CTRL, CTRL, CTRL0, DLN0_PHY_ERR, DMA_CMD_LENGTH, DMA_CMD_OFFSET,
    DMA_SCHEDULE_CTRL, DMA_SCHEDULE_CTRL2, FIFO_STATUS, HW_VERSION, INT_CTRL, LANE_CTRL1,
    LANE_CTRL2, LANE_CTRL3, LANE_STATUS0, LANE_STATUS1, PHY_STATUS, PLL_CNTRL,
    PLL_COMMON_STATUS_ONE, PLL_DECIMAL_DIV_START_1, PLL_SYSTEM_MUXES, RDBK_DATA, RDBK_DATA_CTRL,
    SOFT_RESET, STATUS, TIMEOUT_STATUS, TIMING_DB_MODE, TIMING_FLUSH, TPG_CMD_DATA, TPG_CTRL,
    TPG_DMA_FIFO_RESET, TRIG_CTRL, VERSION, VIDEO_MODE_ACTIVE_V, VIDEO_MODE_TOTAL,
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Initial host identity and reset status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Hardware revision word.
    pub hardware: u32,
    /// Controller revision word.
    pub version: u32,
    /// FIFO state after reset.
    pub fifo: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            hardware: 0x2000_0000,
            version: 0x2004_0000,
            fifo: 0x1111_1000,
        }
    }
}
/// Host-side disturbance.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Drop command completion until soft reset.
    Stall,
    /// Override one response with controller-visible bytes.
    Response(Vec<u8>),
    /// Latch an acknowledge error and its interrupt summary.
    Acknowledge(u32),
    /// Release the stall and discard a pending response override.
    Recover,
}
/// Single host with an emulated peripheral bus.
pub struct Host {
    cfg: ModelConfig,
    presence: Presence,
    words: [u32; 256],
    fifo: Vec<u8>,
    running_total: u32,
    running_vertical: u32,
    flush: bool,
    /// Return packet bytes instead of querying the target on the next read.
    pub override_rx: Option<Vec<u8>>,
    /// Devices reached by FIFO and DMA transfers.
    pub link: Wire,
    /// Commands which waited for their lines.
    pub windows: u32,
    /// Lose completion until the next reset.
    pub stall: bool,
}
impl Default for Host {
    fn default() -> Self {
        Self::new(dsi_model::bus())
    }
}
impl Host {
    /// Connect the supplied targets at their configured virtual channels.
    pub fn new(bus: TargetBus) -> Self {
        Self::with_config(bus, ModelConfig::default())
    }
    /// Connect targets to a host with explicit initial settings.
    pub fn with_config(bus: TargetBus, cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            presence: Presence::new(1024),
            words: [0; 256],
            fifo: Vec::new(),
            running_total: 0,
            running_vertical: 0,
            flush: false,
            link: Wire::new(bus),
            stall: false,
            windows: 0,
            override_rx: None,
        };
        m.set(HW_VERSION, cfg.hardware);
        m.set(VERSION, cfg.version);
        m.set(FIFO_STATUS, cfg.fifo);
        m
    }
    /// Original settings.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Lose all settings in a power cycle. The peripherals keep theirs.
    pub fn collapse(&mut self) {
        self.words.fill(0);
        self.set(VERSION, self.cfg.version);
        self.set(HW_VERSION, self.cfg.hardware);
        self.set(FIFO_STATUS, self.cfg.fifo);
        self.fifo.clear();
        self.flush = false;
        self.running_total = 0;
        self.running_vertical = 0;
    }
    /// Apply a command-path or receive fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Stall => self.stall = true,
            Fault::Response(data) => self.override_rx = Some(data),
            Fault::Acknowledge(bits) => self.error(ACK_ERR_STATUS, bits),
            Fault::Recover => {
                self.stall = false;
                self.override_rx = None;
            }
        }
    }
    /// Remove the DSI host window.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inspect a register without side effects.
    pub fn get(&self, r: Reg<u32>) -> u32 {
        self.words[r.offset / 4]
    }
    fn set(&mut self, r: Reg<u32>, v: u32) {
        self.words[r.offset / 4] = v;
    }
    fn latch(&mut self, v: u32) {
        self.set(INT_CTRL, self.get(INT_CTRL) | v);
    }
    /// Raise a video frame if the engine is enabled.
    pub fn vblank(&mut self) {
        if self.get(CTRL) & 3 == 3 {
            if self.flush {
                self.apply_timing();
            }
            self.latch(1 << 16);
        }
    }
    /// Latch a status error with the summary bit.
    pub fn error(&mut self, r: Reg<u32>, v: u32) {
        self.set(r, self.get(r) | v);
        self.latch(1 << 24);
    }
    /// Video timing used by the current scan, after any shadow latch.
    #[must_use]
    pub fn active_total(&self) -> u32 {
        self.running_total
    }

    fn apply_timing(&mut self) {
        self.running_total = self.get(VIDEO_MODE_TOTAL);
        self.running_vertical = self.get(VIDEO_MODE_ACTIVE_V);
        self.flush = false;
        self.set(TIMING_FLUSH, 0);
    }

    fn window(&mut self, bytes: &[u8]) {
        let n = bytes.len().min(16);
        let mut data = [0; 16];
        data[16 - n..].copy_from_slice(&bytes[bytes.len() - n..]);
        for (i, chunk) in data.rchunks_exact(4).enumerate() {
            self.set(
                RDBK_DATA.at(i, 4),
                u32::from_be_bytes(chunk.try_into().unwrap()),
            );
        }
        self.set(RDBK_DATA_CTRL, (bytes.len() as u32) << 16);
    }
    fn command(&mut self, cx: &mut Ctx) -> bool {
        if self.get(CTRL) & 5 != 5 || self.get(COMMAND_MODE_DMA_CTRL) & (1 << 28) == 0 {
            return false;
        }
        let schedule = self.get(DMA_SCHEDULE_CTRL);
        if self.get(CTRL) & 2 != 0 {
            let line = schedule & 0xffff;
            if schedule & (1 << 28) == 0
                || line <= self.running_vertical >> 16
                || line > (self.running_total >> 16) + 1
            {
                return false;
            }
        } else if schedule & (1 << 28) != 0 {
            return false;
        }
        // A window for the start needs both, or the trigger waits forever.
        let windowed = self.get(TRIG_CTRL) & 15 == 0xc;
        let window = self.get(DMA_SCHEDULE_CTRL2);
        if windowed != (window != 0) || windowed && self.get(CTRL) & 2 != 0 {
            return false;
        }
        if windowed {
            self.windows += 1;
        }
        let len = self.get(DMA_CMD_LENGTH) as usize;
        if !(4..=256).contains(&len) || !len.is_multiple_of(4) {
            return false;
        }
        let mut bytes = [0; 256];
        if self.get(TPG_CTRL) == 0x3_0006 {
            if len > 64 || self.fifo.len() != len.next_multiple_of(8) {
                return false;
            }
            bytes[..len].copy_from_slice(&self.fifo[..len]);
        } else {
            let addr = BusAddr(u64::from(self.get(DMA_CMD_OFFSET)));
            cx.bus().read(addr, &mut bytes[..len]);
        }
        let mut rest = &bytes[..len];
        while let Some((&[lo, hi, id, bits], body)) = rest.split_first_chunk::<4>() {
            let count = if bits & 64 != 0 {
                usize::from(u16::from_le_bytes([lo, hi]))
            } else {
                0
            };
            let Some((padded, tail)) = body.split_at_checked(count.next_multiple_of(4)) else {
                return false;
            };
            let flags = Flags {
                lp: self.get(COMMAND_MODE_DMA_CTRL) & (1 << 26) != 0,
                last: bits & 128 != 0,
                ack: bits & 32 != 0,
            };
            if flags.last != tail.is_empty() || (!flags.last && flags.ack) {
                return false;
            }
            let Ok(mut reply) = self.link.packet(id, [lo, hi], &padded[..count], flags) else {
                return false;
            };
            if !reply.is_empty() {
                if !flags.ack {
                    return false;
                }
                if let Some(v) = self.override_rx.take() {
                    reply = v;
                }
                self.window(&reply);
                self.latch(1 << 20);
            }
            rest = tail;
        }
        rest.is_empty()
    }
    fn irq(&self) -> bool {
        let i = self.get(INT_CTRL);
        i & (i >> 1) & 0x5111_5501 != 0
    }
}
impl DwordRegs for Host {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.words[o / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if o == INT_CTRL.offset {
            let mask = 0x5111_5501;
            self.set(
                INT_CTRL,
                (self.get(INT_CTRL) & mask & !v) | (v & (mask << 1)),
            );
        } else if [
            ACK_ERR_STATUS,
            TIMEOUT_STATUS,
            FIFO_STATUS,
            STATUS,
            DLN0_PHY_ERR,
            CLK_STATUS,
        ]
        .iter()
        .any(|r| r.offset == o)
        {
            self.words[o / 4] &= !v;
        } else if o == TIMING_FLUSH.offset && v == 1 {
            if self.get(TIMING_DB_MODE) & 1 == 0 {
                self.apply_timing();
            } else {
                self.set(TIMING_FLUSH, 1);
                self.flush = true;
            }
        } else if o == TPG_CMD_DATA.offset {
            if self.fifo.len() < 64 {
                self.fifo.extend_from_slice(&v.to_le_bytes());
            }
        } else if o == CMD_DMA_SW_TRIGGER.offset && v == 1 {
            if self.stall {
                return;
            }
            if self.command(cx) {
                self.latch(1);
            } else {
                self.error(ACK_ERR_STATUS, 1 << 24);
            }
        } else if o == CMD_MDP_SW_TRIGGER.offset && v == 1 {
            self.latch(0x500);
        } else if o == RDBK_DATA_CTRL.offset && v == 1 {
            self.window(&[]);
        } else {
            self.words[o / 4] = v;
            if o == SOFT_RESET.offset && v == 1 {
                self.stall = false;
                self.flush = false;
                self.running_total = 0;
                self.running_vertical = 0;
                self.fifo.clear();
                self.set(INT_CTRL, 0);
                self.set(FIFO_STATUS, self.cfg.fifo);
                self.set(ACK_ERR_STATUS, 0);
            }
            if o == TPG_DMA_FIFO_RESET.offset && v == 1 {
                self.fifo.clear();
            }
        }
    }
}
impl Device for Host {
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
/// PLL window in the combined PHY model.
pub const PLL_OFFSET: usize = 0x600;
/// Initial PHY conditions, independent of host revision.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhyModelConfig {
    /// Reference supply ready.
    pub ready: bool,
    /// Initial lane stop status.
    pub stop: u8,
    /// Initial ULPS status. A set bit means outside ULPS.
    pub ulps: u8,
}
impl Default for PhyModelConfig {
    fn default() -> Self {
        Self {
            ready: true,
            stop: 31,
            ulps: 31,
        }
    }
}
/// PHY-side disturbance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyFault {
    /// Inhibit PLL lock.
    Unlock,
    /// Ignore lane reset until this many assertions have been lost.
    MissReset(u8),
    /// Ignore the programmable clock divider.
    IgnoreDivider,
    /// Hold a running PLL in the enabled state.
    IgnoreStop,
    /// Suppress lane transitions.
    Stuck,
    /// Change the reference supply.
    Reference(bool),
    /// Allow locking and lane transitions.
    Recover,
}
/// Lane and PLL state for a v3 D-PHY.
pub struct PhyModel {
    cfg: PhyModelConfig,
    presence: Presence,
    words: [u32; 512],
    /// Inhibit PLL lock.
    pub unlocked: bool,
    /// Hold the lane states fixed.
    pub stuck: bool,
    sunk: bool,
    miss: u8,
    ignore_divider: bool,
    ignore_stop: bool,
}
impl Default for PhyModel {
    fn default() -> Self {
        Self::new(PhyModelConfig::default())
    }
}
impl PhyModel {
    /// Create a PHY at the selected power-on state.
    #[must_use]
    pub fn new(cfg: PhyModelConfig) -> Self {
        let mut words = [0; 512];
        words[PHY_STATUS.offset / 4] = u32::from(cfg.ready);
        words[LANE_STATUS0.offset / 4] = u32::from(cfg.ulps);
        words[LANE_STATUS1.offset / 4] = u32::from(cfg.stop);
        Self {
            cfg,
            presence: Presence::new(2048),
            words,
            unlocked: false,
            stuck: false,
            sunk: false,
            miss: 0,
            ignore_divider: false,
            ignore_stop: false,
        }
    }
    /// Have the supply at retention for a while. All registers stay, but the
    /// PLL does not lock until the next [`Self::reset`].
    pub fn sink(&mut self) {
        self.sunk = true;
    }
    /// The reset that the controller's window has for the PHY.
    pub fn reset(&mut self) {
        let old = self.words;
        self.words.fill(0);
        for r in [PHY_STATUS, LANE_STATUS0, LANE_STATUS1] {
            self.words[r.offset / 4] = old[r.offset / 4];
        }
        self.sunk = false;
    }
    /// Original PHY settings.
    #[must_use]
    pub const fn config(&self) -> &PhyModelConfig {
        &self.cfg
    }
    /// Inject or release a PHY fault.
    pub fn inject(&mut self, fault: PhyFault) {
        match fault {
            PhyFault::Unlock => self.unlocked = true,
            PhyFault::Stuck => self.stuck = true,
            PhyFault::Reference(on) => self.ready(on),
            PhyFault::IgnoreDivider => self.ignore_divider = true,
            PhyFault::MissReset(n) => self.miss = n,
            PhyFault::IgnoreStop => self.ignore_stop = true,
            PhyFault::Recover => {
                self.ignore_divider = false;
                self.miss = 0;
                self.ignore_stop = false;
                self.stuck = false;
                self.unlocked = false;
            }
        }
    }
    /// Remove both PHY and PLL register windows.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Change the reference supply.
    pub fn ready(&mut self, on: bool) {
        self.words[PHY_STATUS.offset / 4] = u32::from(on);
    }
    /// Inspect the lane region.
    pub fn get(&self, r: Reg<u32>) -> u32 {
        self.words[r.offset / 4]
    }
    /// Inspect the PLL region.
    pub fn pll(&self, r: Reg<u32>) -> u32 {
        self.words[(PLL_OFFSET + r.offset) / 4]
    }
}
impl DwordRegs for PhyModel {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.words[o / 4]
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if self.ignore_divider && o == CLK_CFG0.offset
            || self.ignore_stop && o == PLL_CNTRL.offset && v == 0
        {
            return;
        }
        // The PLL loses its settings without bias, and takes no others.
        let supplied = self.get(CTRL0) & 32 != 0;
        if o >= PLL_OFFSET && !supplied {
            return;
        }
        self.words[o / 4] = v;
        if o == CTRL0.offset && v & 32 == 0 {
            self.words[PLL_OFFSET / 4..].fill(0);
        }
        if o == LANE_CTRL3.offset && v != 0 && self.miss != 0 {
            self.miss -= 1;
            return;
        }
        if o == PLL_CNTRL.offset {
            let lock = v & 1 != 0
                && !self.unlocked
                && !self.sunk
                && self.pll(PLL_SYSTEM_MUXES) == 0xc0
                && self.pll(PLL_DECIMAL_DIV_START_1) > 0
                && self.get(CTRL0) & 32 != 0;
            self.words[(PLL_OFFSET + PLL_COMMON_STATUS_ONE.offset) / 4] = u32::from(lock);
        }
        if self.stuck {
            return;
        }
        if o == LANE_CTRL1.offset {
            self.words[LANE_STATUS0.offset / 4] &= !v;
            self.words[LANE_STATUS1.offset / 4] &= !v;
        }
        if o == LANE_CTRL2.offset || o == LANE_CTRL3.offset {
            self.words[LANE_STATUS0.offset / 4] |= v;
            self.words[LANE_STATUS1.offset / 4] |= v;
        }
    }
}
impl Device for PhyModel {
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
        false
    }
}
