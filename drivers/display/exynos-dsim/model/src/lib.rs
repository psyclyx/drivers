//! DSIM MMIO model with four windows and real DSI targets.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use dsi::{Flags, ty};
use dsi_model::{TargetBus, Wire};
use exynos_dsim::{
    Config, Controller, Result,
    regs::{
        CLK_CTRL, CMD_CONFIG, CMD_LPDT, CONFIG, DPHY_STATUS, ESCMODE, FIFOCTRL, GNR_CON0,
        GO_ENABLE, GO_READY, HS_READY, INTMSK, INTSRC, LINK_STATUS0, PAYLOAD, PH_EMPTY, PHY_ENABLE,
        PHY_READY, PKTHDR, PL_EMPTY, PLL_CON, PLL_EN, PLL_STAT0, RX_DONE, RX_EMPTY, RXFIFO,
        STOP_CLK, SWRST, TX_HS, ULPS_CLK, ULPS_DATA, ULPS_ENTER, ULPS_LEAVE, VERSION,
    },
};
use hw::{Mmio, Reg, Window};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::VecDeque;
/// D-PHY data and PLL window in this model.
pub const PHY: usize = 0x400;
/// Shared analog bias.
pub const ANALOG: usize = 0xb00;
/// Display reset block.
pub const SYS: usize = 0xc00;
/// Register map for a trace collected from the combined model aperture.
pub fn map() -> hw::RegMap {
    use exynos_dsim::regs::{BIAS, DPHY, DSIM, SYSREG};
    static MAP: std::sync::LazyLock<Vec<hw::RegInfo>> = std::sync::LazyLock::new(|| {
        [(0, DSIM), (PHY, DPHY), (ANALOG, BIAS), (SYS, SYSREG)]
            .into_iter()
            .flat_map(|(base, regs)| {
                regs.iter().map(move |r| hw::RegInfo {
                    offset: base + r.offset,
                    ..*r
                })
            })
            .collect()
    });
    &MAP
}

/// Attach four windows to one shared model.
pub fn bind<M: Mmio + Clone>(m: M, cfg: Config) -> Result<Controller<Window<M>>> {
    Controller::new(
        Window::new(m.clone(), 0),
        Window::new(m.clone(), PHY),
        Window::new(m.clone(), ANALOG),
        Window::new(m, SYS),
        cfg,
    )
}
/// Suppress a modeled hardware event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stall {
    /// Reset release.
    Reset,
    /// Lock.
    Pll,
    /// Lane ready.
    Lane,
    /// HS ready.
    Clock,
    /// FIFO drain.
    Tx,
    /// Read completion.
    Rx,
    /// ULPS entry.
    Ulps,
    /// Video engine idle.
    Idle,
}

/// Initial link identification and event behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// VERSION as observed before any handoff.
    pub version: u32,
    /// Event class suppressed at power-on.
    pub stall: Option<Stall>,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x0209_0100,
            stall: None,
        }
    }
}
/// One instance, including FIFO, PHY and IRQ state.
pub struct Host {
    cfg: ModelConfig,
    presence: Presence,
    words: Box<[u32; 832]>,
    payload: Vec<u8>,
    packets: Vec<(u32, Vec<u8>)>,
    rx: VecDeque<u32>,
    /// Addressable panels and wire log.
    pub link: Wire,
    /// Suppress one class of event.
    pub stall: Option<Stall>,
    /// Override an entire BTA response with hardware-decoded FIFO words.
    pub next_rx: Option<Vec<u32>>,
}
impl Default for Host {
    fn default() -> Self {
        Self::new(dsi_model::bus())
    }
}
impl Host {
    /// Attach caller-selected targets.
    pub fn new(bus: TargetBus) -> Self {
        Self::with_config(bus, ModelConfig::default())
    }
    /// Attach caller-selected targets with custom power-on settings.
    pub fn with_config(bus: TargetBus, cfg: ModelConfig) -> Self {
        let mut host = Self {
            cfg,
            presence: Presence::new(0xd00),
            words: Box::new([0; 832]),
            payload: vec![],
            packets: vec![],
            rx: VecDeque::new(),
            link: Wire::new(bus),
            stall: cfg.stall,
            next_rx: None,
        };
        host.set(VERSION, cfg.version);
        host.set(INTMSK, u32::MAX);
        host.set(DPHY_STATUS, STOP_CLK);
        host
    }
    /// Original power-on settings.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Suppress one event class or resume normal operation.
    pub fn inject(&mut self, stall: Option<Stall>) {
        self.stall = stall;
    }
    /// Read link state.
    pub fn reg(&self, r: Reg<u32>) -> u32 {
        self.words[r.offset / 4]
    }
    /// Read a PHY word.
    pub fn phy(&self, r: Reg<u32>) -> u32 {
        self.words[(PHY + r.offset) / 4]
    }
    /// Override a link register for firmware handoff or fault injection.
    pub fn set(&mut self, r: Reg<u32>, value: u32) {
        self.words[r.offset / 4] = value;
    }
    /// Set a pending interrupt.
    pub fn raise(&mut self, bits: u32) {
        self.set(INTSRC, self.reg(INTSRC) | bits);
    }
    /// Surprise removal.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn reset(&mut self, full: bool) {
        self.payload.clear();
        self.packets.clear();
        self.rx.clear();
        if full {
            let ulps = self.reg(DPHY_STATUS) & (ULPS_DATA | ULPS_CLK);
            self.words[1..0x300 / 4].fill(0);
            self.set(DPHY_STATUS, STOP_CLK | ulps);
            self.set(INTMSK, u32::MAX);
        }
        self.set(CMD_CONFIG, self.reg(CMD_CONFIG) & !(GO_READY | GO_ENABLE));
        self.set(INTSRC, 1 << 30);
        self.set(SWRST, 0);
    }
    fn fifo(&self) -> u32 {
        let payload = self.packets.iter().map(|(_, p)| p.len()).sum::<usize>() + self.payload.len();
        let mut word = (self.packets.len() as u32) << 16;
        if self.rx.is_empty() {
            word |= RX_EMPTY;
        }
        if self.packets.is_empty() {
            word |= PH_EMPTY;
        }
        if payload == 0 {
            word |= PL_EMPTY;
        }
        word
    }
    fn phy_write(&mut self, offset: usize, value: u32) {
        let idx = (PHY + offset) / 4;
        self.words[idx] = value;
        if offset == PLL_CON.offset {
            let lock = value & PLL_EN != 0 && self.stall != Some(Stall::Pll);
            self.words[(PHY + PLL_STAT0.offset) / 4] = u32::from(lock);
            if lock {
                self.raise(1 << 31);
            }
        }
        if (0..5).any(|i| offset == GNR_CON0.at(i, 0x100).offset) {
            self.words[idx] = value & !PHY_READY;
            if value & PHY_ENABLE != 0
                && self.phy(PLL_STAT0) & 1 != 0
                && self.stall != Some(Stall::Lane)
            {
                self.words[idx] |= PHY_READY;
            }
        }
    }
    fn drain(&mut self) {
        if self.stall == Some(Stall::Tx) {
            return;
        }
        let packets = core::mem::take(&mut self.packets);
        let total = packets.len();
        for (i, (word, mut b)) in packets.into_iter().enumerate() {
            let [di, lo, hi, flags] = word.to_le_bytes();
            let bta = flags & 1 != 0;
            if !b.is_empty() {
                b.truncate(usize::from(u16::from_le_bytes([lo, hi])));
            }
            let read = matches!(di & 63, ty::DCS_READ | ty::READ_0 | ty::READ_1 | ty::READ_2);
            let opts = Flags {
                lp: self.reg(ESCMODE) & CMD_LPDT != 0,
                ack: bta && !read,
                last: i + 1 == total,
            };
            let reply = self.link.packet(di, [lo, hi], &b, opts);
            if bta && self.stall != Some(Stall::Rx) {
                if let Some(words) = self.next_rx.take() {
                    self.rx.extend(words);
                } else if let Ok(bytes) = reply {
                    if bytes.is_empty() {
                        self.rx.push_back(u32::from((di & 0xc0) | 2));
                    } else {
                        let n = if bytes.len() > 4 {
                            bytes.len() - 2
                        } else {
                            bytes.len()
                        };
                        for chunk in bytes[..n].chunks(4) {
                            let mut word = [0; 4];
                            word[..chunk.len()].copy_from_slice(chunk);
                            self.rx.push_back(u32::from_le_bytes(word));
                        }
                    }
                } else {
                    self.raise(1 << 20);
                }
                self.raise(RX_DONE);
            } else if reply.is_err() {
                self.raise(1 << 22);
            }
        }
        self.raise(3 << 28);
    }
}
impl DwordRegs for Host {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o == FIFOCTRL.offset {
            self.fifo()
        } else if o == RXFIFO.offset {
            self.rx.pop_front().unwrap_or(0)
        } else if o == LINK_STATUS0.offset && self.stall == Some(Stall::Idle) {
            1 << 24
        } else {
            self.words[o / 4]
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if (PHY..ANALOG).contains(&o) {
            self.phy_write(o - PHY, v);
            return;
        }
        if o == INTSRC.offset {
            self.words[o / 4] &= !v;
            return;
        }
        self.words[o / 4] = v;
        if o == SWRST.offset && v & 0x101 != 0 && self.stall != Some(Stall::Reset) {
            self.reset(v & 1 != 0);
        } else if o == CLK_CTRL.offset {
            let mut status = self.reg(DPHY_STATUS) & !(HS_READY | STOP_CLK);
            if v & TX_HS == 0 {
                status |= STOP_CLK;
            } else if self.stall != Some(Stall::Clock) && self.phy(PLL_STAT0) & 1 != 0 {
                status |= HS_READY;
            }
            self.set(DPHY_STATUS, status);
        } else if o == ESCMODE.offset && self.stall != Some(Stall::Ulps) {
            let mut status = self.reg(DPHY_STATUS);
            if v & ULPS_LEAVE != 0 {
                status &= !(ULPS_DATA | ULPS_CLK);
            } else if v & ULPS_ENTER != 0 {
                status |= ULPS_CLK | ((self.reg(CONFIG) & 0x1e) << 3);
            }
            self.set(DPHY_STATUS, status);
        } else if o == PAYLOAD.offset {
            self.payload.extend(v.to_le_bytes());
        } else if o == PKTHDR.offset {
            self.packets.push((v, core::mem::take(&mut self.payload)));
            if self.reg(CMD_CONFIG) & GO_ENABLE == 0 {
                self.drain();
            }
        } else if o == CMD_CONFIG.offset && v & GO_READY != 0 {
            self.drain();
            self.set(CMD_CONFIG, v & !GO_READY);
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
        self.presence.is_present() && (self.reg(INTSRC) & !self.reg(INTMSK) != 0)
    }
}
