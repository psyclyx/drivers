//! SDE 13.0 register model with separate shadow and live banks.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hw::{BusAddr, Instant, Mmio, Reg, Window};
use qcom_sde13::{
    Config, Controller, Monitor, Result, Settings, Setup, Writeback,
    regs::{
        CTL, CTL_CESTA_FLUSH, CTL_CESTA_FLUSH_COMPLETE, CTL_FETCH_PIPE_ACTIVE, CTL_FLUSH,
        CTL_INTF_ACTIVE, CTL_LAYER_ACTIVE, CTL_MERGE_3D_ACTIVE, CTL_PIPE_ACTIVE, CTL_PREPARE,
        CTL_START, CTL_SW_RESET, CTL_WB_ACTIVE, HYP, HYP_CTL_CESTA_RESERVE, INTF_FRAME_COUNT,
        INTF_TEAR_TEAR_CHECK_EN, INTF_UNDERRUN_COUNT, INTF0_ACTIVE_HCTL, INTF0_FRAME_COUNT,
        INTF0_MUX, INTF0_TIMING_ENGINE_EN, INTF0_UNDERRUN_COUNT, INTR_CLEAR, INTR_EN, INTR_STATUS,
        INTR2_CLEAR, INTR2_EN, INTR2_STATUS, LM_BLEND0_CONST_ALPHA, LM_BLEND0_FG_SRC_SEL,
        LM_BLEND0_OP, LM_BORDER_COLOR_0, LM_BORDER_COLOR_1, LM_FG_COLOR_FILL_COLOR_0,
        LM_FG_COLOR_FILL_COLOR_1, LM_FG_COLOR_FILL_SIZE, LM_FG_COLOR_FILL_XY, LM_OP_MODE,
        LM_OUT_SIZE, MDSS_HW_VERSION, MERGE, MERGE_3D_MODE, MIXER, PAIR, PIPE, SSPP_CLK_CTRL,
        SSPP_OUT_SIZE, SSPP_OUT_XY, SSPP_SRC_FORMAT, SSPP_SRC_OP_MODE, SSPP_SRC_UNPACK_PATTERN,
        SSPP_SRC_XY, SSPP_SRC_YSTRIDE0, SSPP_SRC0_ADDR, SSPP_UBWC_ERROR_STATUS, STAGE,
        TEAR_INTR_CLEAR, TEAR_INTR_EN, TEAR_INTR_STATUS, UBWC_DEC_HW_VERSION, VBIF_XIN_CLR_ERR,
        VBIF_XIN_HALT_CTRL0, VBIF_XIN_HALT_CTRL1, VBIF_XIN_PND_ERR, VBIF_XIN_SRC_ERR,
        WB_DST_FORMAT, WB_DST_PACK_PATTERN, WB_DST_YSTRIDE0, WB_DST0_ADDR, WB_MUX, WB_OUT_SIZE,
        WB_OUT_XY,
    },
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

mod video;
use video::QSEED3_OP_MODE;

/// How the other blocks name a pipe.
struct Source {
    base: usize,
    /// Bit in the masks of a control path.
    active: u32,
    /// Bus client.
    client: u32,
    /// Mixer input.
    select: u32,
}
const fn source(base: usize, active: u32, client: u32, select: u32) -> Source {
    Source {
        base,
        active,
        client,
        select,
    }
}
impl Source {
    /// A register that the driver lists for DMA0.
    const fn at(&self, r: Reg<u32>) -> usize {
        r.offset - 0x9_8000 + self.base
    }
}
const SOURCES: [Source; 10] = [
    source(0x9_8000, 0, 1, 0),
    source(0xa_1000, 1, 5, 1),
    source(0xa_a000, 2, 9, 2),
    source(0xb_3000, 3, 13, 3),
    source(0xb_c000, 4, 14, 4),
    source(0xc_5000, 5, 15, 5),
    source(0x2_c000, 16, 0, 0x40),
    source(0x3_5000, 17, 4, 0x41),
    source(0x3_e000, 18, 8, 0x42),
    source(0x4_7000, 19, 12, 0x43),
];

/// Simulation-only placement of the bus window.
pub const BUS: usize = 0x30_0000;
/// Split one simulated mapping.
pub fn bind<M: Mmio + Clone>(m: M, cfg: Config) -> Result<Controller<M, Window<M>>> {
    Controller::new(m.clone(), Window::new(m, BUS), cfg)
}

/// Bind the monitor path.
pub fn monitor<M: Mmio + Clone>(m: M, cfg: Settings) -> Result<Monitor<M, Window<M>>> {
    Monitor::new(m.clone(), Window::new(m, BUS), cfg)
}
/// Bind the writeback path.
pub fn writeback<M: Mmio + Clone>(m: M, cfg: Setup) -> Result<Writeback<M, Window<M>>> {
    Writeback::new(m.clone(), Window::new(m, BUS), cfg)
}
/// Time between two blanks of the monitor.
pub const FRAME: core::time::Duration = hw::time::us(16_667);

/// Time a vote client takes.
pub const VOTE: core::time::Duration = hw::time::us(120);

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
    /// Vote clients taking their word.
    Votes,
}

/// One scanout engine.
pub struct Display {
    presence: Presence,
    words: BTreeMap<usize, u32>,
    live: BTreeMap<usize, u32>,
    stall: Option<Stall>,
    late: Vec<usize>,
    /// Live banks of the monitor and of the last written frame.
    others: [BTreeMap<usize, u32>; 2],
    blank: Option<Instant>,
    /// Words that vote clients have not taken: time, path and client.
    votes: Vec<(Instant, usize, u8)>,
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
            others: [BTreeMap::new(), BTreeMap::new()],
            blank: None,
            votes: Vec::new(),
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
        let starved = self.starved(self.active(CTL_FETCH_PIPE_ACTIVE), 0);
        self.set(CTL_START, 0);
        self.set(INTF_FRAME_COUNT, self.reg(INTF_FRAME_COUNT).wrapping_add(1));
        self.raise(true, starved, 0x0e);
    }
    /// A register of path one or two as used by its last frame.
    #[must_use]
    pub fn other(&self, path: usize, r: Reg<u32>) -> u32 {
        self.others[path - 1].get(&r.offset).copied().unwrap_or(0)
    }
    fn starved(&self, fetch: u32, more: u32) -> bool {
        let halted = self.bus(VBIF_XIN_HALT_CTRL0);
        halted & more != 0
            || SOURCES
                .iter()
                .any(|s| fetch >> s.active & 1 != 0 && halted >> s.client & 1 != 0)
    }
    // Blanks that have passed since the last access. The configuration
    // changes at the blank, and a stopped engine reports one more.
    fn advance(&mut self, now: Instant) {
        let (done, rest): (Vec<_>, Vec<_>) = self.votes.drain(..).partition(|v| v.0 <= now);
        self.votes = rest;
        for (_, path, client) in done {
            self.clear(CTL_CESTA_FLUSH_COMPLETE.at(path, CTL), 1 << client);
        }
        while let Some(at) = self.blank
            && at <= now
        {
            let on = self.reg(INTF0_TIMING_ENGINE_EN) & 1 != 0;
            self.blank = on.then_some(at + FRAME);
            if self.stall == Some(Stall::Frame) {
                continue;
            }
            let flush = CTL_FLUSH.at(1, CTL);
            if self.reg(flush) != 0 && self.stall != Some(Stall::Flush) {
                self.others[0] = self.words.clone();
                self.set(flush, 0);
            }
            let starved = on && self.starved(self.other(1, CTL_FETCH_PIPE_ACTIVE.at(1, CTL)), 0);
            self.set(
                INTR_STATUS,
                self.reg(INTR_STATUS) | 1 << 25 | u32::from(starved) << 24,
            );
            for (r, n) in [
                (INTF0_FRAME_COUNT, 1),
                (INTF0_UNDERRUN_COUNT, u32::from(starved)),
            ] {
                self.set(r, self.reg(r).wrapping_add(n));
            }
        }
    }
    // Compose the armed frame into memory.
    fn capture(&mut self, cx: &mut Ctx) {
        let flush = CTL_FLUSH.at(2, CTL);
        if self.stall == Some(Stall::Flush) || self.reg(flush) == 0 {
            return;
        }
        self.others[1] = self.words.clone();
        self.set(flush, 0);
        self.set(CTL_START.at(2, CTL), 0);
        let get = |r: Reg<u32>| self.other(2, r);
        let fetch = get(CTL_FETCH_PIPE_ACTIVE.at(2, CTL));
        if self.stall == Some(Stall::Frame)
            || get(CTL_WB_ACTIVE.at(2, CTL)) != 4
            || get(WB_MUX) != 4
            || self.starved(fetch, 1 << 6)
        {
            return;
        }
        let (format, pack) = (get(WB_DST_FORMAT), get(WB_DST_PACK_PATTERN).to_le_bytes());
        let (extent, origin) = (get(WB_OUT_SIZE), get(WB_OUT_XY));
        // Only linear 32-bit pixels.
        if format >> 9 & 7 != 3 || format >> 31 != 0 {
            return;
        }
        for y in 0..extent >> 16 {
            for x in 0..extent & 0xffff {
                let Some([red, green, blue]) = self.sample_path(cx, 2, x, y) else {
                    continue;
                };
                let parts = [green, blue, red, 0x3ff];
                let pixel = pack.iter().enumerate().fold(0, |v, (i, part)| {
                    let part = parts[usize::from(part & 3)];
                    v | if format & 1 << 21 == 0 {
                        part >> 2 << (8 * i)
                    } else if i == 3 {
                        part >> 8 << 30
                    } else {
                        part << (10 * i)
                    }
                });
                let line = u64::from((origin >> 16) + y) * u64::from(get(WB_DST_YSTRIDE0));
                let at = u64::from(get(WB_DST0_ADDR)) + line + u64::from((origin & 0xffff) + x) * 4;
                cx.write_u32_le(BusAddr(at), pixel);
            }
        }
        self.set(INTR_STATUS, self.reg(INTR_STATUS) | 1 << 4);
    }
    // A client takes the word of a path that may use it.
    fn vote(&mut self, cx: &mut Ctx, path: usize, client: u8) {
        let pending = CTL_CESTA_FLUSH_COMPLETE.at(path, CTL);
        self.set(pending, self.reg(pending) | 1 << client);
        let allowed = self.reg(HYP_CTL_CESTA_RESERVE.at(path, HYP)) >> client & 1 != 0;
        if allowed && self.stall != Some(Stall::Votes) {
            self.votes.push((cx.now() + VOTE, path, client));
        }
    }
    fn clear(&mut self, r: Reg<u32>, bits: u32) {
        self.set(r, self.reg(r) & !bits);
    }
}
impl DwordRegs for Display {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        self.advance(cx.now());
        self.words.get(&o).copied().unwrap_or(0)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        self.advance(cx.now());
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
        if SOURCES.iter().any(|s| o == s.at(SSPP_UBWC_ERROR_STATUS)) && v >> 31 != 0 {
            self.words.insert(o, 0);
            return;
        }
        // Blocks of the panel path. The others have their own flush.
        let fetch = self.reg(CTL_FETCH_PIPE_ACTIVE);
        let shadow = (0x10_4000..0x11_4000).contains(&o)
            || SOURCES
                .iter()
                .any(|s| (s.base..s.base + PIPE).contains(&o) && fetch >> s.active & 1 != 0);
        if shadow && self.reg(CTL_FLUSH) != 0 && self.reg(CTL_START) & 1 != 0 {
            self.late.push(o);
        }
        self.words.insert(o, v);
        for path in 0..3 {
            for client in 0..9u8 {
                if o == CTL_CESTA_FLUSH.at(path, CTL).at(client.into(), 4).offset {
                    self.vote(cx, path, client);
                }
            }
        }
        let control = (1..3).find(|i| (CTL_FLUSH.offset + i * CTL) & !0xfff == o & !0xfff);
        if let Some(i) = control {
            if o == CTL_SW_RESET.at(i, CTL).offset {
                if v == 1 && self.stall != Some(Stall::Reset) {
                    self.words.retain(|&k, _| k & !0xfff != o & !0xfff);
                    self.others[i - 1].clear();
                }
            } else if i == 2 && o == CTL_START.at(2, CTL).offset {
                self.capture(cx);
            }
        } else if o == INTF0_TIMING_ENGINE_EN.offset {
            if v & 1 != 0 && self.blank.is_none() {
                self.blank = Some(cx.now() + FRAME);
            }
        } else if o == CTL_SW_RESET.offset && v == 1 && self.stall != Some(Stall::Reset) {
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
    /// Clocks of pipes that software forces on, as bits of
    /// `CTL_FETCH_PIPE_ACTIVE`.
    #[must_use]
    pub fn forced(&self) -> u32 {
        SOURCES.iter().fold(0, |v, s| {
            v | (self.reg(Reg::new(s.at(SSPP_CLK_CTRL))) & 1) << s.active
        })
    }
    fn sample_pipe(
        cx: &Ctx,
        bank: &BTreeMap<usize, u32>,
        (x, y): (u32, u32),
        source: &Source,
    ) -> Option<[u32; 4]> {
        let get = |r: Reg<u32>| bank.get(&source.at(r)).copied().unwrap_or(0);
        let size = get(SSPP_OUT_SIZE);
        let (mut col, mut row) = region(x, y, get(SSPP_OUT_XY), size)?;
        let (format, mode) = (get(SSPP_SRC_FORMAT), get(SSPP_SRC_OP_MODE));
        if source.active >= 16 && get(QSEED3_OP_MODE) & 1 != 0 {
            return video::sample(cx, &get, (col, row));
        }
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
        self.sample_path(cx, 0, x, y)
    }
    /// The same for one of the three paths.
    #[must_use]
    pub fn sample_path(&self, cx: &Ctx, path: usize, x: u32, y: u32) -> Option<[u32; 3]> {
        let bank = match path {
            0 => &self.live,
            n => &self.others[n - 1],
        };
        let live = |r: Reg<u32>| bank.get(&r.offset).copied().unwrap_or(0);
        let ctl = |r: Reg<u32>| live(r.at(path, CTL));
        let pair = |r: Reg<u32>| live(r.at(path, PAIR));
        // A second mixer of the other paths needs the merger, and the
        // monitor its own input.
        let layers = ctl(CTL_LAYER_ACTIVE) >> (2 * path);
        if path != 0 {
            let merged = ctl(CTL_MERGE_3D_ACTIVE) >> path & 1 != 0
                && live(MERGE_3D_MODE.at(path, MERGE)) == 3;
            if merged != (layers == 3) {
                return None;
            }
        }
        if path == 1 {
            let columns = live(INTF0_ACTIVE_HCTL);
            if live(INTF0_MUX) & 15 != 2 || columns >> 16 < columns & 0xffff {
                return None;
            }
        }
        let width = pair(LM_OUT_SIZE) & 0xffff;
        let side = x.checked_div(width)?;
        let i = side as usize;
        if side > 1 || layers & (1 << side) == 0 || pair(LM_OP_MODE.at(i, MIXER)) >> 31 != side {
            return None;
        }
        let local = x % width;
        region(local, y, 0, pair(LM_OUT_SIZE.at(i, MIXER)))?;
        let lm = |r: Reg<u32>| pair(r.at(i, MIXER));
        let mut dst = color(lm(LM_BORDER_COLOR_0), lm(LM_BORDER_COLOR_1));
        for stage in 0..11 {
            let get = |r: Reg<u32>| pair(r.at(i, MIXER).at(stage, STAGE));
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
            } else {
                let active = ctl(CTL_PIPE_ACTIVE) & ctl(CTL_FETCH_PIPE_ACTIVE);
                // Pipes use panel coordinates.
                SOURCES
                    .iter()
                    .find(|s| s.select == source & 0xff && active >> s.active & 1 != 0)
                    .and_then(|s| Self::sample_pipe(cx, bank, (x, y), s))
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
