//! Controller, PHY and monitor behind the two register windows.
//!
//! The windows share one address space: the controller at zero, the PHY at
//! [`PHY`]. [`resources`] plays the clock and power owner. The model checks
//! clocks, reset order and that the sink sees what the source announces.
#![forbid(unsafe_code)]
mod sink;
use core::time::Duration;
use dp::{Drive, Lanes, Link, Rate};
use hw::{Instant, Mmio, Reg, Window, time::us};
use qcom_dp::{
    Config, Controller, Levels, Request, Result,
    regs::{
        DP_AUX_CTRL, DP_AUX_DATA, DP_AUX_TRANS_CTRL, DP_CONFIGURATION_CTRL, DP_HW_VERSION,
        DP_INTR_STATUS, DP_INTR_STATUS2, DP_INTR_STATUS3, DP_INTR_STATUS5, DP_INTR_STATUS6,
        DP_MAINLINK_CTRL, DP_MAINLINK_READY, DP_PHY_CFG, DP_PHY_PD_CTL, DP_PHY_REVISION_ID,
        DP_PHY_STATUS, DP_PHY_VCO_DIV, DP_STATE_CTRL, DP_SW_RESET, DP_TOTAL_HOR_VER, DP_TU, PAIR,
        QSERDES_COM_C_READY_STATUS, QSERDES_COM_CMN_STATUS, QSERDES_COM_DEC_START_MODE0,
        QSERDES_COM_DIV_FRAC_START3_MODE0, QSERDES_COM_HSCLK_SEL_1, QSERDES_COM_LOCK_CMP2_MODE0,
        QSERDES_COM_RESETSM_CNTRL, TXN_TRANSCEIVER_BIAS_EN, TXN_TX_DRV_LVL, TXN_TX_EMP_POST1_LVL,
    },
};
use sim::{Ctx, Device, Presence, Sim, SimMmio, Width, regfile::DwordRegs};
pub use sink::{Limits, Monitor, Wire, checksum, display, lanes};

/// Offset of the PHY window.
pub const PHY: usize = 0x4000;
const SIZE: usize = 0x5000;

/// Injected faults.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Refuse this request.
    Refuse(Request),
    /// The PLL does not lock.
    Lock,
    /// AUX never completes.
    Hang,
    /// This many transactions end with these status bits.
    Reply(u32, u32),
    /// The controller never accepts video.
    Video,
    /// The idle pattern is not reported.
    Idle,
    /// The training pattern is not reported.
    Pattern,
}
/// Votes held by the driver.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Held {
    /// Core power.
    pub power: bool,
    /// Memory rail.
    pub rail: bool,
    /// Link clock.
    pub link: Option<Rate>,
    /// Pixel clock in kHz.
    pub pixel: Option<u32>,
}
impl Held {
    /// Nothing is held.
    pub const NONE: Self = Self {
        power: false,
        rail: false,
        link: None,
        pixel: None,
    };
}

/// The simulated board.
pub struct Board {
    presence: Presence,
    regs: Vec<u32>,
    /// Connected sink.
    pub monitor: Monitor,
    /// Clocks and supplies.
    pub held: Held,
    /// Requests in order.
    pub requests: Vec<Request>,
    /// Active faults.
    pub faults: Vec<Fault>,
    /// Rule violations.
    pub errors: Vec<&'static str>,
    /// AUX transactions seen.
    pub transactions: usize,
    fifo: Vec<u8>,
    reply: Vec<u8>,
    position: usize,
    aux: Option<Instant>,
    locked: Option<Instant>,
    lanes_at: Option<Instant>,
    video: Option<Instant>,
    delay: Duration,
}
impl Board {
    /// A board with this monitor.
    #[must_use]
    pub fn new(monitor: Monitor) -> Self {
        let mut s = Self {
            presence: Presence::new(SIZE),
            regs: vec![0; SIZE / 4],
            monitor,
            held: Held::NONE,
            requests: vec![],
            faults: vec![],
            errors: vec![],
            transactions: 0,
            fifo: vec![],
            reply: vec![],
            position: 0,
            aux: None,
            locked: None,
            lanes_at: None,
            video: None,
            delay: us(20),
        };
        s.reset();
        s
    }
    fn reset(&mut self) {
        self.regs.fill(0);
        self.set(DP_HW_VERSION, 0x1008_0000);
        self.set(DP_CONFIGURATION_CTRL, 1 << 10);
        self.phy_set(DP_PHY_REVISION_ID.at(3, 4), 0x80);
        self.aux = None;
        self.locked = None;
        self.lanes_at = None;
        self.video = None;
        self.fifo.clear();
        self.reply.clear();
    }
    /// Controller register.
    #[must_use]
    pub fn get(&self, r: Reg<u32>) -> u32 {
        self.regs[r.offset / 4]
    }
    /// Set a controller register.
    pub fn set(&mut self, r: Reg<u32>, v: u32) {
        self.regs[r.offset / 4] = v;
    }
    /// PHY register.
    #[must_use]
    pub fn phy(&self, r: Reg<u32>) -> u32 {
        self.regs[(PHY + r.offset) / 4]
    }
    /// Set a PHY register.
    pub fn phy_set(&mut self, r: Reg<u32>, v: u32) {
        self.regs[(PHY + r.offset) / 4] = v;
    }
    /// The PHY is past its start sequence and drives its lanes.
    #[must_use]
    pub fn phy_running(&self, now: Instant) -> bool {
        self.phy_ready(now) && self.held.link.is_some()
    }
    /// The PHY loses its state, as in a reset by its other user.
    pub fn phy_lost(&mut self) {
        self.wrong(self.held.link.is_some(), "PHY lost under a running link");
        self.regs[PHY / 4..].fill(0);
        self.phy_set(DP_PHY_REVISION_ID.at(3, 4), 0x80);
        self.locked = None;
        self.lanes_at = None;
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }
    fn wrong(&mut self, bad: bool, what: &'static str) {
        if bad {
            self.errors.push(what);
        }
    }
    /// Rate by the programmed dividers of the PLL.
    fn rate(&self) -> Option<Rate> {
        let set = [
            QSERDES_COM_HSCLK_SEL_1,
            QSERDES_COM_DEC_START_MODE0,
            QSERDES_COM_DIV_FRAC_START3_MODE0,
            QSERDES_COM_LOCK_CMP2_MODE0,
            DP_PHY_VCO_DIV,
        ]
        .map(|r| self.phy(r));
        match set {
            [5, 0x34, 0x0b, 0x04, 1] => Some(Rate::Rbr),
            [3, 0x34, 0x0b, 0x07, 1] => Some(Rate::Hbr),
            [1, 0x46, 0x05, 0x0e, 2] => Some(Rate::Hbr2),
            [0, 0x34, 0x0b, 0x15, 0] => Some(Rate::Hbr3),
            _ => None,
        }
    }
    fn phy_ready(&self, now: Instant) -> bool {
        self.lanes_at.is_some_and(|t| t <= now) && self.phy(DP_PHY_PD_CTL) & 0x60 == 0x60
    }
    /// What the sink sees.
    fn wire(&self, now: Instant) -> Option<Wire> {
        let rate = self.held.link?;
        let on = self.phy_ready(now) && self.get(DP_MAINLINK_CTRL) & 3 == 1;
        // Lane pairs with both, one or no driver.
        let count: u32 = (0..2)
            .map(|i| match self.phy(TXN_TRANSCEIVER_BIAS_EN.at(i, PAIR)) {
                0x3f => 2,
                0x15 => 0,
                0x3e => 1,
                _ => 9,
            })
            .sum();
        let same = |r: Reg<u32>| {
            let v = self.phy(r.at(0, PAIR));
            (v == self.phy(r.at(1, PAIR))).then_some(v as u8)
        };
        let lanes = (self.get(DP_CONFIGURATION_CTRL) >> 4 & 3) as u8 + 1;
        (on && count == u32::from(lanes)).then_some(Wire {
            rate,
            lanes,
            pattern: match self.get(DP_STATE_CTRL) {
                1 => 1,
                2 => 2,
                4 => 3,
                8 => 4,
                _ => 0,
            },
            codes: (same(TXN_TX_DRV_LVL)?, same(TXN_TX_EMP_POST1_LVL)?),
        })
    }
    /// Perform a request of the driver.
    pub fn resource(&mut self, now: Instant, r: Request) -> bool {
        self.requests.push(r);
        if self.has(Fault::Refuse(r)) {
            return false;
        }
        let live = self.presence.is_present();
        let h = self.held;
        match r {
            Request::Power(on) => {
                self.wrong(
                    !on && (h.link.is_some() || h.pixel.is_some()),
                    "clocks outlive power",
                );
                self.held.power = on;
                if on {
                    self.reset();
                }
            }
            Request::Exclusive => self.wrong(!h.power, "PHY reset without power"),
            Request::Rail(on) => {
                self.wrong(!on && h.link.is_some(), "rail dropped under a running link");
                self.held.rail = on;
            }
            Request::Link(rate, on) => {
                if on {
                    self.wrong(!self.phy_ready(now), "link clock before the PHY");
                    self.wrong(self.rate() != Some(rate), "PLL runs at another rate");
                    self.wrong(rate == Rate::Hbr3 && !h.rail, "8.1 Gbit/s on a low rail");
                } else {
                    self.wrong(
                        live && self.get(DP_MAINLINK_CTRL) & 1 != 0,
                        "clock of a live link",
                    );
                }
                self.held.link = on.then_some(rate);
            }
            Request::Pixel(khz, on) => {
                self.wrong(on && h.link.is_none(), "pixel clock without a link");
                self.held.pixel = on.then_some(khz);
            }
        }
        true
    }
    fn complete(&mut self, now: Instant) {
        self.aux = None;
        self.transactions += 1;
        if let Some(Fault::Reply(n, bits)) = self
            .faults
            .iter_mut()
            .find(|f| matches!(f, Fault::Reply(n, _) if *n != 0))
        {
            *n -= 1;
            let bits = *bits;
            let v = self.get(DP_INTR_STATUS);
            self.set(DP_INTR_STATUS, v | bits);
            return;
        }
        let wire = self.wire(now);
        let [head, high, low, len, data @ ..] = self.fifo.as_slice() else {
            self.errors.push("short AUX command");
            return;
        };
        let read = head & 0x10 != 0;
        let address = u32::from(head & 15) << 16 | u32::from(*high) << 8 | u32::from(*low);
        let count = usize::from(*len) + 1;
        let mut data = data.to_vec();
        let whole = if read {
            data.is_empty()
        } else {
            data.len() == count
        };
        data.resize(count, 0);
        self.wrong(!whole || count > 16, "AUX payload length");
        let mut status = 1 << 3;
        if self.get(DP_AUX_TRANS_CTRL) & 1 << 8 == 0 {
            let r = self.monitor.native(read, address, &mut data, wire, codes);
            self.errors.extend(r.err());
        } else if !self.monitor.i2c(read, address, &mut data) {
            status |= 1 << 18;
        }
        self.reply = data;
        let v = self.get(DP_INTR_STATUS);
        self.set(DP_INTR_STATUS, v | status);
    }
    fn advance(&mut self, now: Instant) {
        if self.aux.is_some_and(|t| t <= now) && !self.has(Fault::Hang) {
            self.complete(now);
        }
        let locked = self.locked.is_some_and(|t| t <= now) && !self.has(Fault::Lock);
        self.phy_set(QSERDES_COM_C_READY_STATUS, self.locked.is_some().into());
        self.phy_set(
            QSERDES_COM_CMN_STATUS,
            if locked {
                3
            } else {
                u32::from(self.locked.is_some_and(|t| t <= now))
            },
        );
        let ready = self.phy_ready(now);
        self.phy_set(DP_PHY_STATUS, if ready && locked { 3 } else { 0 });
        let state = self.get(DP_STATE_CTRL);
        let patterns = if self.has(Fault::Pattern) {
            0
        } else {
            (state & 15) << 3
        };
        let running = self.video.is_some_and(|t| t <= now) && !self.has(Fault::Video);
        self.set(DP_MAINLINK_READY, patterns | u32::from(running));
        let mut events = 0;
        if running && state == 1 << 7 {
            events |= 1;
        }
        if state == 1 << 8 && !self.has(Fault::Idle) {
            events |= 1 << 3;
        }
        let v = self.get(DP_INTR_STATUS2);
        self.set(DP_INTR_STATUS2, v | events);
    }
    fn write_phy(&mut self, now: Instant, offset: usize, v: u32) {
        if offset == DP_PHY_PD_CTL.offset && v == 2 {
            self.wrong(self.held.link.is_some(), "PHY off under a running clock");
            self.locked = None;
            self.lanes_at = None;
        }
        if offset == QSERDES_COM_RESETSM_CNTRL.offset && v == 0x20 {
            let ok = self.rate().is_some() && self.phy(DP_PHY_CFG) == 9;
            self.wrong(!ok, "PLL start without setup");
            self.wrong(
                self.phy(DP_PHY_PD_CTL) & 0x65 != 0x65,
                "PLL start without power",
            );
            self.locked = Some(now + self.delay);
        }
        if offset == DP_PHY_CFG.offset {
            self.lanes_at = (v == 0x19).then(|| now + self.delay);
        }
        self.regs[(PHY + offset) / 4] = v;
    }
    fn write_core(&mut self, now: Instant, offset: usize, v: u32) {
        let old = self.regs[offset / 4];
        let is = |r: Reg<u32>| r.offset == offset;
        let mut value = v;
        // Status, acknowledge and enable are neighbors.
        let events = [
            (DP_INTR_STATUS, 0x0924_9248),
            (DP_INTR_STATUS2, 0x1000_0249),
            (DP_INTR_STATUS3, 0x0920_0000),
            (DP_INTR_STATUS5, 9),
            (DP_INTR_STATUS6, 0x133),
        ];
        if let Some((_, status)) = events.into_iter().find(|e| is(e.0)) {
            value = old & status & !(v >> 1) | v & (status << 2);
        } else if is(DP_AUX_DATA) {
            if v & 1 << 31 != 0 {
                self.fifo.clear();
                self.position = 0;
            }
            if v & 1 == 0 {
                self.fifo.push((v >> 8) as u8);
            }
        } else if is(DP_AUX_TRANS_CTRL) {
            if v & 1 << 9 != 0 && old & 1 << 9 == 0 {
                let ok = self.get(DP_AUX_CTRL) & 3 == 1 && self.phy(DP_PHY_PD_CTL) != 2;
                self.wrong(!ok, "AUX is off");
                self.wrong(self.aux.is_some(), "AUX is busy");
                self.aux = Some(now + self.delay);
            }
        } else if is(DP_AUX_CTRL) {
            if v & 2 != 0 {
                self.aux = None;
            }
        } else if is(DP_STATE_CTRL) {
            self.wrong(
                v != 0 && self.held.link.is_none(),
                "link state without a clock",
            );
            self.video = (v == 1 << 7).then(|| now + self.delay);
            if v == 1 << 7 {
                let linked = self.monitor.get(0x204) & 1 != 0 && self.monitor.get(0x102) == 0;
                self.wrong(!linked, "video on an untrained link");
                self.wrong(self.held.pixel.is_none(), "video without a pixel clock");
                let set = self.get(DP_TU) >= 31 && self.get(DP_TOTAL_HOR_VER) != 0;
                self.wrong(!set, "video without a raster");
            }
        } else if is(DP_SW_RESET) && v & 1 != 0 {
            self.wrong(old & 1 != 0, "reset twice");
            self.set(DP_STATE_CTRL, 0);
            self.video = None;
        } else if is(DP_MAINLINK_CTRL) {
            let fec = v & 1 << 12 != 0 && self.monitor.get(0x120) & 1 != 0;
            let seen = fec && !self.monitor.deaf;
            self.monitor.write(0x280, &[u8::from(seen)]);
        }
        self.regs[offset / 4] = value;
    }
}
/// Drive codes of the canoe tables, independent of the driver's lookup.
fn codes(rate: Rate, drive: Drive) -> (u8, u8) {
    let t = if rate >= Rate::Hbr2 {
        Levels::CANOE_HIGH
    } else {
        Levels::CANOE_LOW
    };
    let i = usize::from(drive.swing()) * 4 + usize::from(drive.pre());
    (t.swing[i], t.pre[i])
}
impl DwordRegs for Board {
    fn read_dword(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        self.advance(cx.now());
        if offset == DP_AUX_DATA.offset {
            // Bit 0 was set by the read request. The first word is the
            // reply command.
            let i = self.position;
            self.position += 1;
            return match i.checked_sub(1).and_then(|i| self.reply.get(i)) {
                Some(b) => (i as u32 - 1) << 16 | u32::from(*b) << 8 | 1,
                None => 1,
            };
        }
        self.regs[offset / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, v: u32) {
        let now = cx.now();
        self.advance(now);
        if offset >= PHY {
            self.write_phy(now, offset - PHY, v);
        } else {
            self.write_core(now, offset, v);
        }
    }
}
impl Device for Board {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        if !self.held.power {
            self.errors.push("read without power");
            return 0;
        }
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if self.presence.accepts(offset, width) {
            self.wrong(!self.held.power, "write without power");
            self.write_dwords(cx, offset, width, value);
        }
    }
}
/// Request callback of the simulated board.
pub fn resources(s: &Sim<Board>) -> impl AsyncFnMut(Request) -> bool {
    async move |r| s.with_device(|b, c| b.resource(c.now(), r))
}
/// A link without spread spectrum.
#[must_use]
pub const fn link(rate: Rate, lanes: Lanes) -> Link {
    Link {
        rate,
        lanes,
        enhanced: true,
        spread: false,
        fec: true,
    }
}
/// Split the simulated mapping into the two windows.
pub fn bind<M: Mmio + Clone>(m: M, cfg: Config) -> Result<Controller<M, Window<M>>> {
    Controller::new(m.clone(), Window::new(m, PHY), cfg)
}
/// The mapped simulator.
pub type Map = SimMmio<Board>;
