//! Independent state changes scheduled by register side effects.
use super::{ATU, DBI, Fault, IA, PCS, PMA, Port, PortModel, UDBG};
use exynos_pcie::{Direction, Resource};
use hw::Instant;
use sim::{Ctx, regfile::DwordRegs};

fn fired(timer: &mut Option<Instant>, now: Instant) -> bool {
    if timer.is_some_and(|at| at <= now) {
        *timer = None;
        true
    } else {
        false
    }
}
impl PortModel {
    pub(super) fn state(&mut self, code: u32) {
        self.put(0x2c8, code);
        if self.word(0xc00) & 1 != 0 {
            for i in (1..32).rev() {
                self.put(0xc0c + i * 4, self.word(0xc08 + i * 4));
            }
            self.put(0xc0c, code << 16);
        }
    }
    fn begin_training(&mut self, now: Instant) {
        self.attempts += 1;
        let last = usize::from(self.cfg.port.lanes() - 1) * 4096;
        let ready = self.perst.is_some_and(|t| now.since(t) >= self.cfg.perst)
            && self.word(PMA + last + 0x140c) & 128 != 0
            && self.word(PMA + last + 0x15c0) & 16 != 0
            && self.word(0x80) == 4
            && self.word(0x74) == 1
            && self.word(DBI + 4) & 6 == 6
            && self.word(DBI + 0x710) & 32 != 0;
        if !ready {
            self.errors += 1;
            return;
        }
        self.state(2);
        if !matches!(self.fault,Some(Fault::Training(n)) if self.attempts<=n) {
            self.timers.training = Some(now + self.cfg.training);
        }
    }
    fn ready(&mut self) {
        let (target, width) = self.directed.take().unwrap_or_else(|| {
            (
                (self.word(DBI + 0xa0) & 15) as u8,
                ((self.word(DBI + 0x80c) >> 8) & 31) as u8,
            )
        });
        let speed = if matches!(self.fault,Some(Fault::Downgrade(n)) if self.attempts<=n) {
            1
        } else {
            target.min(self.cfg.speed.code())
        };
        let lanes = width.min(self.cfg.port.lanes());
        let negotiated = u32::from(speed) | (u32::from(lanes) << 4) | 0x3000;
        self.put(
            DBI + 0x80,
            (self.word(DBI + 0x80) & 65535) | (negotiated << 16),
        );
        self.state(17);
    }
    fn change(&mut self, now: Instant, speed: bool, value: u32) {
        let current = self.word(DBI + 0x80) >> 16;
        self.directed = Some(if speed {
            (
                (self.word(DBI + 0xa0) & 15) as u8,
                ((current >> 4) & 63) as u8,
            )
        } else {
            ((current & 15) as u8, (value & 63) as u8)
        });
        self.state(13);
        self.put(DBI + 0x80, self.word(DBI + 0x80) | (1 << 27));
        if self.fault != Some(Fault::Change) {
            self.timers.training = Some(now + self.cfg.training);
        }
    }
    fn next(&self) -> Option<Instant> {
        let t = &self.timers;
        [
            t.reference,
            t.phy,
            t.training,
            t.exit,
            t.ack,
            t.l2,
            t.eye[0],
            t.eye[1],
        ]
        .into_iter()
        .flatten()
        .min()
    }
    pub(super) fn advance(&mut self, now: Instant) -> Option<Instant> {
        if fired(&mut self.timers.reference, now) && self.fault != Some(Fault::Reference) {
            match self.cfg.port {
                Port::Single => self.put(UDBG + 0xc734, 4),
                Port::Dual => self.put(UDBG + 0xc704, 8),
            }
        }
        if fired(&mut self.timers.phy, now) {
            for lane in 0..usize::from(self.cfg.port.lanes()) {
                let base = PMA + lane * 4096;
                if self.fault != Some(Fault::Pll) {
                    self.put(base + 0xa80, 1);
                }
                if self.fault != Some(Fault::Cdr) {
                    self.put(base + 0x15c0, 16);
                }
                if self.fault != Some(Fault::Offset) {
                    self.put(base + 0x140c, 128);
                }
            }
            self.put(PMA + 0x260, 4);
        }
        if fired(&mut self.timers.training, now) {
            self.ready();
        }
        if fired(&mut self.timers.exit, now) {
            self.state(17);
        }
        if fired(&mut self.timers.ack, now) {
            self.put(0, self.word(0) | (1 << 29));
        }
        if fired(&mut self.timers.l2, now) {
            self.state(21);
        }
        for lane in 0..2 {
            if fired(&mut self.timers.eye[lane], now) {
                let base = PMA + 4096 * lane;
                let phase = self.word(base + 0x1558).abs_diff(64);
                let vref = self.word(base + 0x1550).abs_diff(128);
                let errors = (phase.saturating_mul(2).saturating_add(vref))
                    .saturating_sub(92)
                    .saturating_mul(100)
                    .min(16383);
                self.put(base + 0x1564, errors >> 8);
                self.put(base + 0x1560, errors & 255);
                self.put(base + 0x140c, self.word(base + 0x140c) | 1);
            }
        }
        self.next()
    }
    fn reset_phy(&mut self, now: Instant, release: bool) {
        if release {
            let complete = (0..usize::from(self.cfg.port.lanes()))
                .all(|lane| self.word(PMA + lane * 4096 + 0x1ca4) == 0x81);
            if complete
                && self.word(PMA + 0x514) == 0x5b
                && self.word(PCS + 0x190) == 0x100b_0604
                && self.word(0x1404) == 1
                && self.word(0x1408) == 1
                && self.held(Resource::PhyClocks)
            {
                self.timers.phy = Some(now + self.cfg.calibration);
            }
        } else {
            self.timers.phy = None;
            for lane in 0..2 {
                for off in [0xa80, 0x15c0, 0x140c] {
                    self.put(PMA + lane * 4096 + off, 0);
                }
            }
        }
    }
    fn analog(&mut self, now: Instant, off: usize, value: u32) {
        if off == UDBG + 0xc700 {
            if value & 2 == 0 && (self.cfg.port == Port::Dual || value & 1 != 0) {
                self.timers.reference = Some(now + self.cfg.calibration);
            } else {
                self.timers.reference = None;
                self.put(UDBG + 0xc734, 0);
                self.put(UDBG + 0xc704, 0);
            }
        } else if off == PMA + 0x0c && value == 0xa {
            self.put(
                PMA + 0x260,
                if self.fault == Some(Fault::PowerDown) {
                    4
                } else {
                    0
                },
            );
        } else if off == PMA + 0x1050 || off == PMA + 0x2050 {
            let lane = usize::from(off == PMA + 0x2050);
            let done = PMA + lane * 4096 + 0x140c;
            self.put(done, self.word(done) & !1);
            self.timers.eye[lane] =
                (value == 3 && self.fault != Some(Fault::Eye)).then_some(now + self.cfg.response);
        }
    }
    fn application(&mut self, now: Instant, off: usize, old: u32, value: u32) {
        match off {
            0 | 4 | 8 => self.put(off, old & !value),
            0x1400 => self.reset_phy(now, value == 1),
            0x54 => {
                if value & 1 == 0 {
                    self.timers.training = None;
                    self.timers.exit = None;
                    self.timers.ack = None;
                    self.timers.l2 = None;
                    self.state(0);
                    self.put(DBI + 0x80, self.word(DBI + 0x80) & 65535);
                } else {
                    self.begin_training(now);
                }
            }
            0x3bc
                if value & 1 == 0
                    && self.word(0x6c) == 1
                    && self.word(0x2c8) == 20
                    && self.fault != Some(Fault::Exit) =>
            {
                self.timers.exit = Some(now + self.cfg.response);
            }
            0x118 if value == 1 => {
                self.off_requests += 1;
                if self.word(0x6c) != 1 || self.word(0x3bc) & 1 != 0 {
                    self.errors += 1;
                }
                if self.fault != Some(Fault::Ack) {
                    self.timers.ack = Some(now + self.cfg.response);
                }
            }
            0x118 if old == 1 && self.word(0) & (1 << 29) != 0 && self.fault != Some(Fault::L2) => {
                self.timers.l2 = Some(now + self.cfg.response);
            }
            0xc00 if value & 2 != 0 => {
                self.put(off, value & !2);
                for i in 0..32 {
                    self.put(0xc0c + 4 * i, 0);
                }
            }
            _ => {}
        }
    }
    fn dbi(&mut self, now: Instant, off: usize, old: u32, value: u32) {
        if off >= ATU {
            if let Some(Fault::Atu(dir, index)) = self.fault {
                let region =
                    usize::from(index) * 512 + usize::from(dir == Direction::Inbound) * 256;
                if off == ATU + region + 4 {
                    self.put(off, 0);
                }
            }
            return;
        }
        let protected = self.word(DBI + 0x8bc) & 1 == 0 || self.fault == Some(Fault::Protect);
        match off - DBI {
            0 | 8 | 0xc | 0x10 | 0x14 | 0x38 | 0x7c if protected => self.put(off, old),
            0x24 => self.put(off, (value & 0xfff0_fff0) | 0x0001_0001),
            0x04 | 0x80 => self.put(off, (old & 0xffff_0000) | (value & 65535)),
            0x80c if self.link_up() && value & (1 << 17) != 0 && old & (1 << 17) == 0 => {
                self.change(now, true, value);
            }
            0x8c0 if self.link_up() && value & 64 != 0 && old & 64 == 0 => {
                self.change(now, false, value);
            }
            0x828..0x888 => {
                let idx = off - DBI - 0x828;
                if idx % 12 == 8 {
                    self.put(off, old & !value);
                }
                if idx % 12 == 4 && old & !value != 0 && self.pending(idx / 12) != 0 {
                    self.msi_edge();
                }
            }
            _ => {}
        }
    }
}
impl DwordRegs for PortModel {
    fn read_dword(&mut self, _cx: &mut Ctx, off: usize) -> u32 {
        if off == DBI + 0xc && self.fault == Some(Fault::Header) {
            return 0;
        }
        self.word(off)
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, value: u32) {
        if off == 0x3a4
            && self.fault
                == Some(Fault::PowerReset {
                    release: value & 2 != 0,
                })
        {
            return;
        }
        if off == UDBG + 0xc700
            && self.fault == Some(Fault::ReferenceGate)
            && match self.cfg.port {
                Port::Single => value & 1 == 0,
                Port::Dual => value & 2 != 0,
            }
        {
            return;
        }
        if matches!(off, 0x10 | 0x14 | 0x18) && self.fault == Some(Fault::Interrupt(off)) {
            return;
        }
        if off >= DBI && self.fault == Some(Fault::Msi(off - DBI)) {
            return;
        }
        let old = self.word(off);
        self.put(off, value);
        if off >= DBI {
            self.dbi(cx.now(), off, old, value);
        } else if off < 0x2000 {
            self.application(cx.now(), off, old, value);
        } else if off < IA {
            self.analog(cx.now(), off, value);
        }
        if let Some(t) = self.next() {
            cx.wake_at(t);
        }
    }
}
