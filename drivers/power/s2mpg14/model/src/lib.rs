//! Banked PMIC target models and VGPIO interrupt source.
#![forbid(unsafe_code)]
mod clock;
use core::{cell::Cell, time::Duration};
use hw::Instant;
use i2c::{Addr, Client};
use i2c_model::{Indexed, Registers, TargetBus};
use rtc::RtcTime;
use s2mpg14::{
    Chip, Config,
    bank::{GPIO, METER, PM, RTC, TOP},
    calendar,
    irq::{MONITOR, PENDING},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::rc::Rc;
/// Synthetic revision and all supported interrupt sources.
pub const fn config(chip: Chip) -> Config {
    Config {
        chip,
        expected_revision: Some(0x21),
        enabled: chip.sources(),
        timeouts: s2mpg14::Timeouts::LINUX,
    }
}
/// Attach one chip to an independent SPEEDY bus.
pub fn bus(chip: Chip) -> TargetBus {
    let main = chip == Chip::S2mpg14;
    let mut out = TargetBus::new()
        .with(TOP.addr, Indexed::new(Bank::new(TOP, 0, 0)))
        .with(
            PM.addr,
            Indexed::new(Bank::new(
                PM,
                if main { 5 } else { 4 },
                if main { 5 } else { 4 },
            )),
        )
        .with(
            GPIO.addr,
            Indexed::new(Bank::new(
                GPIO,
                if main { 2 } else { 3 },
                if main { 2 } else { 3 },
            )),
        )
        .with(
            METER.addr,
            Indexed::new(Bank::new(METER, if main { 2 } else { 4 }, 4)),
        );
    if main {
        let lines = Rc::new(Cell::new(0));
        bank(&mut out, PM).lines = Some(lines.clone());
        let mut rtc = Bank::new(RTC, 0, 0);
        rtc.lines = Some(lines);
        out.attach(RTC.addr, Indexed::new(rtc));
    }
    out
}
/// Inject raw status, inspect writes, or change device behavior.
pub fn bank(bus: &mut TargetBus, client: Client) -> &mut Bank {
    &mut bus
        .target_mut::<Indexed<Bank>>(client.addr)
        .expect("bank absent")
        .device
}
/// Model register file with read-to-clear, RTC strobes and meter status.
pub struct Bank {
    addr: Addr,
    /// Register values on the bus.
    pub reg: [u8; 256],
    /// All committed writes, in wire order.
    pub writes: Vec<(u8, u8)>,
    /// Suppress completion of ASYNC_RD.
    pub stall: bool,
    /// NACK the next write at this offset.
    pub refuse: Option<u8>,
    /// Acknowledge the next write to this offset without changing it.
    pub ignore: Option<u8>,
    /// Reject changes to this byte without signalling a bus error.
    pub locked: Option<u8>,
    groups: usize,
    mask: usize,
    busy: u8,
    /// Status reads before ASYNC_RD clears. One returns ready on the
    /// first poll. The separate stall flag suppresses completion.
    pub snapshot_reads: u8,
    live: [u8; 0xae - 0x63],
    /// First ADC code and conversion delay for each thermistor.
    /// Use zero as the code to model a channel that never becomes ready.
    pub ntc: [(u16, Duration); 8],
    converting: [Option<Instant>; 8],
    now: Instant,
    clock: Option<(RtcTime, Instant)>,
    alarm: [u8; 14],
    lines: Option<Rc<Cell<u8>>>,
    matches: [Option<i64>; 2],
}
impl Bank {
    fn new(client: Client, groups: usize, mask: usize) -> Self {
        let addr = client.addr;
        let mut reg = [0; 256];
        reg[mask..mask + groups].fill(0xff);
        if addr == TOP.addr {
            reg[0x0b] = 0x21;
            reg[0x0f] = 0xf7;
        }
        if addr == METER.addr {
            reg[0x09] = 0;
            reg[0x0c] = 0x80;
        }
        Self {
            addr,
            reg,
            writes: Vec::new(),
            stall: false,
            refuse: None,
            ignore: None,
            locked: None,
            groups,
            mask,
            busy: 0,
            snapshot_reads: 2,
            live: [0; 0xae - 0x63],
            ntc: [(0x800, Duration::ZERO); 8],
            converting: [None; 8],
            now: Instant::ZERO,
            clock: None,
            alarm: [0; 14],
            lines: None,
            matches: [None; 2],
        }
    }
    /// Committed comparator bytes, independent of the host staging area.
    #[must_use]
    pub fn committed_alarm(&self, slot: calendar::Slot) -> [u8; 7] {
        let index = match slot {
            calendar::Slot::A0 => 0,
            calendar::Slot::A1 => 1,
        };
        self.alarm.as_chunks::<7>().0[index]
    }
    fn strobe(&mut self, edge: u8) {
        if edge & 2 != 0 {
            let bytes = self.reg[6..13].try_into().unwrap();
            self.clock = calendar::decode(bytes).map(|time| (time, self.now));
        }
        if edge & 16 != 0 {
            self.alarm.copy_from_slice(&self.reg[13..27]);
        }
        if edge & (2 | 16) != 0 {
            self.rearm();
        }
        if edge & 1 != 0 {
            if let Some((t, start)) = self.clock {
                let elapsed = self.now.since(start).as_secs();
                let now = RtcTime::from_secs(t.to_secs() + i64::try_from(elapsed).unwrap());
                self.reg[6..13].copy_from_slice(&calendar::encode(now).unwrap_or([0; 7]));
            }
            self.reg[13..27].copy_from_slice(&self.alarm);
        }
    }
    fn tick_ntc(&mut self, now: Instant) -> Option<Instant> {
        if self.addr != METER.addr || self.reg[8] & 1 == 0 {
            return None;
        }
        for (index, ready) in self.converting.iter_mut().enumerate() {
            if ready.is_some_and(|at| now >= at) {
                let offset = 0xd4 + 2 * index;
                self.reg[offset..offset + 2]
                    .copy_from_slice(&(self.ntc[index].0 & 0x0fff).to_le_bytes());
                *ready = None;
            }
        }
        self.converting.iter().flatten().copied().min()
    }
    /// Complete a later S2MPG15 thermistor conversion on an active input.
    /// A programmed warning window latches over- or undertemperature in
    /// METER_INT3 or METER_INT4. This model compares inclusive byte codes
    /// and leaves physical filter timing and shutdown outside the model.
    pub fn thermistor(&mut self, index: u8, raw: u16) -> bool {
        let i = usize::from(index);
        if self.addr != METER.addr
            || self.groups != 4
            || i >= 8
            || self.reg[8] & 1 == 0
            || self.reg[10] & (1 << i) == 0
            || self.converting[i].is_some()
            || !(1..=4095).contains(&raw)
        {
            return false;
        }
        let offset = 0xd4 + 2 * i;
        self.reg[offset..offset + 2].copy_from_slice(&raw.to_le_bytes());
        let cold = self.reg[0x4d + i];
        let hot = self.reg[0x3d + i];
        if cold > hot {
            let code = (raw >> 4) as u8;
            if code <= hot {
                self.reg[2] |= 1 << i;
            }
            if code >= cold {
                self.reg[3] |= 1 << i;
            }
        }
        true
    }
    /// Inject a sum into the next interval. The visible result registers
    /// change only when the driver issues an ASYNC_RD command.
    pub fn sum(&mut self, channel: usize, value: u64) {
        let index = 6 * channel;
        self.live[index..index + 6].copy_from_slice(&value.to_le_bytes()[..6]);
    }
    /// Inject the count for the next interval, including reserved bits.
    pub fn samples(&mut self, value: u32) {
        self.live[72..].copy_from_slice(&value.to_le_bytes()[..3]);
    }
}
impl Registers<1> for Bank {
    fn read(&mut self, r: u8) -> [u8; 1] {
        let i = usize::from(r);
        if self.addr == METER.addr && r == 9 && self.busy != 0 && !self.stall {
            self.busy -= 1;
            if self.busy == 0 {
                self.reg[i] &= !128;
            }
        }
        let mut v = self.reg[i];
        if self.addr == PM.addr
            && let Some(lines) = &self.lines
        {
            match r {
                1 => v |= lines.replace(0),
                0x0b => v |= lines.get() & 6,
                _ => {}
            }
        }
        if i < self.groups {
            self.reg[i] = 0;
        }
        [v]
    }
    fn write(&mut self, r: u8, [v]: [u8; 1]) -> bool {
        if self.refuse == Some(r) {
            self.refuse = None;
            return false;
        }
        if self.locked == Some(r) {
            return true;
        }
        if self.ignore == Some(r) {
            self.ignore = None;
            return true;
        }
        self.writes.push((r, v));
        let i = usize::from(r);
        let old = core::mem::replace(&mut self.reg[i], v);
        if self.addr == RTC.addr && r == 1 {
            self.strobe(v & !old);
        }
        if self.addr == METER.addr {
            if r == 9 && v & 128 != 0 && old & 128 == 0 {
                self.busy = self.snapshot_reads.max(1);
                self.reg[0x63..0xae].copy_from_slice(&self.live);
                self.live.fill(0);
            }
            if r == 10 {
                for (index, ready) in self.converting.iter_mut().enumerate() {
                    let bit = 1 << index;
                    if v & bit == 0 {
                        *ready = None;
                    } else if old & bit == 0 {
                        let offset = 0xd4 + 2 * index;
                        self.reg[offset..offset + 2].fill(0);
                        *ready = Some(self.now + self.ntc[index].1);
                    }
                }
            }
            if r == 12 && v & 64 != 0 {
                self.reg[12] &= !64;
                self.reg[8] &= !1;
                self.reg[0x63..0xae].fill(0);
                self.live.fill(0);
                self.busy = 0;
                self.reg[9] &= !128;
                for (index, ready) in self.converting.iter_mut().enumerate() {
                    if self.reg[10] & (1 << index) != 0 {
                        self.reg[0xd4 + index * 2..0xd6 + index * 2].fill(0);
                        *ready = Some(self.now + self.ntc[index].1);
                    }
                }
            }
        }
        true
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        let next = self.tick_clock(now).or_else(|| self.tick_ntc(now));
        self.now = now;
        next
    }
    fn irq_asserted(&self) -> bool {
        (0..self.groups).any(|n| {
            let extra = if n == 1 { self.rtc_irqs() } else { 0 };
            (self.reg[n] | extra) & !self.reg[n + self.mask] != 0
        })
    }
}
/// Parent interrupt state at handoff.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModelConfig {
    /// Pending interrupt groups, including those owned by other devices.
    pub pending: u32,
    /// VGPIO monitor word with the latched IBI source bytes.
    pub ibi: u32,
}
/// A fault on just one of the two parent mappings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// The IBI receiver becomes inaccessible after a SYSREG interrupt.
    ReceiverGone,
    /// A level source asserts again immediately after acknowledgement.
    Reassert(u32),
}
/// Latched SYSREG parent and VGPIO monitor. Model both mappings in one aperture.
pub struct Parent {
    cfg: ModelConfig,
    fault: Option<Fault>,
    presence: Presence,
    /// Pending W1C bits.
    pub pending: u32,
    /// Four IBI source bytes.
    pub ibi: u32,
}
impl Parent {
    /// Initialize both latches.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            fault: None,
            presence: Presence::new(0x1800),
            pending: cfg.pending,
            ibi: cfg.ibi,
        }
    }
    /// State before the host acknowledged any interrupts.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Set or clear a persistent parent interrupt fault.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Remove both mappings and deassert the parent interrupt.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl DwordRegs for Parent {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o == PENDING.offset {
            self.pending
        } else if o == MONITOR.offset {
            if self.fault == Some(Fault::ReceiverGone) {
                u32::MAX
            } else {
                self.ibi
            }
        } else {
            0
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if o == PENDING.offset {
            self.pending &= !v;
            if let Some(Fault::Reassert(mask)) = self.fault {
                self.pending |= v & mask;
            }
        }
    }
}
impl Device for Parent {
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
        self.presence.is_present() && (self.pending != 0)
    }
}
