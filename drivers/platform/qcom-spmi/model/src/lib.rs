//! V5, v7 and v8 arbiters, independent channel and peripheral interrupt state.
#![forbid(unsafe_code)]
use hw::{Mmio, Window};
use qcom_spmi::{Layout, Tables, Version, Windows, regs, wire::Entry};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use spmi::{Data, Peripheral};
use spmi_model::TargetBus;
use std::collections::BTreeMap;
mod qpnp;
pub use qpnp::Qpnp;

const CNFG: usize = 0x4000;
const MAP: usize = 0x1_0000;
const OWNER: usize = 0x2_0000;
/// Per-bus stride of the cnfg and chnl_owner windows.
const BUS: usize = 0x8000;
/// Per-bus stride of the PIC summary window.
const BUS_INTR: usize = 0x8_0000;
/// PIC summary window in the simulated aperture.
pub const INTR: usize = 0x10_0000;
const OBS: usize = 0x20_0000;
/// Read/write channel and PIC window in the simulated aperture.
pub const RW: usize = 0x40_0000;
const END: usize = RW + 0x0200_0000;

/// Split the model's single sparse aperture.
pub fn windows<M: Mmio>(m: &M) -> Windows<Window<&M>> {
    Windows {
        core: m.window(0),
        cnfg: m.window(CNFG),
        intr: m.window(INTR),
        obsrvr: m.window(OBS),
        chnls: m.window(RW),
        tables: None,
    }
}
/// As [`windows`] for one bus of a v7 or v8 arbiter.
pub fn bus_windows<M: Mmio>(m: &M, bus: u8) -> Windows<Window<&M>> {
    let i = usize::from(bus);
    Windows {
        cnfg: m.window(CNFG + i * 0x1000),
        intr: m.window(INTR + i * BUS_INTR),
        tables: Some(Tables {
            map: m.window(MAP),
            owner: m.window(OWNER + i * BUS),
        }),
        ..windows(m)
    }
}
/// Register map of a v8 arbiter with two buses, for probe audits.
pub fn map_v8() -> hw::RegMap {
    static MAP_V8: std::sync::LazyLock<Vec<hw::regmap::RegInfo>> = std::sync::LazyLock::new(|| {
        let mut out = Vec::new();
        for (base, block) in [
            (0, regs::CORE),
            (MAP, regs::CHNL_MAP),
            (OWNER, regs::CHNL_OWNER),
            (OWNER + BUS, regs::CHNL_OWNER),
            (INTR, regs::INTR_V7),
            (INTR + BUS_INTR, regs::INTR_V7),
        ] {
            out.extend(block.iter().map(|r| hw::regmap::RegInfo {
                offset: r.offset + base,
                ..*r
            }));
        }
        let l = Layout::V8;
        for (base, block, stride) in [
            (OBS, regs::CHANNEL, l.observer),
            (RW, regs::CHANNEL, l.channel),
            (RW, regs::PIC, l.channel),
        ] {
            out.extend(block.iter().map(|r| hw::regmap::RegInfo {
                offset: r.offset + base,
                ..r.array(l.apids.into(), stride)
            }));
        }
        out
    });
    &MAP_V8
}
/// Combined register map at model offsets for probe audits.
pub fn map() -> hw::RegMap {
    static MAP: std::sync::LazyLock<Vec<hw::regmap::RegInfo>> = std::sync::LazyLock::new(|| {
        let mut out = Vec::new();
        for (base, block, count, stride) in [
            (0, regs::CORE, 1, 0),
            (CNFG, regs::CNFG, 1, 0),
            (INTR, regs::INTR, 8, 65536),
            (OBS, regs::CHANNEL, 4096, 128),
            (RW, regs::CHANNEL, 512, 65536),
            (RW, regs::PIC, 512, 65536),
        ] {
            if count > 8 {
                out.extend(block.iter().map(|r| hw::regmap::RegInfo {
                    offset: r.offset + base,
                    ..r.array(count, stride)
                }));
                continue;
            }
            for i in 0..count {
                out.extend(block.iter().map(|r| hw::regmap::RegInfo {
                    offset: r.offset + base + i * stride,
                    ..*r
                }));
            }
        }
        out
    });
    &MAP
}
/// Inject once, on submission.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Report success without forwarding the command to the target.
    Ignore,
    /// Hold the completion until release.
    Stall,
    /// Arbiter access denied.
    Denied,
    /// Protocol failure.
    Failure,
    /// Dropped command.
    Dropped,
}
/// Firmware version and local execution environment.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Reported version register.
    pub version: u32,
    /// Write-side owner.
    pub ee: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x5000_0000,
            ee: 0,
        }
    }
}
/// Sparse registers with one simulated bus for all channels.
pub struct ArbModel {
    cfg: ModelConfig,
    layout: Layout,
    counts: [u16; 4],
    presence: Presence,
    entries: BTreeMap<u16, Entry>,
    regs: BTreeMap<usize, u32>,
    fault: Option<(usize, Fault)>,
    summaries: bool,
    stalled: Option<(usize, u32)>,
    /// Peripheral targets.
    pub bus: TargetBus,
    /// Peripheral targets of the second bus.
    pub secondary: TargetBus,
}
impl ArbModel {
    /// No channels allocated initially.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            // An older version register still needs a register geometry.
            layout: Layout::of(cfg.version).unwrap_or(Layout::V5),
            counts: [512, 0, 0, 0],
            presence: Presence::new(END),
            entries: BTreeMap::new(),
            regs: BTreeMap::new(),
            fault: None,
            summaries: true,
            stalled: None,
            bus: TargetBus::default(),
            secondary: TargetBus::default(),
        }
    }
    /// Split the channel numbers among the buses.
    pub fn with_counts(mut self, counts: [u16; 4]) -> Self {
        self.counts = counts;
        self
    }
    /// First channel of a bus.
    pub fn base(&self, bus: usize) -> u16 {
        self.counts[..bus].iter().sum()
    }
    fn bus_of(&self, apid: u16) -> usize {
        usize::from(self.layout.version != Version::V5 && apid >= self.base(1))
    }
    fn targets(&mut self, apid: u16) -> &mut TargetBus {
        if self.bus_of(apid) == 0 {
            &mut self.bus
        } else {
            &mut self.secondary
        }
    }
    /// Model configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Remove this adapter.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Affect the next command.
    pub fn inject(&mut self, f: Fault) {
        self.inject_after(0, f);
    }
    /// Affect one command after the specified number of submissions.
    pub fn inject_after(&mut self, commands: usize, f: Fault) {
        self.fault = Some((commands, f));
    }
    /// Hold back the PIC summary without suppressing the parent signal.
    pub fn show_summary(&mut self, visible: bool) {
        self.summaries = visible;
    }
    /// Complete a stalled command.
    pub fn release(&mut self) {
        if let Some((addr, status)) = self.stalled.take() {
            self.regs.insert(addr, status);
        }
    }
    /// Configure an APID as firmware would before handoff.
    pub fn assign(&mut self, apid: u16, page: Peripheral, owner: u8, irq: bool) {
        assert!(apid < self.layout.apids && owner < 8);
        self.entries.insert(apid, Entry { page, owner, irq });
        let i = usize::from(apid);
        let bus = self.bus_of(apid);
        let local = i - usize::from(self.base(bus));
        let old = 1 | (u32::from(page.id()) << 8) | (u32::from(irq) << 24);
        let (map, word, table) = match self.layout.version {
            Version::V5 => (
                regs::APID_MAP.at(i, 4).offset,
                old,
                CNFG + regs::OWNERSHIP_TABLE.at(i, 4).offset,
            ),
            Version::V7 => (
                regs::APID_MAP_V7.at(i, 4).offset,
                old,
                CNFG + bus * 0x1000 + regs::OWNER.at(local, 4).offset,
            ),
            Version::V8 => (
                MAP + regs::APID_MAP_V8.at(i, 4).offset,
                u32::from(page.id()) | (u32::from(irq) << 31),
                OWNER + bus * BUS + regs::OWNER.at(local, 4).offset,
            ),
        };
        self.regs.insert(map, word);
        self.regs.insert(table, owner.into());
    }
    fn word(&self, o: usize) -> u32 {
        self.regs.get(&o).copied().unwrap_or(0)
    }
    fn run(&mut self, base: usize, word: u32) -> u32 {
        let reading = base < RW;
        let l = self.layout;
        let apid = if reading {
            ((base - OBS) % l.observer_ee) / l.observer
        } else {
            (base - RW) / l.channel
        };
        let Some(&entry) = self.entries.get(&(apid as u16)) else {
            return 3;
        };
        if word >> 27 != u32::from(reading) {
            return 3;
        }
        if !reading && entry.owner != self.cfg.ee {
            return 5;
        }
        let reg = (word >> 4) as u8;
        let len = (word as usize & 7) + 1;
        let w0 = self.word(base + regs::PMIC_ARB_WDATA0.offset);
        let w1 = self.word(base + regs::PMIC_ARB_WDATA1.offset);
        let mut bytes = (u64::from(w0) | (u64::from(w1) << 32)).to_le_bytes();
        let data = if reading {
            Data::Read(&mut bytes[..len])
        } else {
            Data::Write(&bytes[..len])
        };
        if self
            .targets(apid as u16)
            .execute(entry.page, reg, data)
            .is_err()
        {
            return 3;
        }
        if reading {
            let v = u64::from_le_bytes(bytes);
            self.regs
                .insert(base + regs::PMIC_ARB_RDATA0.offset, v as u32);
            self.regs
                .insert(base + regs::PMIC_ARB_RDATA1.offset, (v >> 32) as u32);
        } else if let Some(index) = regs::qpnp::LATCHED_CLR.checked_sub(reg)
            && let Some(&mask) = bytes[..len].get(usize::from(index))
        {
            // A PIC acknowledgement suppresses the old assertion until its
            // *own* PMIC latch has been cleared. Writes to siblings cannot
            // release it. The writer and interrupt APIDs may differ.
            for (id, target) in &self.entries {
                if target.page == entry.page
                    && target.irq
                    && self.bus_of(*id) == self.bus_of(apid as u16)
                {
                    let addr = RW + usize::from(*id) * l.channel + regs::IRQ_CLEAR.offset;
                    self.regs.entry(addr).and_modify(|v| *v &= !u32::from(mask));
                }
            }
        }
        1
    }
    fn submit(&mut self, base: usize, v: u32) {
        let status = base + regs::PMIC_ARB_STATUS.offset;
        let fault = match self.fault.take() {
            Some((0, f)) => Some(f),
            Some((n, f)) => {
                self.fault = Some((n - 1, f));
                None
            }
            None => None,
        };
        let value = match fault {
            Some(Fault::Ignore) => 1,
            Some(Fault::Denied) => 5,
            Some(Fault::Failure) => 3,
            Some(Fault::Dropped) => 9,
            Some(Fault::Stall) => {
                let result = self.run(base, v);
                self.stalled = Some((status, result));
                0
            }
            None => self.run(base, v),
        };
        self.regs.insert(status, value);
    }
    fn pending(&self, apid: u16) -> u8 {
        let Some(e) = self.entries.get(&apid) else {
            return 0;
        };
        let base = RW + usize::from(apid) * self.layout.channel;
        if !e.irq || e.owner != self.cfg.ee || self.word(base + regs::ACC_ENABLE.offset) & 1 == 0 {
            return 0;
        }
        let bus = if self.bus_of(apid) == 0 {
            &self.bus
        } else {
            &self.secondary
        };
        bus.pending(e.page) & !(self.word(base + regs::IRQ_CLEAR.offset) as u8)
    }
    /// Whether the parent interrupt of one bus is active.
    pub fn bus_asserted(&self, bus: usize) -> bool {
        self.presence.is_present()
            && self
                .entries
                .keys()
                .any(|&id| self.bus_of(id) == bus && self.pending(id) != 0)
    }
    fn status(&self, bus: usize, group: usize) -> u32 {
        let first = usize::from(self.base(bus) / 32);
        let mut bits = 0;
        for &id in self.entries.keys() {
            if self.bus_of(id) == bus
                && usize::from(id / 32) == first + group
                && self.pending(id) != 0
            {
                bits |= 1 << (id % 32);
            }
        }
        bits
    }
}
impl DwordRegs for ArbModel {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o == regs::PMIC_ARB_VERSION.offset {
            return self.cfg.version;
        }
        if self.layout.version != Version::V5 && (4..20).contains(&o) {
            return self.counts[(o - 4) / 4].into();
        }
        for bus in 0..2 {
            let intr = INTR + bus * BUS_INTR + usize::from(self.cfg.ee) * self.layout.summary_ee;
            if (intr..intr + usize::from(self.layout.apids / 8)).contains(&o) {
                return if self.summaries {
                    self.status(bus, (o - intr) / 4)
                } else {
                    0
                };
            }
        }
        if o >= RW && (o - RW) % self.layout.channel == regs::IRQ_STATUS.offset {
            return self.pending(((o - RW) / self.layout.channel) as u16).into();
        }
        self.word(o)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if o < OBS {
            return;
        }
        let (bank, stride) = if o < RW {
            (OBS, self.layout.observer)
        } else {
            (RW, self.layout.channel)
        };
        if (o - bank) % stride == regs::PMIC_ARB_CMD.offset {
            self.submit(o, v);
            // Once a worker reaches the peripheral, sample its latch again.
        } else if o >= RW && (o - bank) % stride == regs::IRQ_CLEAR.offset {
            let pending = self.pending(((o - RW) / stride) as u16);
            self.regs.insert(o, self.word(o) | (v & u32::from(pending)));
        } else {
            self.regs.insert(o, v);
        }
    }
}
impl Device for ArbModel {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        sim::catch_up(self, cx);
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            sim::catch_up(self, cx);
            self.write_dwords(cx, o, w, v);
            // A command may have armed the next alarm.
            sim::catch_up(self, cx);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<hw::Instant> {
        if self.presence.is_present() {
            let now = cx.now();
            let (a, b) = (self.bus.tick(now), self.secondary.tick(now));
            a.into_iter().chain(b).min()
        } else {
            None
        }
    }
    fn irq_asserted(&self) -> bool {
        self.bus_asserted(0) || self.bus_asserted(1)
    }
}
