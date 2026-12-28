//! An ITS with its redistributors. It keeps its tables in the memory the
//! driver gives it, so a wrong address or size shows as a fault.
use core::time::Duration;
use gic_its::Target;
use gic_its::regs::{
    GicrBaser, GicrCtlr, GitsBaser, GitsCbaser, GitsCtlr, TABLES, TYPE_DEVICE, gicr, gits,
};
use gic_its::wire::Command;
use hw::{BusAddr, Instant};
use sim::{Ctx, Device, Presence, Width};
use std::collections::{BTreeSet, HashMap};

/// Offset of the first redistributor. The ITS is at 0.
pub const RD_BASE: usize = 0x4_0000;
/// Bytes from one redistributor to the next.
pub const RD_STRIDE: usize = 0x4_0000;
/// Physical address of the window.
pub const PHYS: u64 = 0x1704_0000;
const VALID: u64 = 1 << 63;
const TYPE_COLLECTION: u64 = 4;

/// What kind of part this is, and what is wrong with it.
#[derive(Debug, Clone, Copy)]
pub struct Parts {
    /// Redistributors.
    pub cpus: usize,
    /// Bits of a device number.
    pub device_bits: u64,
    /// The page size code it accepts in tables.
    pub page: u64,
    /// Two-level device tables.
    pub two_levels: bool,
    /// It snoops caches.
    pub shareable: bool,
    /// `GITS_TYPER.PTA`.
    pub by_address: bool,
    /// Collections kept inside.
    pub inside: u64,
    /// Time for one command.
    pub delay: Duration,
    /// Commands are never read.
    pub stuck: bool,
    /// It never becomes quiescent.
    pub busy: bool,
    /// `GITS_IIDR`.
    pub iidr: u32,
    /// `GICR_TYPER.DirectLPIS`.
    pub direct: bool,
    /// LPIs were on before, and whether they can be turned off.
    pub lpis_on: Option<bool>,
    /// A table register that forgets its address.
    pub forgets: Option<usize>,
}
impl Default for Parts {
    fn default() -> Self {
        Self {
            cpus: 2,
            device_bits: 16,
            page: 2,
            two_levels: true,
            shareable: true,
            by_address: false,
            inside: 0,
            delay: Duration::ZERO,
            stuck: false,
            busy: false,
            iidr: 0x0400_043b,
            direct: true,
            lpis_on: None,
            forgets: None,
        }
    }
}

/// One redistributor.
#[derive(Debug, Default)]
struct Redistributor {
    ctlr: u32,
    prop: u64,
    pend: u64,
    // Copies of properties.
    copies: HashMap<u32, u8>,
    pending: BTreeSet<u32>,
}

/// The device.
#[derive(Debug)]
pub struct ItsModel {
    /// Where it can leave the bus.
    pub presence: Presence,
    /// Its kind and defects.
    pub parts: Parts,
    /// All that the driver did wrong.
    pub faults: Vec<String>,
    /// Commands done.
    pub done: Vec<Command>,
    ctlr: u32,
    cbaser: u64,
    write: u64,
    read: u64,
    basers: [u64; TABLES],
    inside: HashMap<u16, u64>,
    rds: Vec<Redistributor>,
    due: Option<Instant>,
}

struct Mapped {
    entry: u64,
    lpi: u32,
    collection: u16,
}

impl ItsModel {
    /// A part after reset.
    #[must_use]
    pub fn new(parts: Parts) -> Self {
        let kind = |t: u64, bytes: u64| t << 56 | (bytes - 1) << 48;
        let mut basers = [0; TABLES];
        basers[0] = kind(TYPE_DEVICE, 8);
        basers[1] = kind(TYPE_COLLECTION, 8);
        basers[2] = kind(2, 8) | VALID;
        let rds = (0..parts.cpus).map(|_| Redistributor {
            ctlr: u32::from(parts.lpis_on.is_some()),
            ..Redistributor::default()
        });
        Self {
            presence: Presence::new(RD_BASE + parts.cpus * RD_STRIDE),
            rds: rds.collect(),
            parts,
            faults: Vec::new(),
            done: Vec::new(),
            ctlr: 1,
            cbaser: 0,
            write: 0,
            read: 0,
            basers,
            inside: HashMap::new(),
            due: None,
        }
    }
    /// Keep the redistributors of another one, as they have their own power.
    pub fn take_redistributors(&mut self, other: Self) {
        self.rds = other.rds;
    }
    /// How the driver names a redistributor.
    #[must_use]
    pub fn target(cpu: u16) -> Target {
        Target {
            address: PHYS + (RD_BASE + usize::from(cpu) * RD_STRIDE) as u64,
            processor: cpu + 4,
        }
    }
    fn typer(&self) -> u64 {
        let p = &self.parts;
        1 | 7 << 4
            | 15 << 8
            | (p.device_bits - 1) << 13
            | u64::from(p.by_address) << 19
            | p.inside << 24
    }
    fn fault(&mut self, what: impl Into<String>) {
        self.faults.push(what.into());
    }
    fn load(&mut self, cx: &Ctx, at: u64) -> Option<u64> {
        let mut b = [0; 8];
        if cx.try_read(BusAddr(at), &mut b).is_err() {
            self.fault(format!("read of {at:#x}"));
            return None;
        }
        Some(u64::from_le_bytes(b))
    }
    fn store(&mut self, cx: &mut Ctx, at: u64, v: u64) {
        if cx.try_write(BusAddr(at), &v.to_le_bytes()).is_err() {
            self.fault(format!("write of {at:#x}"));
        }
    }
    fn address(v: u64) -> u64 {
        v & 0x0000_ffff_ffff_f000
    }
    // Where the entry of a device or collection is.
    fn entry(&mut self, cx: &Ctx, table: usize, id: u64) -> Option<u64> {
        let v = GitsBaser(self.basers[table]);
        if !v.is_set(GitsBaser::VALID) {
            self.fault(format!("table {table} is off"));
            return None;
        }
        let page = 4096u64 << (2 * v.get(GitsBaser::PAGE_SIZE));
        let bytes = (v.get(GitsBaser::PAGES) + 1) * page;
        let mut base = Self::address(v.0);
        let mut offset = id * 8;
        if v.is_set(GitsBaser::INDIRECT) {
            let first = offset / page * 8;
            if first >= bytes {
                self.fault(format!("number {id:#x} is too large"));
                return None;
            }
            let next = self.load(cx, base + first)?;
            if next & VALID == 0 {
                self.fault(format!("no page for {id:#x}"));
                return None;
            }
            base = Self::address(next);
            offset %= page;
        } else if offset >= bytes {
            self.fault(format!("number {id:#x} is too large"));
            return None;
        }
        Some(base + offset)
    }
    // Which redistributor a target or a collection means.
    fn rd(&mut self, target: u64) -> Option<usize> {
        let found = (0..self.parts.cpus).find(|&cpu| {
            let t = Self::target(cpu as u16);
            if self.parts.by_address {
                t.address == target
            } else {
                u64::from(t.processor) << 16 == target
            }
        });
        if found.is_none() {
            self.fault(format!("no redistributor {target:#x}"));
        }
        found
    }
    fn collection(&mut self, cx: &Ctx, id: u16) -> Option<usize> {
        let v = if u64::from(id) < self.parts.inside {
            self.inside.get(&id).copied().unwrap_or(0)
        } else {
            let at = self.entry(cx, 1, id.into())?;
            self.load(cx, at)?
        };
        if v & VALID == 0 {
            self.fault(format!("collection {id} is not mapped"));
            return None;
        }
        self.rd(v & !VALID)
    }
    fn event_at(&mut self, cx: &Ctx, device: u32, event: u32) -> Option<u64> {
        let at = self.entry(cx, 0, device.into())?;
        let v = self.load(cx, at)?;
        if v & VALID == 0 || u64::from(event) >= 1 << (v & 0x1f) {
            self.fault(format!("no event {event} of device {device:#x}"));
            return None;
        }
        Some((v & 0x000f_ffff_ffff_ff00) + u64::from(event) * 8)
    }
    fn mapped(&mut self, cx: &Ctx, device: u32, event: u32) -> Option<Mapped> {
        let entry = self.event_at(cx, device, event)?;
        let v = self.load(cx, entry)?;
        if v & VALID == 0 {
            self.fault(format!("event {event} of {device:#x} is not mapped"));
            return None;
        }
        Some(Mapped {
            entry,
            lpi: v as u32,
            collection: (v >> 32) as u16,
        })
    }
    fn raise(&mut self, cx: &Ctx, device: u32, event: u32) -> Option<()> {
        let m = self.mapped(cx, device, event)?;
        let rd = self.collection(cx, m.collection)?;
        if self.rds[rd].ctlr & 1 == 0 {
            self.fault(format!("LPIs of redistributor {rd} are off"));
            return None;
        }
        self.properties(cx, rd, m.lpi)?;
        self.rds[rd].pending.insert(m.lpi);
        Some(())
    }
    // The copy a redistributor has of an LPI's properties.
    fn properties(&mut self, cx: &Ctx, rd: usize, lpi: u32) -> Option<u8> {
        if let Some(&v) = self.rds[rd].copies.get(&lpi) {
            return Some(v);
        }
        let prop = GicrBaser(self.rds[rd].prop);
        if u64::from(lpi) >= 2 << prop.get(GicrBaser::IDBITS) {
            self.fault(format!("LPI {lpi} is past the table"));
            return None;
        }
        let mut b = [0];
        let at = Self::address(prop.0) + u64::from(lpi - 8192);
        if cx.try_read(BusAddr(at), &mut b).is_err() {
            self.fault(format!("no properties at {at:#x}"));
            return None;
        }
        self.rds[rd].copies.insert(lpi, b[0]);
        Some(b[0])
    }
    /// A device writes to `GITS_TRANSLATER`.
    pub fn message(&mut self, cx: &mut Ctx, device: u32, event: u32) {
        if self.ctlr & 1 == 0 {
            self.fault("message while off");
        } else {
            self.raise(cx, device, event);
        }
    }
    /// The LPIs a CPU sees: pending and on.
    pub fn pending(&mut self, cx: &mut Ctx, cpu: usize) -> Vec<u32> {
        let all: Vec<u32> = self.rds[cpu].pending.iter().copied().collect();
        all.into_iter()
            .filter(|&lpi| self.properties(cx, cpu, lpi).is_some_and(|v| v & 1 != 0))
            .collect()
    }

    fn run(&mut self, cx: &mut Ctx) -> Option<()> {
        let at = Self::address(self.cbaser) + self.read;
        let mut w = [0; 4];
        for (i, w) in w.iter_mut().enumerate() {
            *w = self.load(cx, at + 8 * i as u64)?;
        }
        let Some(c) = Command::decode(w) else {
            self.fault(format!("command {w:x?}"));
            return None;
        };
        self.done.push(c);
        match c {
            Command::MapDevice {
                device,
                bits,
                itt,
                valid,
            } => {
                let at = self.entry(cx, 0, device.into())?;
                let v = if valid {
                    VALID | itt | u64::from(bits)
                } else {
                    0
                };
                self.store(cx, at, v);
            }
            Command::MapCollection {
                collection,
                target,
                valid,
            } => {
                self.rd(target)?;
                let v = if valid { VALID | target } else { 0 };
                if u64::from(collection) < self.parts.inside {
                    self.inside.insert(collection, v);
                } else {
                    let at = self.entry(cx, 1, collection.into())?;
                    self.store(cx, at, v);
                }
            }
            Command::MapEvent {
                device,
                event,
                lpi,
                collection,
            } => {
                let at = self.event_at(cx, device, event)?;
                self.store(cx, at, VALID | u64::from(collection) << 32 | u64::from(lpi));
            }
            Command::Move {
                device,
                event,
                collection,
            } => {
                let m = self.mapped(cx, device, event)?;
                let from = self.collection(cx, m.collection)?;
                let to = self.collection(cx, collection)?;
                let v = VALID | u64::from(collection) << 32 | u64::from(m.lpi);
                self.store(cx, m.entry, v);
                self.rds[from].copies.remove(&m.lpi);
                if self.rds[from].pending.remove(&m.lpi) {
                    self.rds[to].pending.insert(m.lpi);
                }
            }
            Command::Discard { device, event } => {
                let m = self.mapped(cx, device, event)?;
                let rd = self.collection(cx, m.collection)?;
                self.rds[rd].pending.remove(&m.lpi);
                self.rds[rd].copies.remove(&m.lpi);
                self.store(cx, m.entry, 0);
            }
            Command::Invalidate { device, event } => {
                let m = self.mapped(cx, device, event)?;
                let rd = self.collection(cx, m.collection)?;
                self.rds[rd].copies.remove(&m.lpi);
            }
            Command::InvalidateAll { collection } => {
                let rd = self.collection(cx, collection)?;
                self.rds[rd].copies.clear();
            }
            Command::Trigger { device, event } => self.raise(cx, device, event)?,
            Command::Clear { device, event } => {
                let m = self.mapped(cx, device, event)?;
                let rd = self.collection(cx, m.collection)?;
                self.rds[rd].pending.remove(&m.lpi);
            }
            Command::Sync { target } => {
                self.rd(target)?;
            }
        }
        Some(())
    }
    fn go(&mut self, cx: &mut Ctx) {
        while self.ctlr & 1 != 0 && !self.parts.stuck && self.read != self.write {
            let due = *self.due.get_or_insert(cx.now() + self.parts.delay);
            if cx.now() < due {
                cx.wake_at(due);
                return;
            }
            self.due = None;
            self.run(cx);
            self.read = (self.read + 32) % 0x1_0000;
        }
    }

    fn write_its(&mut self, offset: usize, v: u64) {
        let off = self.ctlr & 1 == 0;
        if offset == gits::CTLR.offset {
            self.ctlr = v as u32 & 1;
        } else if offset == gits::CWRITER.offset {
            self.write = v;
        } else if offset == gits::CBASER.offset {
            if !off {
                self.fault("CBASER written while on");
            }
            let v = GitsCbaser(v);
            self.cbaser = if self.parts.shareable {
                v.0
            } else {
                v.without(GitsCbaser::SHAREABILITY).0
            };
            self.read = 0;
        } else if (gits::BASER.offset..gits::BASER.offset + 8 * TABLES).contains(&offset) {
            let i = (offset - gits::BASER.offset) / 8;
            if !off {
                self.fault(format!("BASER {i} written while on"));
            }
            let fixed = 0x071f_0000_0000_0000;
            let mut b = GitsBaser(v & !fixed | self.basers[i] & fixed);
            if b.get(GitsBaser::TYPE) == 0 {
                return;
            }
            b = b.with(GitsBaser::PAGE_SIZE, self.parts.page);
            if !self.parts.shareable {
                b = b.without(GitsBaser::SHAREABILITY);
            }
            if !self.parts.two_levels || i != 0 {
                b = b.without(GitsBaser::INDIRECT);
            }
            if self.parts.forgets == Some(i) {
                b = b.with(GitsBaser::ADDRESS, 0);
            }
            self.basers[i] = b.0;
        } else {
            self.fault(format!("write to {offset:#x}"));
        }
    }
    fn write_rd(&mut self, cpu: usize, offset: usize, v: u64) {
        let on = self.rds[cpu].ctlr & 1 != 0;
        if offset == gicr::CTLR.offset {
            let stays = on && self.parts.lpis_on == Some(false);
            self.rds[cpu].ctlr = GicrCtlr(v as u32).get(GicrCtlr::ENABLE_LPIS) | u32::from(stays);
        } else if offset == gicr::INVLPIR.offset {
            if !self.parts.direct {
                self.fault("direct invalidation");
            }
            self.rds[cpu].copies.remove(&(v as u32));
        } else if offset == gicr::PROPBASER.offset || offset == gicr::PENDBASER.offset {
            if on {
                self.fault("LPI table written while on");
            }
            let b = GicrBaser(v);
            let b = if self.parts.shareable {
                b
            } else {
                b.without(GicrBaser::SHAREABILITY)
            };
            if offset == gicr::PROPBASER.offset {
                self.rds[cpu].prop = b.0;
            } else {
                self.rds[cpu].pend = b.0;
            }
        } else {
            self.fault(format!("write to redistributor {offset:#x}"));
        }
    }
}

impl Device for ItsModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.go(cx);
        if offset >= RD_BASE {
            let cpu = (offset - RD_BASE) / RD_STRIDE;
            let at = (offset - RD_BASE) % RD_STRIDE;
            let rd = &self.rds[cpu];
            return if at == gicr::CTLR.offset {
                rd.ctlr.into()
            } else if at == gicr::TYPER.offset {
                let number = u64::from(Self::target(cpu as u16).processor);
                1 | u64::from(self.parts.direct) << 3 | number << 8
            } else if at == gicr::PROPBASER.offset {
                rd.prop
            } else if at == gicr::PENDBASER.offset {
                rd.pend
            } else {
                0
            };
        }
        if offset == gits::CTLR.offset {
            let quiet = self.ctlr & 1 == 0 && !self.parts.busy;
            GitsCtlr(self.ctlr)
                .with(GitsCtlr::QUIESCENT, quiet.into())
                .0
                .into()
        } else if offset == gits::IIDR.offset {
            self.parts.iidr.into()
        } else if offset == gits::TYPER.offset {
            self.typer()
        } else if offset == gits::CBASER.offset {
            self.cbaser
        } else if offset == gits::CREADR.offset {
            self.read
        } else if (gits::BASER.offset..gits::BASER.offset + 8 * TABLES).contains(&offset) {
            self.basers[(offset - gits::BASER.offset) / 8]
        } else {
            self.fault(format!("read of {offset:#x}"));
            0
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        if offset >= RD_BASE {
            let at = offset - RD_BASE;
            self.write_rd(at / RD_STRIDE, at % RD_STRIDE, value);
        } else {
            self.write_its(offset, value);
        }
        self.go(cx);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.go(cx);
        self.due
    }
}
