//! Booker CI error register banks behind a simulated secure monitor.
#![forbid(unsafe_code)]
use google_booker::{Config, Domain, Domains, Interrupt, Line, Resource, regs};
use hw::{BusAddr, Reg};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use smccc::{Registers, exynos::Access};
use smccc_model::{COMPLETE, ENTER, Endpoint};
pub use smccc_model::{CONDUIT, Conduit};
use std::collections::BTreeMap;
/// Synthetic physical register space.
pub const BASE: u32 = 0x2000_0000;
/// Fixture containing one of each reporting type plus a requester.
pub const RESOURCES: [Resource; 7] = [
    Resource { id: 4, offset: 0 },
    Resource {
        id: 8,
        offset: 0x1_0000,
    },
    Resource {
        id: 9,
        offset: 0x2_0000,
    },
    Resource {
        id: 10,
        offset: 0x3_0000,
    },
    Resource {
        id: 11,
        offset: 0x4_0000,
    },
    Resource {
        id: 12,
        offset: 0x5_0000,
    },
    Resource {
        id: 8,
        offset: 0x6_0000,
    },
];
/// Both sets of error registers are delegated in the fixture.
pub const CONFIG: Config = Config {
    base: BusAddr(BASE as u64),
    domains: Domains::Both,
};
/// Synthetic hardware identity.
#[derive(Clone, Copy, Debug)]
pub struct Identity {
    /// Offset from configuration base.
    pub offset: u32,
    /// NODE_INFO contents.
    pub info: u64,
}
impl Identity {
    fn slot(self) -> Option<(u32, u64)> {
        let index = match self.info & 65535 {
            6 => 0,
            4 => 1,
            5 => 2,
            7 => 3,
            16 => 5,
            _ => return None,
        };
        Some((index, 1u64.checked_shl(((self.info >> 32) & 65535) as u32)?))
    }
}
/// Model topology and inherited register state.
#[derive(Clone, Debug)]
pub struct ModelConfig {
    /// Physical address of the root.
    pub base: u32,
    /// Hardware node identities.
    pub nodes: Vec<Identity>,
    /// Inherited control values per domain.
    pub control: [u64; 2],
}
impl Default for ModelConfig {
    fn default() -> Self {
        let nodes = RESOURCES
            .iter()
            .zip([(2, 0), (6, 63), (4, 7), (5, 4), (7, 31), (16, 32), (15, 0)])
            .map(|(r, (kind, lid))| Identity {
                offset: r.offset,
                info: kind | (u64::from(r.id) << 16) | (lid << 32),
            })
            .collect();
        Self {
            base: BASE,
            nodes,
            control: [0x4310_0000_0080, 0x1200_0000_0002],
        }
    }
}
/// Register access fault, consumed on matching access.
#[derive(Debug, Clone, Copy)]
pub enum Injection {
    /// Refuse one 32-bit store.
    Deny(u32, i32),
    /// Acknowledge a store without latching.
    Ignore(u32),
    /// Replace a single read lane.
    Read(u32, u32),
}
/// Simulated service and interrupt summary state.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    input: Registers,
    output: Registers,
    fault: Option<Injection>,
    words: BTreeMap<u32, u64>,
    /// All firmware invocations in order.
    pub frames: Vec<Registers>,
    /// Whether all calls respected the register service.
    pub valid: bool,
}
fn summary(irq: Interrupt) -> u32 {
    let bank = if irq.domain == Domain::Secure {
        0x3000
    } else {
        0x3100
    };
    bank + if irq.line == Line::Fault { 0x80 } else { 0 }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Initialize one simulated mesh.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut words = BTreeMap::new();
        for n in &cfg.nodes {
            let base = cfg.base + n.offset;
            words.insert(base, n.info);
            if n.slot().is_some() {
                words.insert(base + regs::ERRCTRL.offset as u32, cfg.control[0]);
                words.insert(base + regs::ERRCTRL.offset as u32 + 256, cfg.control[1]);
            }
        }
        Self {
            presence: Presence::new(8),
            cfg,
            input: [0; 8],
            output: [0; 8],
            fault: None,
            words,
            frames: Vec::new(),
            valid: true,
        }
    }
    /// Firmware configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Fail one lane of a transaction.
    pub fn inject(&mut self, f: Injection) {
        self.fault = Some(f);
    }
    /// Lose the complete monitor conduit.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inspect one 64-bit value.
    #[must_use]
    pub fn word(&self, index: usize, reg: Reg<u64>) -> u64 {
        let address = self.cfg.base + self.cfg.nodes[index].offset + reg.offset as u32;
        self.read(address)
    }
    fn read(&self, addr: u32) -> u64 {
        self.words.get(&addr).copied().unwrap_or(0)
    }
    /// Set a raw global bit including unassigned sources.
    pub fn pending(&mut self, irq: Interrupt, bank: u32, bits: u64) {
        assert!(bank < 6);
        *self
            .words
            .entry(self.cfg.base + summary(irq) + bank * 8)
            .or_default() |= bits;
    }
    /// Latch a record on an enabled node and raise its parent interrupt.
    pub fn signal(
        &mut self,
        index: usize,
        irq: Interrupt,
        status: u64,
        address: u64,
        misc: u64,
    ) -> bool {
        let Some(&n) = self.cfg.nodes.get(index) else {
            return false;
        };
        let Some((bank, bit)) = n.slot() else {
            return false;
        };
        let base = self.cfg.base + n.offset + (summary(irq) & 0xff00);
        if matches!(bank, 1 | 2 | 5) && self.read(base + 8) & 1 == 0 {
            return false;
        }
        self.words.insert(base + 16, status);
        if bank != 0 {
            self.words.insert(base + 24, address);
        }
        self.words
            .insert(base + if bank == 0 { 40 } else { 32 }, misc);
        self.pending(irq, bank, bit);
        true
    }
    fn write(&mut self, node: Identity, off: u32, address: u32, value: u32) -> u32 {
        let shift = (address & 4) * 8;
        let loc = address & !7;
        let prev = self.read(loc);
        if let Some((bank, bit)) = node.slot()
            && (0x3000..0x3200).contains(&off)
        {
            match off & 0xf8 {
                8 if matches!(bank, 1 | 2 | 5) => {
                    self.words.insert(
                        loc,
                        (prev & !(0xffff_ffff << shift)) | (u64::from(value) << shift),
                    );
                    return 0;
                }
                16 => {
                    self.words.insert(loc, prev & !(u64::from(value) << shift));
                    if shift == 0 && value & (1 << 30) != 0 {
                        for offset in [0, 128] {
                            let addr = self.cfg.base + (off & 0xff00) + offset + bank * 8;
                            *self.words.entry(addr).or_default() &= !bit;
                        }
                    }
                    return 0;
                }
                _ => {}
            }
        }
        self.valid = false;
        u32::MAX
    }
    fn execute(&mut self) -> u32 {
        let Some(op) = Access::decode(self.input) else {
            self.valid = false;
            return u32::MAX;
        };
        let [_, addr, action, value, _] = op.args();
        let Some(&n) = self
            .cfg
            .nodes
            .iter()
            .find(|n| self.cfg.base + n.offset == addr & !0x3fff)
        else {
            self.valid = false;
            return u32::MAX;
        };
        match self.fault {
            Some(Injection::Deny(a, s)) if a == addr && action == 1 => {
                self.fault = None;
                return s.cast_unsigned();
            }
            Some(Injection::Ignore(a)) if a == addr && action == 1 => {
                self.fault = None;
                return 0;
            }
            Some(Injection::Read(a, v)) if a == addr && action == 0 => {
                self.fault = None;
                return v;
            }
            _ => {}
        }
        match action {
            0 => (self.read(addr & !7) >> ((addr & 4) * 8)) as u32,
            1 => self.write(n, addr & 0x3fff, addr, value),
            _ => {
                self.valid = false;
                u32::MAX
            }
        }
    }
    fn asserted(&self) -> bool {
        self.words
            .iter()
            .any(|(&addr, &v)| v != 0 && (0x3000..0x3200).contains(&(addr - self.cfg.base)))
    }
}
impl Endpoint for Model {
    fn input(&mut self, frame: Registers) {
        self.input = frame;
    }
    fn output(&self) -> Registers {
        self.output
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        u32::from(o == COMPLETE.offset)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if o == ENTER.offset {
            self.valid &= self.input[0] == u64::from(v);
            self.frames.push(self.input);
            self.output = [0; 8];
            self.output[0] = u64::from(self.execute());
        }
    }
}
impl Device for Model {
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
        self.presence.is_present() && (self.asserted())
    }
}
