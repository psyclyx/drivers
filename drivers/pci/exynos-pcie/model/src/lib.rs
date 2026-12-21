//! Virtual Exynos PCIe root complex with independent port maps. The
//! downstream PCI hierarchy is supplied by [`pci_model::PciModel`].
//! Clock and reset availability depend on the provider votes. The
//! model implements PHY, link, iATU and interrupt side effects.
#![forbid(unsafe_code)]
mod effects;
use core::time::Duration;
use exynos_pcie::{
    Direction, Port, Resource, Windows,
    regs::{dbi as d, elbi as e, udbg as u},
};
use hw::{Instant, Mmio, MsiMsg, Reg, Window, time::us};
use pci::wire::pcie::LinkSpeed;
use pci_model::{FuncId, PciModel, Spec};
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Synthetic ELBI base.
pub const ELBI: usize = 0;
/// Synthetic SoC clock base.
pub const SOC: usize = 0x2000;
/// Synthetic PLL control base.
pub const UDBG: usize = 0x7000;
/// Synthetic PMA base.
pub const PMA: usize = 0x1_4000;
/// Synthetic AXI shareability base.
pub const SYSREG: usize = 0x1_7000;
/// Synthetic PCS base.
pub const PCS: usize = 0x1_9000;
/// Synthetic configuration aperture base.
pub const CONFIG: usize = 0x1_a000;
/// Synthetic instruction assist base.
pub const IA: usize = 0x1_b000;
/// Synthetic DBI base.
pub const DBI: usize = 0x2_0000;
/// End of the synthetic memory map.
pub const END: usize = DBI + 0x38_1000;
const ATU: usize = DBI + 0x30_0000;

/// Independent views of the synthetic address space.
pub fn windows<M: Mmio + Clone>(m: M) -> Windows<Window<M>> {
    Windows {
        elbi: Window::new(m.clone(), ELBI),
        soc: Window::new(m.clone(), SOC),
        udbg: Window::new(m.clone(), UDBG),
        pma: Window::new(m.clone(), PMA),
        sysreg: Window::new(m.clone(), SYSREG),
        dbi: Window::new(m.clone(), DBI),
        pcs: Window::new(m.clone(), PCS),
        config: Window::new(m.clone(), CONFIG),
        ia: Some(Window::new(m, IA)),
    }
}
/// Resource provider driving this port's clocks, PERST# and power.
pub fn resources(s: &Sim<PortModel>) -> impl AsyncFnMut(Resource, bool) -> bool {
    async move |r, on| s.with_device(|m, c| m.resource(c.now(), r, on))
}

/// Configurable timing and physical capability of one port.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Physical lane arrangement.
    pub port: Port,
    /// Bus number of the first downstream bus.
    pub secondary: u8,
    /// Maximum speed supported by the link partner.
    pub speed: LinkSpeed,
    /// Minimum PERST# release-to-training interval.
    pub perst: Duration,
    /// External reference lock and PHY lock time.
    pub calibration: Duration,
    /// Time to reach L0 or complete a directed change.
    pub training: Duration,
    /// Time to respond to a power-management request or an eye trigger.
    pub response: Duration,
    /// Separate wires in addition to the main line.
    pub separate: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            port: Port::Single,
            secondary: 1,
            speed: LinkSpeed::Gt8,
            perst: us(20),
            calibration: us(20),
            training: us(80),
            response: us(3),
            separate: false,
        }
    }
}
/// A removable fault. Resource refusals are one-shot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Reject one vote or release.
    Refuse(Resource, bool),
    /// External reference remains unlocked.
    Reference,
    /// PMA PLL remains unlocked.
    Pll,
    /// Lane clock recovery never locks.
    Cdr,
    /// Receiver offset never completes.
    Offset,
    /// PMA PLL cannot shut down.
    PowerDown,
    /// Eye monitor remains busy.
    Eye,
    /// Header is not a bridge.
    Header,
    /// DBI read-only fields stay protected.
    Protect,
    /// Training fails for the first N attempts.
    Training(u32),
    /// Gen1 only for the first N attempts.
    Downgrade(u32),
    /// Translation region enable does not latch.
    Atu(Direction, u8),
    /// L1 exit times out.
    Exit,
    /// No PME acknowledgement.
    Ack,
    /// No L2 transition.
    L2,
    /// Ignore writes to a single MSI enable, mask or destination
    /// register, offset relative to the DBI base.
    Msi(usize),
    /// Ignore writes to one ELBI interrupt enable register, by offset.
    Interrupt(usize),
    /// Ignore active-low POWER transitions at the requested level.
    PowerReset {
        /// True for the deasserting edge.
        release: bool,
    },
    /// Refuse the final external PLL gate.
    ReferenceGate,
    /// No directed change.
    Change,
}

#[derive(Default)]
struct Timers {
    reference: Option<Instant>,
    phy: Option<Instant>,
    training: Option<Instant>,
    exit: Option<Instant>,
    ack: Option<Instant>,
    l2: Option<Instant>,
    eye: [Option<Instant>; 2],
}
/// Stateful model. The provider's call log and protocol violations survive
/// removal of power. Root-port registers are reset on domain loss.
pub struct PortModel {
    cfg: ModelConfig,
    presence: Presence,
    pci: PciModel,
    regs: BTreeMap<usize, u32>,
    votes: u16,
    transitions: Vec<(Resource, bool)>,
    fault: Option<Fault>,
    errors: usize,
    attempts: u32,
    off_requests: u32,
    perst: Option<Instant>,
    directed: Option<(u8, u8)>,
    timers: Timers,
}
impl PortModel {
    /// Root port with an empty downstream hierarchy.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let pci = PciModel::new(pci_model::ModelConfig {
            root_bus: cfg.secondary,
            ..pci_model::ModelConfig::default()
        });
        let mut model = Self {
            cfg,
            presence: Presence::new(END),
            pci,
            regs: BTreeMap::new(),
            votes: 0,
            transitions: vec![],
            fault: None,
            errors: 0,
            attempts: 0,
            off_requests: 0,
            perst: None,
            directed: None,
            timers: Timers::default(),
        };
        model.reset();
        model
    }
    fn reset(&mut self) {
        self.regs.clear();
        self.timers = Timers::default();
        self.directed = None;
        self.put(UDBG + u::CONTROL.offset, 2);
        self.put(DBI, 0xabcd_16c3);
        self.put(DBI + 4, 0x0010_0000);
        self.put(DBI + 0xc, 1 << 16);
        self.put(DBI + 0x34, 0x40);
        self.put(DBI + 0x40, 0x0003_7001);
        self.put(DBI + 0x70, 0x0042_0010);
        self.put(
            DBI + 0x7c,
            0x0014_0c03 | (u32::from(self.cfg.port.lanes()) << 4),
        );
        self.put(DBI + 0x94, 1 << 11);
        self.put(DBI + 0x9c, 14);
        self.put(DBI + 0x100, hw::pci::ext_cap_header(1, 2, 0x160));
        self.put(DBI + 0x160, hw::pci::ext_cap_header(0x1e, 1, 0));
        self.put(DBI + 0x164, 0x0011_201f);
        self.put(DBI + d::VERSION.offset, 0x3532_302a);
    }
    /// Original model settings.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Add function 0 to the secondary bus.
    pub fn attach(&mut self, spec: Spec) -> FuncId {
        self.pci.add(self.pci.root(), 0, 0, spec)
    }
    /// Create subordinate buses, inspect endpoint changes or inject PCI faults.
    pub fn downstream(&mut self) -> &mut PciModel {
        &mut self.pci
    }
    /// Arm a fault.
    pub fn inject(&mut self, f: Fault) {
        self.fault = Some(f);
    }
    /// Clear fault injection.
    pub fn clear(&mut self) {
        self.fault = None;
    }
    /// Remove the hardware.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Active resource bitmap.
    #[must_use]
    pub const fn votes(&self) -> u16 {
        self.votes
    }
    /// Resource history, including failed calls.
    #[must_use]
    pub fn transitions(&self) -> &[(Resource, bool)] {
        &self.transitions
    }
    /// Protocol violations including MMIO with clocks off and access
    /// outside the reset control while POWER is asserted.
    #[must_use]
    pub const fn violations(&self) -> usize {
        self.errors
    }
    /// Link starts including retries.
    #[must_use]
    pub const fn attempts(&self) -> u32 {
        self.attempts
    }
    /// PME turn-off transmissions.
    #[must_use]
    pub const fn off_requests(&self) -> u32 {
        self.off_requests
    }
    fn held(&self, r: Resource) -> bool {
        self.votes & (1 << r as u8) != 0
    }
    /// Apply a provider request, accepting an already confirmed level
    /// on a retry after an interrupted callback.
    pub fn resource(&mut self, now: Instant, r: Resource, on: bool) -> bool {
        use Resource as R;
        self.transitions.push((r, on));
        if self.fault == Some(Fault::Refuse(r, on)) {
            self.clear();
            return false;
        }
        if self.held(r) == on {
            return true;
        }
        if on {
            let ok = match r {
                R::Domain => true,
                R::Bypass => self.held(R::Domain),
                R::Clocks => self.held(R::Bypass),
                R::Override => self.held(R::PhyClocks),
                R::PerstReleased => {
                    self.held(R::Endpoint) && self.held(R::Override) && self.held(R::Access)
                }
                R::Irq => self.held(R::PerstReleased) && self.link_up(),
                R::Wake => self.held(R::Irq),
                _ => self.held(R::Clocks),
            };
            if !ok {
                self.errors += 1;
                return false;
            }
        }
        self.votes ^= 1 << r as u8;
        if r == R::PerstReleased {
            self.perst = on.then_some(now);
        }
        if r == R::Domain && !on {
            if self.votes != 0 {
                self.errors += 1;
            }
            self.reset();
        }
        true
    }
    fn word(&self, off: usize) -> u32 {
        self.regs.get(&(off & !3)).copied().unwrap_or(0)
    }
    fn put(&mut self, off: usize, value: u32) {
        self.regs.insert(off & !3, value);
    }
    /// Peek without running a bus cycle.
    #[must_use]
    pub fn get<T>(&self, base: usize, reg: Reg<T>) -> u32 {
        let off = base + reg.offset;
        let value = self.word(off) >> ((off & 3) * 8);
        match size_of::<T>() {
            1 => value & 255,
            2 => value & 65535,
            _ => value,
        }
    }
    /// Decode an active unrolled memory region and translate a byte.
    #[must_use]
    pub fn translate(&self, dir: Direction, index: u8, addr: u64) -> Option<u64> {
        let offset = ATU + usize::from(index) * 512 + usize::from(dir == Direction::Inbound) * 256;
        let get = |i| self.word(offset + i);
        if !self.link_up() || get(4) >> 31 == 0 || get(0) & 31 != 0 {
            return None;
        }
        let combine = |lo, hi| u64::from(get(lo)) | (u64::from(get(hi)) << 32);
        let first = combine(8, 12);
        let last = if get(0) & 8192 == 0 {
            combine(16, 12)
        } else {
            combine(16, 32)
        };
        if !(first..=last).contains(&addr) {
            return None;
        }
        combine(20, 24).checked_add(addr - first)
    }
    fn accessible(&mut self, off: usize) -> bool {
        let reset = self
            .regs
            .get(&e::SOFT_RESET.offset)
            .is_some_and(|v| v & 2 == 0);
        if self.held(Resource::Clocks) && (!reset || off == e::SOFT_RESET.offset) {
            true
        } else {
            self.errors += 1;
            false
        }
    }
    fn link_up(&self) -> bool {
        (13..=20).contains(&(self.word(e::STATE.offset) & 63))
    }
    fn cfg_route(&self, off: usize) -> Option<usize> {
        if !self.link_up() || self.word(ATU + 4) >> 31 == 0 {
            return None;
        }
        let kind = self.word(ATU) & 31;
        let target = self.word(ATU + 20);
        let bus = target >> 24;
        let numbers = self.word(DBI + d::BUSES.offset);
        let sec = (numbers >> 8) & 255;
        let last = (numbers >> 16) & 255;
        if bus < sec || bus > last || kind != if bus == sec { 4 } else { 5 } {
            return None;
        }
        Some(((target >> 16) as usize) * 4096 + (off - CONFIG))
    }
    fn pending(&self, bank: usize) -> u32 {
        let base = DBI + 0x828 + bank * 12;
        self.word(base) & !self.word(base + 4) & self.word(base + 8)
    }
    fn msi_edge(&mut self) {
        self.put(8, self.word(8) | (1 << 17));
    }
    /// Deliver a PCIe memory write to the MSI target. Return false for an
    /// unrouted message. A masked message remains pending in its bank.
    pub fn message(&mut self, msg: MsiMsg) -> bool {
        let address = u64::from(self.word(DBI + 0x820)) | (u64::from(self.word(DBI + 0x824)) << 32);
        if !self.link_up()
            || !self.presence.is_present()
            || address != msg.address
            || msg.data >= 256
        {
            return false;
        }
        let bank = msg.data as usize / 32;
        let bit = 1 << (msg.data % 32);
        let off = DBI + 0x830 + bank * 12;
        if self.word(off - 8) & bit == 0 {
            return false;
        }
        self.put(off, self.word(off) | bit);
        if self.pending(bank) & bit != 0 {
            self.msi_edge();
        }
        true
    }
    /// Inject asserted INTx pins as a four-bit mask.
    pub fn intx(&mut self, pins: u8) {
        for i in 0..4 {
            if pins & (1 << i) != 0 {
                self.put(0, self.word(0) | (1 << (14 + i * 2)));
            }
        }
    }
    /// Trigger a completion timeout.
    pub fn timeout(&mut self) {
        self.put(8, self.word(8) | (1 << 24));
    }
    /// Trigger a surprise link loss.
    pub fn link_down(&mut self) {
        self.state(0);
        self.put(4, self.word(4) | (1 << 10));
    }
    /// Put an idle L1-enabled link into L1.
    pub fn enter_l1(&mut self) -> bool {
        if !self.link_up() || self.word(DBI + 0x80) & 2 == 0 {
            return false;
        }
        self.state(20);
        true
    }
}
impl Device for PortModel {
    fn mmio_read(&mut self, c: &mut Ctx, off: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(off, width) {
            return v;
        }
        if !self.accessible(off) {
            return width.mask();
        }
        sim::catch_up(self, c);
        if (CONFIG..IA).contains(&off) {
            if let Some(route) = self.cfg_route(off) {
                return self.pci.mmio_read(c, route, width);
            }
            return width.mask();
        }
        self.read_dwords(c, off, width)
    }
    fn mmio_write(&mut self, c: &mut Ctx, off: usize, width: Width, value: u64) {
        if !self.presence.accepts(off, width) || !self.accessible(off) {
            return;
        }
        sim::catch_up(self, c);
        if (CONFIG..IA).contains(&off) {
            if let Some(route) = self.cfg_route(off) {
                self.pci.mmio_write(c, route, width, value);
            }
        } else {
            self.write_dwords(c, off, width, value);
        }
    }
    fn tick(&mut self, c: &mut Ctx) -> Option<Instant> {
        let next = self.advance(c.now());
        [next, self.pci.tick(c)].into_iter().flatten().min()
    }
    fn irq_asserted(&self) -> bool {
        !self.asserted_vectors().is_empty()
    }
    fn asserted_vectors(&self) -> Vec<u16> {
        let mut active = vec![];
        if self.presence.is_present() && self.held(Resource::Irq) {
            if [0, 4, 8]
                .into_iter()
                .any(|n| self.word(n) & self.word(n + 16) != 0)
            {
                active.push(0);
            }
            if self.cfg.separate {
                for bank in 0..8 {
                    if self.pending(bank) != 0 {
                        active.push(bank as u16 + 1);
                    }
                }
            }
        }
        active
    }
}
