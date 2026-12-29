//! # halos-pci-model
//!
//! A software PCI Express hierarchy behind an ECAM window, for testing
//! `halos-pci`. Functions are described with [`Spec`] (an image plus
//! write and write-one-to-clear masks, QEMU-style) and attached to buses;
//! a bridge's secondary bus appears at whatever bus number software
//! programs into it, configuration requests are routed by the bridges'
//! secondary/subordinate registers exactly as hardware does, and a PCIe
//! downstream port forwards only while its link is up.
//!
//! Behaviour beyond plain registers, written from the PCIe spec:
//!
//! * BAR/ROM/window sizing and bus numbers fall out of the masks;
//! * FLR (`DEVCTL.BCR_FLR`) and D3hot→D0 reset a function to its image;
//!   after FLR it does not answer (all ones, or a `0x0001` vendor id with
//!   [`ModelConfig::rrs_visible`]) for [`ModelConfig::flr_ms`];
//! * `BUS_RESET` resets everything below a bridge;
//! * `LNKCTL.RL` sets `LT` for [`ModelConfig::retrain_ms`];
//! * a hotplug slot: card presence (`PDS`/`PDC`), power (`SLTCTL.PCC`), the
//!   link coming up [`ModelConfig::link_up_ms`] after power and card,
//!   `DLLSC`, `CC` [`ModelConfig::command_ms`] after every `SLTCTL` write,
//!   the attention button and power faults;
//! * AER: an injected error sets the function's status and the root
//!   port's root status/source id; an uncorrectable fatal error below a
//!   port with DPC enabled triggers containment, which takes the link down
//!   until software clears the trigger;
//! * [`Device::irq_asserted`] reports a root port's AER, DPC or slot
//!   interrupt when enabled.
//!
//! The model is ticked before every access (`sim::catch_up`) so time
//! is evaluated lazily at the access.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

pub mod spec;

use hw::Instant;
use hw::time::ms;
use pci::regs::{
    PCI_BRIDGE_CONTROL, PCI_BRIDGE_CTL_BUS_RESET, PCI_ERR_CAP, PCI_ERR_COR_STATUS,
    PCI_ERR_ROOT_COMMAND, PCI_ERR_ROOT_COR_RCV, PCI_ERR_ROOT_ERR_SRC, PCI_ERR_ROOT_FATAL_RCV,
    PCI_ERR_ROOT_FIRST_FATAL, PCI_ERR_ROOT_MULTI_COR_RCV, PCI_ERR_ROOT_MULTI_UNCOR_RCV,
    PCI_ERR_ROOT_NONFATAL_RCV, PCI_ERR_ROOT_STATUS, PCI_ERR_ROOT_UNCOR_RCV, PCI_ERR_UNCOR_STATUS,
    PCI_EXP_DEVCTL, PCI_EXP_DEVCTL_BCR_FLR, PCI_EXP_DPC_CAP, PCI_EXP_DPC_CAP_RP_EXT,
    PCI_EXP_DPC_CTL, PCI_EXP_DPC_CTL_EN_FATAL, PCI_EXP_DPC_CTL_INT_EN, PCI_EXP_DPC_RP_BUSY,
    PCI_EXP_DPC_SOURCE_ID, PCI_EXP_DPC_STATUS, PCI_EXP_DPC_STATUS_INTERRUPT,
    PCI_EXP_DPC_STATUS_TRIGGER, PCI_EXP_FLAGS, PCI_EXP_FLAGS_SLOT, PCI_EXP_LNKCTL,
    PCI_EXP_LNKCTL_LD, PCI_EXP_LNKCTL_RL, PCI_EXP_LNKSTA, PCI_EXP_LNKSTA_DLLLA,
    PCI_EXP_LNKSTA_LABS, PCI_EXP_LNKSTA_LBMS, PCI_EXP_LNKSTA_LT, PCI_EXP_LNKSTA_SLC,
    PCI_EXP_SLTCTL, PCI_EXP_SLTCTL_HPIE, PCI_EXP_SLTCTL_PCC, PCI_EXP_SLTSTA, PCI_EXP_SLTSTA_ABP,
    PCI_EXP_SLTSTA_CC, PCI_EXP_SLTSTA_DLLSC, PCI_EXP_SLTSTA_PDC, PCI_EXP_SLTSTA_PDS,
    PCI_EXP_SLTSTA_PFD, PCI_PM_CAP_D1, PCI_PM_CAP_D2, PCI_PM_CTRL, PCI_PM_CTRL_NO_SOFT_RESET,
    PCI_PM_PMC, PCI_SECONDARY_BUS, PCI_SUBORDINATE_BUS,
};
use pci::wire::pcie::PortType;
use sim::pci::ConfigBytes;
use sim::{Ctx, Device, Presence, Width};

pub use spec::{CapMap, Spec};

/// A function in the model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FuncId(pub usize);
/// A bus in the model (not its number: that is whatever software programs).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct BusId(pub usize);

/// Timing and visibility knobs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Buses the ECAM window covers (its length is `buses << 20`).
    pub ecam_buses: u16,
    /// The root bus number.
    pub root_bus: u8,
    /// How long a function stays unresponsive after FLR.
    pub flr_ms: u64,
    /// How long a link takes to come up once it may.
    pub link_up_ms: u64,
    /// How long `LT` stays set after `LNKCTL.RL`.
    pub retrain_ms: u64,
    /// How long after an `SLTCTL` write `CC` is set.
    pub command_ms: u64,
    /// How long a root port with DPC RP extensions stays `RP_BUSY`.
    pub dpc_busy_ms: u64,
    /// A not-ready function answers the vendor id with `0x0001`
    /// (Configuration RRS Software Visibility) instead of all ones.
    pub rrs_visible: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            ecam_buses: 256,
            root_bus: 0,
            flr_ms: 20,
            link_up_ms: 20,
            retrain_ms: 2,
            command_ms: 1,
            dpc_busy_ms: 5,
            rrs_visible: false,
        }
    }
}

/// Something the test makes happen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// A card is pushed into the slot of port `0` (`PDS`, `PDC`).
    Insert(FuncId),
    /// The card in the slot of port `0` is pulled (surprise removal).
    Remove(FuncId),
    /// The slot's attention button is pressed (`ABP`).
    AttentionButton(FuncId),
    /// The slot reports a power fault (`PFD`).
    PowerFault(FuncId),
    /// The slot never completes commands (`CC` stays clear).
    CommandHang(FuncId),
    /// The link below port `0` never finishes training (`LT` stays set).
    TrainingStuck(FuncId),
    /// An error detected by function `func`: correctable (`fatal`
    /// ignored) or uncorrectable; `bit` is the AER status bit.
    Aer {
        /// The function reporting.
        func: FuncId,
        /// Correctable?
        correctable: bool,
        /// AER status bit (0..32).
        bit: u8,
        /// For uncorrectable: ERR_FATAL rather than ERR_NONFATAL.
        fatal: bool,
    },
    /// The function stops answering (reads all ones).
    Vanish(FuncId),
    /// The function takes `ms` to come back after its next reset.
    SlowReset(FuncId, u64),
    /// The function is still initialising: it does not answer for `ms`
    /// from now (all ones, or RRS with [`ModelConfig::rrs_visible`]).
    Busy(FuncId, u64),
    /// The function ignores power-state changes (`PMCSR` keeps its state).
    StuckPower(FuncId),
}

#[derive(Debug, Clone)]
struct Func {
    /// Conventional space.
    conv: ConfigBytes,
    /// Extended space (0x100..0x1000).
    ext: Vec<u8>,
    spec: Spec,
    parent: BusId,
    devfn: u8,
    child: Option<BusId>,
    not_ready_until: Option<Instant>,
    reset_ms: Option<u64>,
    gone: bool,
    // Downstream-port link state.
    link_ready_at: Option<Instant>,
    link_was_up: bool,
    lt_until: Option<Instant>,
    training_stuck: bool,
    // Slot.
    card: bool,
    cc_at: Option<Instant>,
    command_hang: bool,
    // DPC.
    dpc_triggered: bool,
    rp_busy_until: Option<Instant>,
    sbr: bool,
    stuck_power: bool,
}

#[derive(Debug, Clone, Default)]
struct BusNode {
    bridge: Option<FuncId>,
    funcs: Vec<FuncId>,
}

/// The model: a tree of buses and functions behind an ECAM window.
#[derive(Debug, Clone)]
pub struct PciModel {
    cfg: ModelConfig,
    now: Instant,
    funcs: Vec<Func>,
    buses: Vec<BusNode>,
    presence: Presence,
    config_writes: u64,
}

impl PciModel {
    /// An empty root bus.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            now: Instant::ZERO,
            funcs: Vec::new(),
            buses: vec![BusNode::default()],
            presence: Presence::new(usize::from(cfg.ecam_buses) << 20),
            config_writes: 0,
        }
    }
    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// The root bus.
    #[must_use]
    pub fn root(&self) -> BusId {
        BusId(0)
    }
    /// Bytes of ECAM the model decodes.
    #[must_use]
    pub fn ecam_len(&self) -> usize {
        usize::from(self.cfg.ecam_buses) << 20
    }
    /// Configuration writes seen.
    #[must_use]
    pub fn config_writes(&self) -> u64 {
        self.config_writes
    }

    /// Attach `spec` as `dev.func` on `bus`. A bridge gets a fresh
    /// secondary bus ([`child`](Self::child)). A slot starts empty and
    /// powered off; a port without a slot has its link up whenever
    /// something is attached below it.
    pub fn add(&mut self, bus: BusId, dev: u8, func: u8, spec: Spec) -> FuncId {
        let id = FuncId(self.funcs.len());
        let child = spec.bridge.then(|| {
            self.buses.push(BusNode {
                bridge: Some(id),
                funcs: Vec::new(),
            });
            BusId(self.buses.len() - 1)
        });
        let mut conv = [0u8; 256];
        conv.copy_from_slice(&spec.image[..256]);
        self.funcs.push(Func {
            conv: ConfigBytes::from_bytes(conv),
            ext: spec.image[256..].to_vec(),
            spec,
            parent: bus,
            devfn: (dev << 3) | (func & 7),
            child,
            not_ready_until: None,
            reset_ms: None,
            gone: false,
            link_ready_at: Some(Instant::ZERO),
            link_was_up: false,
            lt_until: None,
            training_stuck: false,
            card: false,
            cc_at: None,
            command_hang: false,
            dpc_triggered: false,
            rp_busy_until: None,
            sbr: false,
            stuck_power: false,
        });
        self.buses[bus.0].funcs.push(id);
        if self.has_slot(id) {
            // Powered off (PCC set), no card.
            let p = self.exp(id).unwrap_or(0);
            let v = self.raw16(id, p + PCI_EXP_SLTCTL) | PCI_EXP_SLTCTL_PCC;
            self.set_raw16(id, p + PCI_EXP_SLTCTL, v);
            let img = self.funcs[id.0].spec.image.as_mut_slice();
            let o = usize::from(p + PCI_EXP_SLTCTL);
            img[o..o + 2].copy_from_slice(&v.to_le_bytes());
        }
        self.refresh(id);
        id
    }
    /// The secondary bus of bridge `f`.
    ///
    /// # Panics
    /// If `f` is not a bridge.
    #[must_use]
    pub fn child(&self, f: FuncId) -> BusId {
        self.funcs[f.0].child.expect("not a bridge")
    }
    /// Put a card in the slot of `port` (or take it out) without raising
    /// events: the state firmware found at boot.
    pub fn set_card(&mut self, port: FuncId, present: bool) {
        self.funcs[port.0].card = present;
        self.refresh(port);
        self.funcs[port.0].link_was_up = self.link_up(port);
    }
    /// Power the slot of `port` as firmware left it.
    pub fn set_slot_power(&mut self, port: FuncId, on: bool) {
        let p = self.exp(port).unwrap_or(0);
        let v = self.raw16(port, p + PCI_EXP_SLTCTL);
        let v = if on {
            v & !PCI_EXP_SLTCTL_PCC
        } else {
            v | PCI_EXP_SLTCTL_PCC
        };
        self.set_raw16(port, p + PCI_EXP_SLTCTL, v);
        self.refresh(port);
        self.funcs[port.0].link_was_up = self.link_up(port);
    }

    /// Make something happen.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Insert(p) | Fault::Remove(p) => {
                self.funcs[p.0].card = matches!(fault, Fault::Insert(_));
                if self.funcs[p.0].card {
                    self.funcs[p.0].link_ready_at = Some(self.now + ms(self.cfg.link_up_ms));
                    if let Some(c) = self.funcs[p.0].child {
                        self.reset_below(c);
                    }
                }
                self.slot_event(p, PCI_EXP_SLTSTA_PDC);
            }
            Fault::AttentionButton(p) => self.slot_event(p, PCI_EXP_SLTSTA_ABP),
            Fault::PowerFault(p) => self.slot_event(p, PCI_EXP_SLTSTA_PFD),
            Fault::CommandHang(p) => self.funcs[p.0].command_hang = true,
            Fault::TrainingStuck(p) => self.funcs[p.0].training_stuck = true,
            Fault::Vanish(f) => self.funcs[f.0].gone = true,
            Fault::SlowReset(f, n) => self.funcs[f.0].reset_ms = Some(n),
            Fault::Busy(f, n) => self.funcs[f.0].not_ready_until = Some(self.now + ms(n)),
            Fault::StuckPower(f) => self.funcs[f.0].stuck_power = true,
            Fault::Aer {
                func,
                correctable,
                bit,
                fatal,
            } => self.aer_error(func, correctable, bit, fatal),
        }
        for i in 0..self.funcs.len() {
            self.refresh(FuncId(i));
        }
    }

    /// The whole segment leaves the bus: every read returns all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// The routing id function `f` has now (`None` while it is not
    /// reachable: a bridge above has no bus number or a link is down).
    #[must_use]
    pub fn bdf_of(&self, f: FuncId) -> Option<(u8, u8)> {
        let fu = &self.funcs[f.0];
        let bus = self.bus_number(fu.parent)?;
        Some((bus, fu.devfn))
    }

    /// Read `len` (1, 2, 4) bytes of `f`'s configuration space as
    /// software would see them stored (no routing, no side effects).
    #[must_use]
    pub fn peek(&self, f: FuncId, off: u16, len: usize) -> u32 {
        (0..len).fold(0, |v, i| {
            v | u32::from(self.byte(f, off + i as u16)) << (8 * i)
        })
    }
    /// The function's capability positions.
    #[must_use]
    pub fn caps(&self, f: FuncId) -> CapMap {
        self.funcs[f.0].spec.caps
    }

    // -- storage --------------------------------------------------------

    fn byte(&self, f: FuncId, off: u16) -> u8 {
        let fu = &self.funcs[f.0];
        if off < 256 {
            fu.conv.get8(off)
        } else {
            fu.ext.get(usize::from(off) - 256).copied().unwrap_or(0)
        }
    }
    fn set_byte(&mut self, f: FuncId, off: u16, v: u8) {
        let fu = &mut self.funcs[f.0];
        if off < 256 {
            fu.conv.set8(off, v);
        } else if let Some(b) = fu.ext.get_mut(usize::from(off) - 256) {
            *b = v;
        }
    }
    fn raw16(&self, f: FuncId, off: u16) -> u16 {
        self.peek(f, off, 2) as u16
    }
    fn set_raw16(&mut self, f: FuncId, off: u16, v: u16) {
        self.set_byte(f, off, v as u8);
        self.set_byte(f, off + 1, (v >> 8) as u8);
    }
    fn raw32(&self, f: FuncId, off: u16) -> u32 {
        self.peek(f, off, 4)
    }
    fn set_raw32(&mut self, f: FuncId, off: u16, v: u32) {
        self.set_raw16(f, off, v as u16);
        self.set_raw16(f, off + 2, (v >> 16) as u16);
    }
    fn exp(&self, f: FuncId) -> Option<u16> {
        self.funcs[f.0].spec.caps.exp
    }
    fn port_type(&self, f: FuncId) -> Option<PortType> {
        self.funcs[f.0].spec.port_type
    }
    fn has_slot(&self, f: FuncId) -> bool {
        self.exp(f).is_some_and(|p| {
            self.funcs[f.0].spec.image[usize::from(p + PCI_EXP_FLAGS) + 1]
                & (PCI_EXP_FLAGS_SLOT >> 8) as u8
                != 0
        })
    }
    fn is_pcie_downstream(&self, f: FuncId) -> bool {
        self.port_type(f).is_some_and(PortType::is_downstream_port)
    }

    /// Restore `f` to its image (FLR, D3hot→D0, a reset from above).
    fn reset_func(&mut self, f: FuncId) {
        let img = self.funcs[f.0].spec.image.clone();
        let mut conv = [0u8; 256];
        conv.copy_from_slice(&img[..256]);
        // Slot power belongs to the slot, not the port's function state:
        // keep it across a reset of the port.
        let saved = self
            .exp(f)
            .filter(|_| self.has_slot(f))
            .map(|p| (p, self.raw16(f, p + PCI_EXP_SLTCTL)));
        let fu = &mut self.funcs[f.0];
        fu.conv = ConfigBytes::from_bytes(conv);
        fu.ext = img[256..].to_vec();
        fu.dpc_triggered = false;
        fu.sbr = false;
        if let Some((p, v)) = saved {
            self.set_raw16(f, p + PCI_EXP_SLTCTL, v);
        }
        if let Some(c) = self.funcs[f.0].child {
            self.reset_below(c);
        }
    }
    fn reset_below(&mut self, bus: BusId) {
        let fs = self.buses[bus.0].funcs.clone();
        for f in fs {
            self.reset_func(f);
        }
    }

    // -- routing --------------------------------------------------------

    fn bus_number(&self, bus: BusId) -> Option<u8> {
        match self.buses[bus.0].bridge {
            None => Some(self.cfg.root_bus),
            Some(b) => {
                let parent = self.bus_number(self.funcs[b.0].parent)?;
                let sec = self.byte(b, PCI_SECONDARY_BUS);
                (sec > parent).then_some(sec)
            }
        }
    }

    /// Does bridge `b` forward to its secondary side?
    fn forwards(&self, b: FuncId) -> bool {
        let fu = &self.funcs[b.0];
        if fu.gone || fu.sbr {
            return false;
        }
        !self.is_pcie_downstream(b) || self.link_up(b)
    }

    fn link_up(&self, p: FuncId) -> bool {
        let fu = &self.funcs[p.0];
        if fu.dpc_triggered || fu.sbr || fu.gone {
            return false;
        }
        let Some(e) = self.exp(p) else { return true };
        if self.raw16(p, e + PCI_EXP_LNKCTL) & PCI_EXP_LNKCTL_LD != 0 {
            return false;
        }
        let ready = fu.link_ready_at.is_some_and(|t| t <= self.now);
        if self.has_slot(p) {
            let powered = self.raw16(p, e + PCI_EXP_SLTCTL) & PCI_EXP_SLTCTL_PCC == 0;
            fu.card && powered && ready
        } else {
            let below = fu.child.is_some_and(|c| !self.buses[c.0].funcs.is_empty());
            below && ready
        }
    }

    fn route(&self, bus: u8, devfn: u8) -> Option<FuncId> {
        let mut cur = BusId(0);
        let mut num = self.cfg.root_bus;
        'walk: loop {
            if bus == num {
                let parent_is_port = self.buses[cur.0]
                    .bridge
                    .is_some_and(|b| self.is_pcie_downstream(b));
                if parent_is_port && devfn >> 3 != 0 {
                    // A link has one device (no ARI forwarding modelled).
                    return None;
                }
                return self.buses[cur.0]
                    .funcs
                    .iter()
                    .copied()
                    .find(|f| self.funcs[f.0].devfn == devfn && !self.funcs[f.0].gone);
            }
            for &f in &self.buses[cur.0].funcs {
                let Some(child) = self.funcs[f.0].child else {
                    continue;
                };
                let sec = self.byte(f, PCI_SECONDARY_BUS);
                let sub = self.byte(f, PCI_SUBORDINATE_BUS);
                if sec > num && sec <= bus && bus <= sub {
                    if !self.forwards(f) {
                        return None;
                    }
                    cur = child;
                    num = sec;
                    continue 'walk;
                }
            }
            return None;
        }
    }

    // -- dynamic registers ----------------------------------------------

    fn slot_event(&mut self, p: FuncId, bits: u16) {
        if let Some(e) = self.exp(p) {
            let v = self.raw16(p, e + PCI_EXP_SLTSTA) | bits;
            self.set_raw16(p, e + PCI_EXP_SLTSTA, v);
        }
    }

    /// Recompute the read-only status bits of `f` at `now`.
    fn refresh(&mut self, f: FuncId) {
        let Some(e) = self.exp(f) else { return };
        if self.is_pcie_downstream(f) {
            let up = self.link_up(f);
            let fu = &self.funcs[f.0];
            let training = fu.training_stuck || fu.lt_until.is_some_and(|t| t > self.now);
            let mut lnksta =
                self.raw16(f, e + PCI_EXP_LNKSTA) & (PCI_EXP_LNKSTA_LBMS | PCI_EXP_LNKSTA_LABS);
            if up {
                lnksta |= PCI_EXP_LNKSTA_DLLLA | 0x0010 | 0x0001; // x1, 2.5 GT/s
            }
            if training {
                lnksta |= PCI_EXP_LNKSTA_LT;
            }
            if self.funcs[f.0].spec.image[usize::from(e + PCI_EXP_LNKSTA) + 1]
                & (PCI_EXP_LNKSTA_SLC >> 8) as u8
                != 0
            {
                lnksta |= PCI_EXP_LNKSTA_SLC;
            }
            self.set_raw16(f, e + PCI_EXP_LNKSTA, lnksta);
            if self.has_slot(f) {
                let mut s = self.raw16(f, e + PCI_EXP_SLTSTA) & !PCI_EXP_SLTSTA_PDS;
                if self.funcs[f.0].card {
                    s |= PCI_EXP_SLTSTA_PDS;
                }
                if up != self.funcs[f.0].link_was_up {
                    s |= PCI_EXP_SLTSTA_DLLSC;
                }
                self.set_raw16(f, e + PCI_EXP_SLTSTA, s);
            }
            self.funcs[f.0].link_was_up = up;
        }
        if let Some(d) = self.funcs[f.0].spec.caps.dpc {
            let mut st = self.raw16(f, d + PCI_EXP_DPC_STATUS) & !PCI_EXP_DPC_RP_BUSY;
            if self.funcs[f.0].rp_busy_until.is_some_and(|t| t > self.now) {
                st |= PCI_EXP_DPC_RP_BUSY;
            }
            self.set_raw16(f, d + PCI_EXP_DPC_STATUS, st);
        }
    }

    fn tick_timers(&mut self) {
        for i in 0..self.funcs.len() {
            let f = FuncId(i);
            if self.funcs[i].cc_at.is_some_and(|t| t <= self.now) {
                self.funcs[i].cc_at = None;
                self.slot_event(f, PCI_EXP_SLTSTA_CC);
            }
            if self.funcs[i].not_ready_until.is_some_and(|t| t <= self.now) {
                self.funcs[i].not_ready_until = None;
            }
            self.refresh(f);
        }
    }

    fn next_deadline(&self) -> Option<Instant> {
        self.funcs
            .iter()
            .flat_map(|f| {
                [
                    f.cc_at,
                    f.not_ready_until,
                    f.lt_until.filter(|t| *t > self.now),
                    f.link_ready_at.filter(|t| *t > self.now),
                    f.rp_busy_until.filter(|t| *t > self.now),
                ]
            })
            .flatten()
            .min()
    }

    // -- AER / DPC ------------------------------------------------------

    fn upstream_bridge(&self, f: FuncId) -> Option<FuncId> {
        self.buses[self.funcs[f.0].parent.0].bridge
    }

    fn aer_error(&mut self, func: FuncId, correctable: bool, bit: u8, fatal: bool) {
        let bit = 1u32 << (bit & 31);
        if let Some(a) = self.funcs[func.0].spec.caps.aer {
            let reg = if correctable {
                a + PCI_ERR_COR_STATUS
            } else {
                a + PCI_ERR_UNCOR_STATUS
            };
            let v = self.raw32(func, reg) | bit;
            self.set_raw32(func, reg, v);
            if !correctable {
                let cap = self.raw32(func, a + PCI_ERR_CAP) & !0x1f;
                self.set_raw32(func, a + PCI_ERR_CAP, cap | (bit.trailing_zeros()));
            }
        }
        let rid = self
            .bdf_of(func)
            .map_or(0u32, |(b, df)| (u32::from(b) << 8) | u32::from(df));
        // Containment: the nearest port above with DPC on fatal errors.
        if !correctable && fatal {
            let mut cur = self.upstream_bridge(func);
            while let Some(p) = cur {
                if let Some(d) = self.funcs[p.0].spec.caps.dpc {
                    let ctl = self.raw16(p, d + PCI_EXP_DPC_CTL);
                    if ctl & PCI_EXP_DPC_CTL_EN_FATAL != 0 {
                        let st = PCI_EXP_DPC_STATUS_TRIGGER
                            | pci::regs::PCI_EXP_DPC_STATUS_TRIGGER_RSN_FE
                            | PCI_EXP_DPC_STATUS_INTERRUPT;
                        self.set_raw16(p, d + PCI_EXP_DPC_STATUS, st);
                        self.set_raw16(p, d + PCI_EXP_DPC_SOURCE_ID, rid as u16);
                        self.funcs[p.0].dpc_triggered = true;
                        let rp_ext =
                            self.raw16(p, d + PCI_EXP_DPC_CAP) & PCI_EXP_DPC_CAP_RP_EXT != 0;
                        if rp_ext {
                            self.funcs[p.0].rp_busy_until =
                                Some(self.now + ms(self.cfg.dpc_busy_ms));
                        }
                        break;
                    }
                }
                cur = self.upstream_bridge(p);
            }
        }
        // The root port's root error registers.
        let mut cur = Some(func);
        while let Some(p) = cur {
            if self.port_type(p) == Some(PortType::RootPort) {
                if let Some(a) = self.funcs[p.0].spec.caps.aer {
                    let mut st = self.raw32(p, a + PCI_ERR_ROOT_STATUS);
                    let mut src = self.raw32(p, a + PCI_ERR_ROOT_ERR_SRC);
                    if correctable {
                        if st & PCI_ERR_ROOT_COR_RCV != 0 {
                            st |= PCI_ERR_ROOT_MULTI_COR_RCV;
                        } else {
                            src = (src & 0xffff_0000) | rid;
                        }
                        st |= PCI_ERR_ROOT_COR_RCV;
                    } else {
                        if st & PCI_ERR_ROOT_UNCOR_RCV != 0 {
                            st |= PCI_ERR_ROOT_MULTI_UNCOR_RCV;
                        } else {
                            src = (src & 0xffff) | (rid << 16);
                            if fatal {
                                st |= PCI_ERR_ROOT_FIRST_FATAL;
                            }
                        }
                        st |= PCI_ERR_ROOT_UNCOR_RCV;
                        st |= if fatal {
                            PCI_ERR_ROOT_FATAL_RCV
                        } else {
                            PCI_ERR_ROOT_NONFATAL_RCV
                        };
                    }
                    self.set_raw32(p, a + PCI_ERR_ROOT_STATUS, st);
                    self.set_raw32(p, a + PCI_ERR_ROOT_ERR_SRC, src);
                }
                break;
            }
            cur = self.upstream_bridge(p);
        }
    }

    // -- accesses -------------------------------------------------------

    fn not_ready(&self, f: FuncId) -> bool {
        self.funcs[f.0]
            .not_ready_until
            .is_some_and(|t| t > self.now)
    }

    fn cfg_read(&self, bus: u8, devfn: u8, off: u16, len: usize) -> u32 {
        let all = if len == 4 {
            u32::MAX
        } else {
            (1u32 << (8 * len)) - 1
        };
        let Some(f) = self.route(bus, devfn) else {
            return all;
        };
        if self.not_ready(f) {
            if self.cfg.rrs_visible && off == 0 {
                return 0xffff_0001 & all;
            }
            return all;
        }
        self.peek(f, off, len)
    }

    fn cfg_write(&mut self, bus: u8, devfn: u8, off: u16, len: usize, v: u32) {
        let Some(f) = self.route(bus, devfn) else {
            return;
        };
        if self.not_ready(f) {
            return;
        }
        self.config_writes += 1;
        let old: Vec<u8> = (0..len as u16).map(|i| self.byte(f, off + i)).collect();
        for (i, &cur) in old.iter().enumerate() {
            let o = off + i as u16;
            let idx = usize::from(o);
            let (wm, wc) = {
                let s = &self.funcs[f.0].spec;
                (s.wmask[idx], s.w1c[idx])
            };
            // A class code behind a vendor unlock bit (AMD SATA IDE mode).
            let unlocked = self.funcs[f.0]
                .spec
                .class_unlock
                .is_some_and(|(r, b)| self.byte(f, r) & (1 << b) != 0);
            let wm = if unlocked && (9..=0x0b).contains(&o) {
                0xff
            } else {
                wm
            };
            let b = (v >> (8 * i)) as u8;
            let new = ((cur & !wm) | (b & wm)) & !(b & wc);
            self.set_byte(f, o, new);
        }
        let old16 = |o: u16| -> Option<u16> {
            (o >= off && o + 2 <= off + len as u16).then(|| {
                u16::from_le_bytes([old[usize::from(o - off)], old[usize::from(o - off) + 1]])
            })
        };
        let touched = |o: u16, n: u16| o < off + len as u16 && off < o + n;
        let written16 = |o: u16| -> u16 {
            let mut r = 0u16;
            for k in 0..2u16 {
                if (off..off + len as u16).contains(&(o + k)) {
                    r |= u16::from((v >> (8 * (o + k - off))) as u8) << (8 * k);
                }
            }
            r
        };
        let caps = self.funcs[f.0].spec.caps;
        // Bridge control: secondary bus reset.
        if self.funcs[f.0].spec.bridge && touched(PCI_BRIDGE_CONTROL, 2) {
            let bc = self.raw16(f, PCI_BRIDGE_CONTROL);
            let asserted = bc & PCI_BRIDGE_CTL_BUS_RESET != 0;
            if asserted && !self.funcs[f.0].sbr {
                self.funcs[f.0].sbr = true;
                if let Some(c) = self.funcs[f.0].child {
                    self.reset_below(c);
                }
            } else if !asserted && self.funcs[f.0].sbr {
                self.funcs[f.0].sbr = false;
                self.funcs[f.0].link_ready_at = Some(self.now + ms(self.cfg.link_up_ms));
            }
        }
        if let Some(e) = caps.exp {
            // FLR.
            if touched(e + PCI_EXP_DEVCTL, 2)
                && written16(e + PCI_EXP_DEVCTL) & PCI_EXP_DEVCTL_BCR_FLR != 0
            {
                self.reset_func(f);
                let t = self.funcs[f.0].reset_ms.unwrap_or(self.cfg.flr_ms);
                self.funcs[f.0].not_ready_until = Some(self.now + ms(t));
                return;
            }
            // Retrain.
            if touched(e + PCI_EXP_LNKCTL, 2) {
                if written16(e + PCI_EXP_LNKCTL) & PCI_EXP_LNKCTL_RL != 0 {
                    self.funcs[f.0].lt_until = Some(self.now + ms(self.cfg.retrain_ms));
                }
                if old16(e + PCI_EXP_LNKCTL).is_some_and(|o| o & PCI_EXP_LNKCTL_LD != 0)
                    && self.raw16(f, e + PCI_EXP_LNKCTL) & PCI_EXP_LNKCTL_LD == 0
                {
                    self.funcs[f.0].link_ready_at = Some(self.now + ms(self.cfg.link_up_ms));
                }
            }
            // Slot control.
            if self.has_slot(f) && touched(e + PCI_EXP_SLTCTL, 2) {
                if !self.funcs[f.0].command_hang {
                    self.funcs[f.0].cc_at = Some(self.now + ms(self.cfg.command_ms));
                }
                let was_on = old16(e + PCI_EXP_SLTCTL).is_some_and(|o| o & PCI_EXP_SLTCTL_PCC == 0);
                let on = self.raw16(f, e + PCI_EXP_SLTCTL) & PCI_EXP_SLTCTL_PCC == 0;
                if on && !was_on {
                    self.funcs[f.0].link_ready_at = Some(self.now + ms(self.cfg.link_up_ms));
                    if let Some(c) = self.funcs[f.0].child {
                        self.reset_below(c);
                    }
                }
            }
        }
        // PM: refuse unsupported states; D3hot→D0 resets.
        if let Some(p) = caps.pm
            && touched(p + PCI_PM_CTRL, 2)
        {
            let pmc = self.raw16(f, p + PCI_PM_PMC);
            let new = self.raw16(f, p + PCI_PM_CTRL);
            let old_state = old16(p + PCI_PM_CTRL).map_or(new & 3, |o| o & 3);
            let st = new & 3;
            let ok = match st {
                1 => pmc & PCI_PM_CAP_D1 != 0,
                2 => pmc & PCI_PM_CAP_D2 != 0,
                _ => true,
            };
            if !ok || self.funcs[f.0].stuck_power {
                self.set_raw16(f, p + PCI_PM_CTRL, (new & !3) | old_state);
            } else if old_state == 3 && st == 0 && new & PCI_PM_CTRL_NO_SOFT_RESET == 0 {
                self.reset_func(f);
                if let Some(t) = self.funcs[f.0].reset_ms {
                    self.funcs[f.0].not_ready_until = Some(self.now + ms(t));
                }
            }
        }
        // DPC: clearing the trigger releases the link.
        if let Some(d) = caps.dpc
            && touched(d + PCI_EXP_DPC_STATUS, 2)
            && self.funcs[f.0].dpc_triggered
            && self.raw16(f, d + PCI_EXP_DPC_STATUS) & PCI_EXP_DPC_STATUS_TRIGGER == 0
        {
            self.funcs[f.0].dpc_triggered = false;
            self.funcs[f.0].link_ready_at = Some(self.now + ms(self.cfg.link_up_ms));
            if let Some(c) = self.funcs[f.0].child {
                self.reset_below(c);
            }
        }
        // SR-IOV: NumVFs moves nothing here (offset/stride are constant).
        self.refresh(f);
    }

    fn irq_line(&self) -> bool {
        self.funcs.iter().enumerate().any(|(i, fu)| {
            let f = FuncId(i);
            if fu.gone {
                return false;
            }
            let aer = fu.spec.caps.aer.is_some_and(|a| {
                self.port_type(f) == Some(PortType::RootPort)
                    && self.raw32(f, a + PCI_ERR_ROOT_STATUS) & 0x7f != 0
                    && self.raw32(f, a + PCI_ERR_ROOT_COMMAND) & 7 != 0
            });
            let dpc = fu.spec.caps.dpc.is_some_and(|d| {
                self.raw16(f, d + PCI_EXP_DPC_STATUS) & PCI_EXP_DPC_STATUS_INTERRUPT != 0
                    && self.raw16(f, d + PCI_EXP_DPC_CTL) & PCI_EXP_DPC_CTL_INT_EN != 0
            });
            let slot = self.has_slot(f)
                && self.exp(f).is_some_and(|e| {
                    let ctl = self.raw16(f, e + PCI_EXP_SLTCTL);
                    let st = self.raw16(f, e + PCI_EXP_SLTSTA);
                    // Event enables are bits 0..=4 and 12, matching
                    // status bits 0..=4 and 8.
                    let en = (ctl & 0x1f) | ((ctl & 0x1000) >> 4);
                    ctl & PCI_EXP_SLTCTL_HPIE != 0 && st & en != 0
                });
            aer || dpc || slot
        })
    }
}

impl PciModel {
    /// An ECAM read of `len` bytes (a 64-bit access is two dwords).
    fn ecam_read(&self, offset: usize, len: usize) -> u32 {
        self.cfg_read(
            (offset >> 20) as u8,
            (offset >> 12) as u8,
            (offset & 0xfff) as u16,
            len,
        )
    }
    fn ecam_write(&mut self, offset: usize, len: usize, value: u32) {
        self.cfg_write(
            (offset >> 20) as u8,
            (offset >> 12) as u8,
            (offset & 0xfff) as u16,
            len,
            value,
        );
    }
}

impl Device for PciModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        // Time-driven state: catch up to the access time first.
        sim::catch_up(self, cx);
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        if width == Width::W64 {
            let lo = u64::from(self.ecam_read(offset, 4));
            let hi = u64::from(self.ecam_read(offset + 4, 4));
            return lo | (hi << 32);
        }
        u64::from(self.ecam_read(offset, width.bytes()))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        sim::catch_up(self, cx);
        if !self.presence.accepts(offset, width) {
            return;
        }
        if width == Width::W64 {
            self.ecam_write(offset, 4, value as u32);
            self.ecam_write(offset + 4, 4, (value >> 32) as u32);
        } else {
            self.ecam_write(offset, width.bytes(), value as u32);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.now = now;
        self.tick_timers();
        self.next_deadline()
    }
    fn irq_asserted(&self) -> bool {
        self.irq_line()
    }
}
