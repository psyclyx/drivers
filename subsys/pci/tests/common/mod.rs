//! Shared scaffolding for the scenario tests: a simulated PCIe hierarchy
//! behind an ECAM window, a host bridge attached to it, and the standard
//! topologies the scenarios run against.
#![allow(dead_code, unreachable_pub, clippy::large_types_passed_by_value)]

use hw::time::ms;
use hw::{Bound, PciId};
use pci::Device;
use pci::assign::HostWindows;
use pci::bus::{Bdf, Ecam};
use pci::ctrl::{Config, Controller, DOUBLING, Timeouts};
use pci::topology::{Function, Topology};
use pci::wire::Range;
use pci::wire::bar::BarKind;
use pci::wire::pcie::PortType;
use pci_model::{FuncId, ModelConfig, PciModel, Spec};
use sim::{DMA_BASE, Sim, SimMmio};

pub type S = Sim<PciModel>;
pub type E = Ecam<SimMmio<PciModel>>;
pub type Ctrl = Controller<E>;
pub type Topo = Topology<64>;

/// Linux's bounds with the long ones shortened so a failing scenario
/// fails in virtual milliseconds.
pub fn fast() -> Timeouts {
    Timeouts {
        rrs: Bound::new(ms(500), ms(1)).backoff(DOUBLING),
        reset_ready: Bound::new(ms(500), ms(1)).backoff(DOUBLING),
        slot_power_off: ms(10),
        vf_disable: ms(10),
        presence: Bound::new(ms(50), ms(10)),
        ..Timeouts::LINUX
    }
}

/// q35-like apertures: 4 KiB.. of I/O, a 32-bit window below 4 GiB, a
/// 64-bit prefetchable window above.
pub fn host() -> HostWindows {
    HostWindows {
        io: Some(Range::new(0x1000, 0xffff)),
        mem: Some(Range::new(0xc000_0000, 0xfebf_ffff)),
        pref: Some(Range::new(0x80_0000_0000, 0xff_ffff_ffff)),
        pref_is_64: true,
    }
}

pub fn config() -> Config {
    Config {
        timeouts: fast(),
        ..Config::new(0, 0xff, host())
    }
}

pub fn world(model: PciModel) -> (S, Ctrl) {
    world_with(model, config())
}

pub fn world_with(model: PciModel, config: Config) -> (S, Ctrl) {
    let len = model.ecam_len();
    let sim = Sim::new(model, DMA_BASE);
    let ecam = Ecam::with_len(sim.mmio(), len);
    let ctrl = Controller::new(ecam, config).expect("controller attaches");
    (sim, ctrl)
}

/// `pci_host_probe()`: enumerate, assign, program, enable bridges.
pub fn bring_up(sim: &S, ctrl: &Ctrl) -> Topo {
    let mut topo = Topo::new();
    let out = sim.run(ctrl.bring_up(sim, &mut topo)).expect("bring up");
    assert_eq!(out.failed, 0, "every resource fits");
    topo
}

pub fn dev<'a>(ctrl: &'a Ctrl, topo: &Topo, bdf: Bdf) -> Device<pci::FunctionConfig<'a, E>> {
    let f: &Function = topo
        .find_bdf(bdf)
        .unwrap_or_else(|| panic!("{bdf} not found"));
    ctrl.device(f)
}

pub const QEMU: u16 = 0x1b36;
pub const INTEL: u16 = 0x8086;
pub const REDHAT_ROOT_PORT: PciId = PciId::new(QEMU, 0x000c);
pub const NVME: PciId = PciId::new(QEMU, 0x0010);
pub const E1000E: PciId = PciId::new(INTEL, 0x10d3);
pub const SWITCH_UP: PciId = PciId::new(0x10b5, 0x8796);
pub const SWITCH_DOWN: PciId = PciId::new(0x10b5, 0x8796);

/// `DEVCAP`: MPSS 256 B, FLR.
pub const DEVCAP_FLR: u32 = 0x1000_0001;
/// `LNKCAP`: 2.5 GT/s x1, L0s+L1, DLLLA reporting, exit latencies 64 ns /
/// 1 µs, port `n`.
pub const fn lnkcap(port: u8) -> u32 {
    ((port as u32) << 24) | 0x0010_0000 | (1 << 15) | (1 << 12) | 0x0c00 | 0x10 | 1
}
/// `SLTCAP` of a hotplug slot: attention button, power controller,
/// indicators, hotplug surprise + capable, slot number `n`.
pub const fn sltcap(n: u16) -> u32 {
    ((n as u32) << 19) | 0x7b
}

/// An NVMe-like endpoint: 16 KiB 64-bit BAR0, MSI-X (8 entries, BAR0
/// at 0x2000), PM, PCIe with FLR, AER.
pub fn nvme() -> Spec {
    Spec::endpoint(NVME, 0x01_0802)
        .bar(0, BarKind::Mem64 { prefetch: false }, 0x4000)
        .interrupt_pin(1)
        .pm(0xc803)
        .msix(8, 0, 0x2000, 0x3000)
        .pcie(PortType::Endpoint, DEVCAP_FLR, lnkcap(0), None)
        .aer()
        .l1ss(0x0000_281f)
}

/// An e1000e-like endpoint: 128 KiB BAR0, 32-byte I/O BAR2, 64-bit
/// prefetchable BAR3, a 256 KiB ROM, MSI (4 vectors, maskable), PM.
pub fn nic() -> Spec {
    Spec::endpoint(E1000E, 0x02_0000)
        .bar(0, BarKind::Mem32 { prefetch: false }, 0x2_0000)
        .bar(2, BarKind::Io, 32)
        .bar(3, BarKind::Mem64 { prefetch: true }, 0x10_0000)
        .rom(0x4_0000)
        .interrupt_pin(1)
        .pm(0xc823)
        .msi(2, true)
        .pcie(PortType::Endpoint, 0x0000_0001, lnkcap(0), None)
        .aer()
}

/// A root port, with a hotplug slot if `slot` is given.
pub fn root_port(n: u8, slot: Option<u16>) -> Spec {
    Spec::bridge(REDHAT_ROOT_PORT)
        .pm(0x0003)
        .msi(0, false)
        .pcie(PortType::RootPort, 0x0000_8001, lnkcap(n), slot.map(sltcap))
        .aer()
        .dpc(0x0020)
        .acs(0x001f)
        .l1ss(0x0000_281f)
        .ptm(0x0000_0307)
}

/// The standard hierarchy, q35-shaped:
///
/// ```text
/// 00:00.0 host bridge
/// 00:01.0 e1000e
/// 00:02.0 root port, hotplug slot 2 (card: nvme)  -> bus 01
/// 00:03.0 root port                                -> bus 02
///         02:00.0 switch upstream port             -> bus 03
///                 03:00.0 downstream port          -> bus 04: 04:00.0 nvme
///                 03:01.0 downstream port          -> bus 05: (empty)
/// ```
pub struct Std {
    pub host: FuncId,
    pub nic: FuncId,
    pub slot_port: FuncId,
    pub slot_nvme: FuncId,
    pub rp3: FuncId,
    pub up: FuncId,
    pub down0: FuncId,
    pub down1: FuncId,
    pub nvme: FuncId,
}

pub fn std_model(cfg: ModelConfig) -> (PciModel, Std) {
    let mut m = PciModel::new(cfg);
    let root = m.root();
    let host = m.add(
        root,
        0,
        0,
        Spec::endpoint(PciId::new(INTEL, 0x29c0), 0x06_0000),
    );
    let nic = m.add(root, 1, 0, nic());
    let slot_port = m.add(root, 2, 0, root_port(2, Some(2)));
    let slot_nvme = m.add(m.child(slot_port), 0, 0, nvme());
    m.set_card(slot_port, true);
    m.set_slot_power(slot_port, true);
    let rp3 = m.add(root, 3, 0, root_port(3, None));
    let up = m.add(
        m.child(rp3),
        0,
        0,
        Spec::bridge(SWITCH_UP)
            .pcie(PortType::Upstream, 0x8001, lnkcap(0), None)
            .aer(),
    );
    let ds = || {
        Spec::bridge(SWITCH_DOWN)
            .without_io_window()
            .pcie(PortType::Downstream, 0x8001, lnkcap(1), None)
            .aer()
            .acs(0x005f)
    };
    let down0 = m.add(m.child(up), 0, 0, ds());
    let down1 = m.add(m.child(up), 1, 0, ds());
    let nvme = m.add(m.child(down0), 0, 0, nvme());
    (
        m,
        Std {
            host,
            nic,
            slot_port,
            slot_nvme,
            rp3,
            up,
            down0,
            down1,
            nvme,
        },
    )
}

/// The standard world, brought up.
pub fn std_world() -> (S, Ctrl, Std, Topo) {
    let (m, ids) = std_model(ModelConfig::default());
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    (sim, ctrl, ids, topo)
}

/// Read a function's register through the model (no routing).
pub fn peek(sim: &S, f: FuncId, off: u16, len: usize) -> u32 {
    sim.with_device(|m, _| m.peek(f, off, len))
}
