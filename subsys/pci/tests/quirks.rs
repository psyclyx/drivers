//! Chipset quirks (`drivers/pci/quirks.c`) against the model: the
//! configuration-space rewrites at enumeration (AMD and JMicron SATA into
//! AHCI mode), MSI ruled out below a bridge or everywhere, the MSI/INTx
//! erratum, D3hot and FLR delays, ASPM capabilities removed, the retrain
//! erratum and DMA aliases, plus a surprise-removal sweep over the
//! rewrites.

mod common;

use core::time::Duration;

use common::*;
use hw::time::ms;
use hw::{Kind, MsiMsg, PciId};
use pci::Quirks;
use pci::bus::{Bdf, Ecam};
use pci::ctrl::Controller;
use pci::error::{Error, Unsupported};
use pci::wire::aspm::LinkState;
use pci::wire::bar::BarKind;
use pci::wire::pcie::PortType;
use pci::wire::pm::PowerState;
use pci_model::{FuncId, ModelConfig, PciModel, Spec};
use probe::fault::{Faulty, Removal};
use sim::{DMA_BASE, Sim, trace};

const ATI: u16 = 0x1002;
const AMD: u16 = 0x1022;
const JMICRON: u16 = 0x197b;

/// A function with MSI (4 vectors, maskable) and PM, and nothing else.
fn msi_ep(id: PciId) -> Spec {
    Spec::endpoint(id, 0x02_0000)
        .bar(0, BarKind::Mem32 { prefetch: false }, 0x1000)
        .interrupt_pin(1)
        .pm(0xc823)
        .msi(2, true)
}

fn msg() -> MsiMsg {
    MsiMsg {
        address: 0xfee0_0000,
        data: 0x40,
    }
}

/// An SB700 SATA function left in IDE mode by firmware: class
/// 0x01018f, the class code writable only while 0x40 bit 0 is set.
fn sb700_sata_ide() -> Spec {
    Spec::endpoint(PciId::new(ATI, 0x4390), 0x01_018f)
        .bar(5, BarKind::Mem32 { prefetch: false }, 0x400)
        .class_unlock(0x40, 0)
}

fn sata_world() -> (S, Ctrl, FuncId) {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    let sata = m.add(root, 0x11, 0, sb700_sata_ide());
    let (sim, ctrl) = world(m);
    (sim, ctrl, sata)
}

#[test]
fn amd_sata_in_ide_mode_is_enumerated_as_ahci() {
    let (sim, ctrl, sata) = sata_world();
    let topo = bring_up(&sim, &ctrl);
    let f = topo.find(PciId::new(ATI, 0x4390)).expect("found");
    // quirk_amd_ide_mode(): AHCI 1.0 programming interface, SATA class.
    assert_eq!(f.header.class, 0x01_0601);
    assert_eq!(peek(&sim, sata, 8, 4) >> 8, 0x01_0601);
    // The unlock bit is restored, so the class is locked again.
    assert_eq!(peek(&sim, sata, 0x40, 1) & 1, 0);
    // quirk_no_ata_d3() (a class-early fixup) saw the IDE class first,
    // as in Linux.
    assert!(f.quirks.contains(Quirks::NO_D3));
}

#[test]
fn amd_sata_already_in_ahci_mode_is_left_alone() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    let sata = m.add(
        root,
        0x11,
        0,
        Spec::endpoint(PciId::new(ATI, 0x4391), 0x01_0601).class_unlock(0x40, 0),
    );
    let other = m.add(
        root,
        0x12,
        0,
        Spec::endpoint(PciId::new(AMD, 0x7801), 0x01_018f).class_unlock(0x40, 0),
    );
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    assert_eq!(
        topo.find(PciId::new(ATI, 0x4391)).unwrap().header.class,
        0x01_0601
    );
    assert_eq!(
        topo.find(PciId::new(ATI, 0x4391)).unwrap().quirks,
        Quirks::NONE
    );
    // An id the fixup does not list keeps its IDE class.
    assert_eq!(
        topo.find(PciId::new(AMD, 0x7801)).unwrap().header.class,
        0x01_018f
    );
    let t = sim.trace();
    for (f, d) in [(sata, 0x11), (other, 0x12)] {
        let off = Bdf::new(0, d, 0).ecam_offset() + 0x40;
        assert_eq!(trace::count_writes(&t, off), 0, "{f:?}");
        assert_eq!(peek(&sim, f, 0x40, 1), 0);
    }
}

#[test]
fn jmicron_function_0_is_put_in_ahci_mode() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    // JMB363: firmware left conf1 with stray bits; conf5 bit 24 set.
    let f0 = m.add(
        root,
        0x12,
        0,
        Spec::endpoint(PciId::new(JMICRON, 0x2363), 0x01_0601)
            .multifunction()
            .vendor_reg(0x40, 0x00cf_f306, u32::MAX)
            .vendor_reg(0x80, 0x0100_0000, u32::MAX),
    );
    let f1 = m.add(
        root,
        0x12,
        1,
        Spec::endpoint(PciId::new(JMICRON, 0x2363), 0x01_0185).vendor_reg(
            0x40,
            0x1234_5678,
            u32::MAX,
        ),
    );
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    // Dual function: AHCI on fn 0, IDE on fn 1 (bits 0, 1, 4, 5, 7, 8, 13,
    // 15, 17, 22, 23), with bit 2 kept.
    assert_eq!(peek(&sim, f0, 0x40, 4), 0x00c2_a1b7);
    assert_eq!(peek(&sim, f0, 0x80, 4), 0);
    // "Only poke fn 0".
    assert_eq!(peek(&sim, f1, 0x40, 4), 0x1234_5678);
    assert_eq!(topo.on_bus(0).filter(|f| f.bdf.dev == 0x12).count(), 2);
}

#[test]
fn msi_is_refused_below_a_broken_bridge() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    // AMD-8131 PCI-X bridge (quirk_disable_msi()).
    let b = m.add(root, 2, 0, Spec::bridge(PciId::new(AMD, 0x7450)));
    let below = m.child(b);
    m.add(below, 0, 0, msi_ep(PciId::new(0x8086, 0x1076)));
    m.add(root, 3, 0, msi_ep(PciId::new(0x8086, 0x1079)));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    let bridge = topo.find(PciId::new(AMD, 0x7450)).unwrap();
    assert!(bridge.quirks.contains(Quirks::NO_MSI_BELOW));
    let sec = bridge.secondary_bus().unwrap();
    let ep = dev(&ctrl, &topo, Bdf::new(sec, 0, 0));
    assert!(!ep.msi_allowed());
    assert_eq!(
        ep.msi_enable(msg(), 1),
        Err(Error::Unsupported(Unsupported::MsiQuirk))
    );
    // Beside the bridge MSI works.
    let ok = dev(&ctrl, &topo, Bdf::new(0, 3, 0));
    assert!(ok.msi_allowed());
    assert_eq!(ok.msi_enable(msg(), 1), Ok(1));
}

#[test]
fn msi_is_refused_everywhere_on_a_broken_chipset() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    // ServerWorks GCNB-LE host bridge (quirk_disable_all_msi()).
    m.add(
        root,
        0,
        0,
        Spec::endpoint(PciId::new(0x1166, 0x0017), 0x06_0000),
    );
    m.add(root, 3, 0, msi_ep(PciId::new(0x8086, 0x1079)));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    assert!(topo.iter().all(|f| f.quirks.contains(Quirks::NO_MSI)));
    let ep = dev(&ctrl, &topo, Bdf::new(0, 3, 0));
    assert_eq!(
        ep.msi_enable(msg(), 1),
        Err(Error::Unsupported(Unsupported::MsiQuirk))
    );
}

#[test]
fn amd_780_apc_bridge_disables_msi_below_it() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    m.add(
        root,
        0,
        0,
        Spec::endpoint(PciId::new(AMD, 0x9600), 0x06_0000),
    );
    // The APC bridge's vendor id is an OEM's (erratum 18).
    let apc = m.add(root, 1, 0, Spec::bridge(PciId::new(0x1462, 0x9602)));
    let below = m.child(apc);
    m.add(below, 0, 0, msi_ep(PciId::new(0x10de, 0x0640)));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    let apc = topo.find(PciId::new(0x1462, 0x9602)).unwrap();
    assert!(apc.quirks.contains(Quirks::NO_MSI_BELOW));
    let ep = topo.find(PciId::new(0x10de, 0x0640)).unwrap();
    assert!(ep.quirks.contains(Quirks::NO_MSI));
    assert!(
        !topo
            .find(PciId::new(AMD, 0x9600))
            .unwrap()
            .quirks
            .contains(Quirks::NO_MSI)
    );
}

#[test]
fn msi_intx_disable_bug_leaves_intx_alone() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    // tg3 5714.
    let tg3 = m.add(root, 2, 0, msi_ep(PciId::new(0x14e4, 0x1668)));
    let plain = m.add(root, 3, 0, msi_ep(PciId::new(0x14e4, 0x1659)));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    for (bdf, f, bug) in [
        (Bdf::new(0, 2, 0), tg3, true),
        (Bdf::new(0, 3, 0), plain, false),
    ] {
        let d = dev(&ctrl, &topo, bdf);
        assert_eq!(d.quirks().contains(Quirks::MSI_INTX_DISABLE_BUG), bug);
        d.msi_enable(msg(), 1).unwrap();
        let intx_off = peek(&sim, f, 4, 2) & 0x0400 != 0;
        assert_eq!(intx_off, !bug, "{bdf}");
        d.msi_disable().unwrap();
        assert_eq!(peek(&sim, f, 4, 2) & 0x0400, 0);
    }
}

fn sb700_world(smbus_rev: u8) -> Topo {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    m.add(
        root,
        0x14,
        0,
        Spec::endpoint(PciId::new(ATI, 0x4385), 0x0c_0500).revision(smbus_rev),
    );
    m.add(root, 0x12, 0, msi_ep(PciId::new(ATI, 0x4397)));
    m.add(root, 0x13, 0, msi_ep(PciId::new(ATI, 0x4392)));
    let (sim, ctrl) = world(m);
    bring_up(&sim, &ctrl)
}

#[test]
fn sb700_msi_intx_erratum_follows_the_smbus_revision() {
    // quirk_msi_intx_disable_ati_bug(): SMBus revision 0x30..0x3a.
    let topo = sb700_world(0x3a);
    assert!(
        topo.find(PciId::new(ATI, 0x4392))
            .unwrap()
            .quirks
            .contains(Quirks::MSI_INTX_DISABLE_BUG)
    );
    // Not one of the listed functions.
    assert_eq!(
        topo.find(PciId::new(ATI, 0x4397)).unwrap().quirks,
        Quirks::NONE
    );
    // Fixed from A21 (0x3b).
    let topo = sb700_world(0x3b);
    assert_eq!(
        topo.find(PciId::new(ATI, 0x4392)).unwrap().quirks,
        Quirks::NONE
    );
}

#[test]
fn d3hot_delays_follow_the_quirks() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    // Ryzen xHCI (20 ms), Lynxpoint-H xHCI (none), anything else (10 ms).
    m.add(root, 2, 0, msi_ep(PciId::new(AMD, 0x15e0)));
    m.add(root, 3, 0, msi_ep(PciId::new(0x8086, 0x8c31)));
    m.add(root, 4, 0, msi_ep(PciId::new(0x8086, 0x1e31)));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    for (d, want) in [(2, ms(20)), (3, Duration::ZERO), (4, ms(10))] {
        let d = dev(&ctrl, &topo, Bdf::new(0, d, 0));
        assert_eq!(d.d3hot_delay(), want);
        let t0 = sim.now();
        sim.run(d.set_power_state(&sim, PowerState::D3hot)).unwrap();
        assert_eq!(sim.now() - t0, want);
        let t0 = sim.now();
        sim.run(d.set_power_state(&sim, PowerState::D0)).unwrap();
        assert!(sim.now() - t0 >= want);
    }
}

#[test]
fn flr_of_an_intel_750_waits_250ms_more() {
    let nvme_flr = |id| {
        Spec::endpoint(id, 0x01_0802)
            .bar(0, BarKind::Mem64 { prefetch: false }, 0x4000)
            .pm(0xc803)
            .pcie(PortType::Endpoint, DEVCAP_FLR, lnkcap(0), None)
    };
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    m.add(root, 2, 0, nvme_flr(PciId::new(0x8086, 0x0953)));
    m.add(root, 3, 0, nvme_flr(PciId::new(0x8086, 0x0954)));
    m.add(root, 4, 0, nvme_flr(PciId::new(0x144d, 0xa804)));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    let flr_time = |d: u8| {
        let d = dev(&ctrl, &topo, Bdf::new(0, d, 0));
        let t0 = sim.now();
        sim.run(d.flr(&sim)).unwrap();
        sim.now() - t0
    };
    let quirked = flr_time(2);
    let plain = flr_time(3);
    assert!(quirked >= plain + ms(250), "{quirked:?} vs {plain:?}");
    // The Samsung SM961 is flagged for its NVMe driver to disable first.
    assert!(
        dev(&ctrl, &topo, Bdf::new(0, 4, 0))
            .quirks()
            .contains(Quirks::NVME_DISABLE_BEFORE_FLR)
    );
}

fn aspm_world(ep: PciId) -> (S, Ctrl, Topo) {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    let rp = m.add(root, 2, 0, root_port(1, None));
    let below = m.child(rp);
    m.add(
        below,
        0,
        0,
        Spec::endpoint(ep, 0x02_0000)
            .bar(0, BarKind::Mem32 { prefetch: false }, 0x1000)
            .pm(0xc803)
            .pcie(PortType::Endpoint, 0x0000_0001, lnkcap(0), None),
    );
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    (sim, ctrl, topo)
}

#[test]
fn aspm_l0s_is_never_offered_on_an_82575_link() {
    let want = LinkState::L0S | LinkState::L1;
    // A plain endpoint: both.
    let (_sim, ctrl, topo) = aspm_world(PciId::new(0x8086, 0x10d3));
    let up = dev(&ctrl, &topo, Bdf::new(0, 2, 0));
    let down = dev(&ctrl, &topo, Bdf::new(1, 0, 0));
    assert!(
        pci::aspm::read(&up, &down, false)
            .unwrap()
            .capable
            .contains(want)
    );
    // 82575EB (quirk_disable_aspm_l0s()): L1 only.
    let (_sim, ctrl, topo) = aspm_world(PciId::new(0x8086, 0x10d6));
    let up = dev(&ctrl, &topo, Bdf::new(0, 2, 0));
    let down = dev(&ctrl, &topo, Bdf::new(1, 0, 0));
    let cap = pci::aspm::read(&up, &down, false).unwrap().capable;
    assert!(!cap.intersects(LinkState::L0S));
    assert!(cap.contains(LinkState::L1));
    let got = pci::aspm::configure(&up, &down, want, false).unwrap();
    assert!(!got.intersects(LinkState::L0S));
    assert!(got.contains(LinkState::L1));
    // ASM1083 bridge (quirk_disable_aspm_l0s_l1()): neither.
    let (_sim, ctrl, topo) = aspm_world(PciId::new(0x1b21, 0x1080));
    let up = dev(&ctrl, &topo, Bdf::new(0, 2, 0));
    let down = dev(&ctrl, &topo, Bdf::new(1, 0, 0));
    let got = pci::aspm::configure(&up, &down, want, false).unwrap();
    assert!(!got.intersects(want));
}

#[test]
fn pericom_retrain_clears_rl_again() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    let port = |id| Spec::bridge(id).pcie(PortType::RootPort, 0x0000_8001, lnkcap(1), None);
    let pericom = m.add(root, 2, 0, port(PciId::new(0x12d8, 0xe111)));
    let plain = m.add(root, 3, 0, port(REDHAT_ROOT_PORT));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    for (f, d, writes) in [(pericom, 2, 2), (plain, 3, 1)] {
        let exp = sim.with_device(|m, _| m.caps(f)).exp.unwrap();
        let lnkctl = Bdf::new(0, d, 0).ecam_offset() + usize::from(exp) + 0x10;
        sim.clear_trace();
        sim.run(dev(&ctrl, &topo, Bdf::new(0, d, 0)).retrain_link(&sim))
            .unwrap();
        let t = sim.trace();
        let w: Vec<u64> = trace::writes(&t, lnkctl)
            .into_iter()
            .map(|(_, v)| v)
            .collect();
        assert_eq!(w.len(), writes, "{w:x?}");
        assert_ne!(w[0] & 0x20, 0, "RL set");
        if writes == 2 {
            assert_eq!(w[1] & 0x20, 0, "RL cleared again");
        }
    }
}

#[test]
fn marvell_sata_dma_alias_is_function_1() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    m.add(
        root,
        5,
        0,
        Spec::endpoint(PciId::new(0x1b4b, 0x9172), 0x01_0601).bar(
            5,
            BarKind::Mem32 { prefetch: false },
            0x800,
        ),
    );
    m.add(
        root,
        6,
        0,
        msi_ep(PciId::new(0x1180, 0xe832)).multifunction(),
    );
    m.add(root, 6, 2, msi_ep(PciId::new(0x1180, 0xe832)));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    let alias = |b| topo.find_bdf(b).unwrap().dma_alias();
    assert_eq!(alias(Bdf::new(0, 5, 0)), Some(Bdf::new(0, 5, 1)));
    // Ricoh: function 0 of the slot; function 0 itself has no alias.
    assert_eq!(alias(Bdf::new(0, 6, 2)), Some(Bdf::new(0, 6, 0)));
    assert_eq!(alias(Bdf::new(0, 6, 0)), None);
    let _ = ctrl;
}

#[test]
fn thunderbolt_hotplug_ports_do_not_use_msi() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    let port = |id, slot: Option<u16>| {
        Spec::bridge(id).msi(0, false).pcie(
            PortType::Downstream,
            0x0000_8001,
            lnkcap(1),
            slot.map(sltcap),
        )
    };
    m.add(root, 2, 0, port(PciId::new(0x8086, 0x1513), Some(1)));
    m.add(root, 3, 0, port(PciId::new(0x8086, 0x1513), None));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    let q = |d| topo.find_bdf(Bdf::new(0, d, 0)).unwrap().quirks;
    assert!(q(2).contains(Quirks::NO_MSI));
    assert!(!q(3).contains(Quirks::NO_MSI));
    let _ = (sim, ctrl);
}

const HANG: Duration = Duration::from_secs(600);

/// Bring-up of the SB700 SATA world with the function gone after `k`
/// configuration accesses: the classes recorded and the access count.
fn sata_run(k: u64) -> (Result<Vec<u32>, pci::Error>, u64) {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    m.add(root, 0x11, 0, sb700_sata_ide());
    let len = m.ecam_len();
    let sim = Sim::new(m, DMA_BASE);
    let plan = Removal::after(k);
    let ecam = Ecam::with_len(Faulty::new(sim.mmio(), &plan), len);
    let ctrl = Controller::new(&ecam, config()).expect("attach touches nothing");
    let mut topo = Topo::new();
    let r = sim
        .run_within(HANG, ctrl.bring_up(&sim, &mut topo))
        .unwrap_or_else(|| panic!("pci: bring-up with the SATA function gone after {k} hung"));
    (
        r.map(|_| topo.iter().map(|f| f.header.class).collect()),
        plan.accesses(),
    )
}

#[test]
fn surprise_removal_during_the_sata_mode_switch() {
    let (clean, total) = sata_run(u64::MAX);
    assert_eq!(clean, Ok(vec![0x01_0601]));
    for k in 0..total {
        match sata_run(k).0 {
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "gone after {k}/{total}: {e:?}"),
            // Never an IDE-class record of a function caught half-switched.
            Ok(classes) => assert!(
                classes.iter().all(|&c| c == 0x01_0601),
                "gone after {k}/{total}: {classes:x?}"
            ),
        }
    }
}

#[test]
fn i210_rom_bar_is_placed_even_while_disabled() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    let rom_ep = |id| {
        Spec::endpoint(id, 0x02_0000)
            .bar(0, BarKind::Mem32 { prefetch: false }, 0x2_0000)
            .rom(0x8000)
    };
    let i210 = m.add(root, 2, 0, rom_ep(PciId::new(0x8086, 0x1533)));
    let other = m.add(root, 3, 0, rom_ep(PciId::new(0x8086, 0x10d3)));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    let rom = |b| topo.find_bdf(b).unwrap().rom.unwrap();
    assert!(!rom(Bdf::new(0, 2, 0)).enabled);
    let placed = rom(Bdf::new(0, 2, 0)).res.addr.expect("assigned") as u32;
    // rom_bar_overlap: written although not enabled, enable bit clear.
    assert_eq!(peek(&sim, i210, 0x30, 4), placed);
    // Without the quirk a disabled ROM BAR is not touched (Matrox rule).
    assert_eq!(peek(&sim, other, 0x30, 4) & !0x7ff, 0);
}

#[test]
fn bcm5719_a0_read_requests_are_cut_to_2048_at_enable() {
    let tg3 = |rev| {
        Spec::endpoint(PciId::new(0x14e4, 0x1657), 0x02_0000)
            .bar(0, BarKind::Mem64 { prefetch: true }, 0x1_0000)
            .pcie(PortType::Endpoint, 0x0000_0001, lnkcap(0), None)
            .vendor_reg(0xf4, rev, 0)
    };
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    m.add(root, 2, 0, tg3(0x0571_9000));
    m.add(root, 3, 0, tg3(0x0571_9001));
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    for (d, want) in [(2, 2048), (3, 4096)] {
        let d = dev(&ctrl, &topo, Bdf::new(0, d, 0));
        d.set_readrq(4096).unwrap();
        d.enable(true, false).unwrap();
        assert_eq!(d.readrq(), Ok(want));
    }
    let _ = sim;
}

#[test]
fn amd_dwc3_usb_is_recorded_as_a_usb_device_controller() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    let dwc = m.add(
        root,
        2,
        0,
        Spec::endpoint(PciId::new(AMD, 0x7912), 0x0c_0330),
    );
    m.add(
        root,
        3,
        0,
        Spec::endpoint(PciId::new(AMD, 0x7914), 0x0c_0330),
    );
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    assert_eq!(
        topo.find(PciId::new(AMD, 0x7912)).unwrap().header.class,
        0x0c_03fe
    );
    assert_eq!(
        topo.find(PciId::new(AMD, 0x7914)).unwrap().header.class,
        0x0c_0330
    );
    // A software override: configuration space still says xHCI.
    assert_eq!(peek(&sim, dwc, 8, 4) >> 8, 0x0c_0330);
}

#[test]
fn nvidia_gpu_hda_function_is_enabled() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    let gpu = m.add(
        root,
        2,
        0,
        Spec::endpoint(PciId::new(0x10de, 0x1c82), 0x03_0000).vendor_reg(0x488, 0x10, u32::MAX),
    );
    let old = m.add(
        root,
        3,
        0,
        Spec::endpoint(PciId::new(0x10de, 0x0640), 0x03_0000).vendor_reg(0x488, 0x10, u32::MAX),
    );
    let (sim, ctrl) = world(m);
    let _topo = bring_up(&sim, &ctrl);
    assert_eq!(peek(&sim, gpu, 0x488, 4), 0x10 | 1 << 25);
    // Before the GeForce 320M there is no HDA function to enable.
    assert_eq!(peek(&sim, old, 0x488, 4), 0x10);
}
