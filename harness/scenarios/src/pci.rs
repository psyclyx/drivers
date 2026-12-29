//! The PCI core through `halos-pci` against QEMU's PCIe host bridge, with
//! a `pcie-root-port` (hotplug slot) and a `pci-testdev` behind it.
//!
//! * `pci_port_services`: enumerate the whole hierarchy with `halos-pci`
//!   (keeping the harness's bus numbers and BARs, `Config::reassign =
//!   false`) and check it finds every function the harness found, at the
//!   same BDF with the same BAR addresses; then, on the root port: read
//!   the link, decode the slot, run slot commands through the
//!   command-completed handshake, enable AER root reporting and ACS; and
//!   reset the secondary bus, wait for the test device to come back, find
//!   its BAR cleared, and program it again. MSI-X is programmed through
//!   the root port's own table (in its BAR0), read back and disabled.

use halos::pure::drivers::hw::hal::block_on;
use halos::pure::drivers::hw::{PciConfig, PciId};
use halos::pure::drivers::pci::assign::HostWindows;
use halos::pure::drivers::pci::ctrl::{Config, Controller};
use halos::pure::drivers::pci::error::Reset;
use halos::pure::drivers::pci::hotplug::SlotPort;
use halos::pure::drivers::pci::topology::Topology;
use halos::pure::drivers::pci::wire::Range;
use halos::pure::drivers::pci::wire::hotplug::Indicator;
use halos::pure::drivers::{hw, pci};

use crate::ctx::Ctx;
use crate::runner::Result;
use crate::{ensure, fail, println, skip};

/// QEMU's generic PCIe root port.
const ROOT_PORT: PciId = PciId::new(0x1b36, 0x000c);
/// QEMU's `pci-testdev`.
const TESTDEV: PciId = PciId::new(0x1b36, 0x0005);
/// `VIRT_PCIE_MMIO` with `highmem=off` ([`crate::board`]).
const MMIO: Range = Range::new(0x1000_0000, 0x3efe_ffff);

/// Enumerate, cross-check, exercise the root port.
pub fn port_services(ctx: &mut Ctx) -> Result {
    let host = HostWindows {
        io: None,
        mem: Some(MMIO),
        pref: None,
        pref_is_64: false,
    };
    let mut cfg = Config::new(0, ctx.cfg.max_bus(), host);
    cfg.reassign = false;
    let pci = match Controller::new(ctx.cfg, cfg) {
        Ok(c) => c,
        Err(e) => fail!("attach: {e}"),
    };
    // A second, independent scan of the hierarchy the harness's bring-up
    // programmed: keeping firmware's (here: the bring-up's) layout, it must
    // read back every function at the same BDF with the same BARs.
    let mut topo = Topology::<48>::new();
    let max = match block_on(pci.enumerate(&ctx.hal, &mut topo), || {}) {
        Ok(m) => m,
        Err(e) => fail!("enumerate: {e}"),
    };
    println!(
        "  halos-pci: {} functions on buses 00-{max:02x} (bring-up: {})",
        topo.len(),
        ctx.pci.len()
    );
    ensure!(topo.overflow() == 0, "topology store overflowed");
    for d in ctx.pci.iter() {
        let bdf = d.bdf;
        let Some(f) = topo.find_bdf(bdf) else {
            fail!("{bdf} {:?} not found on rescan", d.id());
        };
        ensure!(f.id() == d.id(), "{bdf}: id {:?} vs {:?}", f.id(), d.id());
        for (n, bar) in f.bars.iter().enumerate() {
            if let Some(want) = d.bar_mem(n) {
                ensure!(
                    bar.mem() == Some(want),
                    "{bdf} BAR{n}: rescan {:?} vs bring-up {want:?}",
                    bar.mem()
                );
            }
        }
    }
    // The root port and the device behind it.
    let Some(rp) = topo
        .iter()
        .find(|f| f.id() == ROOT_PORT && f.bridge.is_some())
        .copied()
    else {
        skip!("no pcie-root-port on the bus");
    };
    let b = rp.bridge.unwrap_or(pci::topology::BridgeInfo::new(
        pci::wire::bridge::BusNumbers::default(),
    ));
    println!(
        "  root port {}: buses {:02x}-{:02x}, hotplug {}, caps msi {:?} aer {:?} acs {:?} dpc {:?}",
        rp.bdf,
        b.buses.secondary,
        b.buses.subordinate,
        b.hotplug,
        rp.caps.msi,
        rp.caps.aer,
        rp.caps.acs,
        rp.caps.dpc
    );
    let Some(td) = topo
        .on_bus(b.buses.secondary)
        .find(|f| f.id() == TESTDEV)
        .copied()
    else {
        fail!("no pci-testdev behind {}", rp.bdf);
    };
    let port = pci.device(&rp);
    let dev = pci.device(&td);
    let link = match port.link_status() {
        Ok(l) => l,
        Err(e) => fail!("link status: {e}"),
    };
    println!(
        "  link: active {} x{} {:?}; testdev {} BAR0 {:x?}",
        link.active,
        link.width,
        link.speed,
        td.bdf,
        td.bar_mem(0)
    );
    ensure!(link.width > 0, "link has no lanes");
    // The slot: QEMU's root port is hotplug capable with a populated slot.
    let Some(exp) = rp.pcie else {
        fail!("root port without a PCIe capability");
    };
    let mut slot = match SlotPort::new(pci.function(rp.bdf), exp, *pci.timeouts()) {
        Ok(s) => s,
        Err(e) => fail!("slot: {e}"),
    };
    let caps = slot.caps();
    println!(
        "  slot {}: hpc {} pcc {} abp {} pind {} aind {} nccs {}; present {} powered {}",
        caps.physical_slot_number,
        caps.hotplug_capable,
        caps.power_controller,
        caps.attention_button,
        caps.power_indicator,
        caps.attention_indicator,
        caps.no_command_completed,
        slot.card_present(),
        slot.powered()
    );
    ensure!(slot.card_present(), "the testdev's slot reads empty");
    let occupied = slot.init();
    ensure!(occupied, "init lost presence");
    if let Err(e) = block_on(slot.enable_notification(&ctx.hal, true), || {}) {
        fail!("enable notification: {e}");
    }
    if let Err(e) = block_on(
        slot.set_indicators(&ctx.hal, Some(Indicator::On), Some(Indicator::Off)),
        || {},
    ) {
        fail!("indicators: {e}");
    }
    if let Err(e) = block_on(slot.wait_command(&ctx.hal), || {}) {
        fail!("command completion: {e}");
    }
    let mut pfd = false;
    // The interrupt context's handle: configuration space only.
    let ev = slot.irq_handle().take_irq(&mut pfd);
    println!("  slot events after setup: {ev:?}");
    // AER on the root port, ACS.
    if rp.caps.aer.is_some() {
        if let Err(e) = port.aer_root_enable() {
            fail!("AER root enable: {e}");
        }
        // The port's shared vector: AER (and DPC, if the port has it).
        match port.take_irq() {
            Ok(irq) if irq.is_none() => {}
            Ok(irq) => println!("  port IRQ: stale {irq:?}"),
            Err(e) => fail!("port IRQ: {e}"),
        }
    }
    if rp.caps.acs.is_some() {
        match port.enable_acs(false) {
            Ok(ctl) => println!("  ACS control {ctl:#06x}"),
            Err(e) => fail!("ACS: {e}"),
        }
    }
    // MSI-X on the root port (its table is in its own BAR): program a
    // message through the table, read it back, mask and disable again.
    if let (Ok(cap), Some(bar)) = (port.msix_cap(), rp.bar_mem(0)) {
        let base = bar.start + u64::from(cap.table_offset);
        // SAFETY: the root port's BAR0 as the harness and halos-pci both
        // placed it, inside the PCIe MMIO window (device memory, MMU off),
        // touched only here for this scenario; the table is `table_bytes`.
        let regs = unsafe { crate::mmio::map("msix", base as *mut u8, cap.table_bytes()) };
        let table = hw::MsixTable::new(regs, cap.table_size);
        let msg = hw::MsiMsg {
            address: 0x0800_0040,
            data: 0x2a,
        };
        if let Err(e) = port.msix_enable(&table, &[msg]) {
            fail!("MSI-X enable: {e}");
        }
        let back = table.read_message(0);
        let on = cap.is_enabled(port.config());
        if let Err(e) = port.msix_disable(&table) {
            fail!("MSI-X disable: {e}");
        }
        println!(
            "  MSI-X: {} entries at BAR{}+{:#x}, entry 0 {back:x?}, enabled {on}",
            cap.table_size, cap.table_bir, cap.table_offset
        );
        ensure!(back == Some(msg), "MSI-X entry 0 reads {back:?}");
        ensure!(on && !cap.is_enabled(port.config()), "MSI-X enable bit");
    }
    // Secondary bus reset: the test device comes back with its BARs clear.
    let Some(bar0) = td.bar_mem(0) else {
        fail!("testdev without a memory BAR0");
    };
    let before = dev.config().read32(0x10) & !0xf;
    ensure!(u64::from(before) == bar0.start, "BAR0 reads {before:#x}");
    block_on(port.secondary_bus_reset(&ctx.hal), || {});
    if let Err(e) = block_on(
        port.wait_for_secondary_bus(&ctx.hal, &dev, Reset::BusReset),
        || {},
    ) {
        fail!("after secondary bus reset: {e}");
    }
    let after = dev.config().read32(0x10) & !0xf;
    println!("  bus reset: BAR0 {before:#x} -> {after:#x}");
    ensure!(after == 0, "secondary bus reset left BAR0 at {after:#x}");
    // Put it back from the plan (only this function: nothing else moved).
    for (i, r) in td.resources() {
        if let Some(a) = r.addr
            && let Err(e) = pci::bar::program_bar(dev.config(), td.bdf, i, r.kind, a, false)
        {
            fail!("reprogram BAR{i}: {e}");
        }
    }
    if let Err(e) = dev.enable(true, false) {
        fail!("re-enable decoding: {e}");
    }
    let again = dev.config().read32(0x10) & !0xf;
    ensure!(
        u64::from(again) == bar0.start,
        "reprogrammed BAR0 reads {again:#x}"
    );
    ensure!(!dev.is_gone(), "testdev gone after reset");
    Ok(())
}
