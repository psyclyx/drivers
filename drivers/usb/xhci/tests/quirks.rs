//! Quirk application observable through the model.

// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
mod common;

use core::time::Duration;

use common::Harness;
use hw::DmaBuffer;
use hw::PciId;
use sim::Access;
use xhci::quirks::{Quirks, device, pci_quirks, vendor};
use xhci::wire::usb::SetupPacket;
use xhci::wire::{Command, TrbType};
use xhci_model::{DeviceSpeed, ModelConfig, Record};

#[test]
fn nec_host_rings_command_doorbell_after_start() {
    let mut h = Harness::new(ModelConfig::default(), Quirks::NEC_HOST, 1, 256);
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    let db = h.ctrl.capabilities().db_base();
    let rang = sim
        .trace()
        .iter()
        .any(|a| matches!(a, Access::Write { offset, value, .. } if *offset == db && *value == 0));
    assert!(rang);
    assert!(
        h.sim
            .with_device(|m, _| m.records.contains(&Record::Doorbell(0, 0)))
    );
    assert!(sim.run(h.command(Command::NoOp)).is_ok());
}

#[test]
fn intel_host_delays_after_hcrst() {
    let h = Harness::new(ModelConfig::default(), Quirks::INTEL_HOST, 1, 256);
    let sim = h.sim.clone();
    sim.run(h.ctrl.bios_handoff(&sim, false)).unwrap();
    sim.run(h.ctrl.halt(&sim)).unwrap();
    sim.clear_trace();
    let t0 = sim.now();
    sim.run(h.ctrl.reset(&sim)).unwrap();
    // The first read after writing HCRST comes at least 1 ms later.
    let trace = sim.trace();
    let hcrst_write = trace
        .iter()
        .position(|a| matches!(a, Access::Write { .. }))
        .unwrap();
    assert!(
        trace[hcrst_write + 1..]
            .iter()
            .any(|a| matches!(a, Access::Read { .. }))
    );
    assert!(sim.now() - t0 >= Duration::from_millis(1));
}

#[test]
fn write_64_hi_lo_orders_erstba() {
    let mut h = Harness::new(ModelConfig::default(), Quirks::WRITE_64_HI_LO, 1, 256);
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    let rt = h.ctrl.capabilities().rt_base();
    let writes: Vec<(usize, u64)> = sim
        .trace()
        .into_iter()
        .filter_map(|a| match a {
            Access::Write { offset, value, .. } if (offset == rt + 0x30 || offset == rt + 0x34) => {
                Some((offset, value))
            }
            _ => None,
        })
        .collect();
    // High dword first, then low, each as a 32-bit write.
    assert_eq!(writes.len(), 2, "{writes:?}");
    assert_eq!(writes[0].0, rt + 0x34);
    assert_eq!(writes[1].0, rt + 0x30);
    assert!(sim.run(h.command(Command::NoOp)).is_ok());
}

#[test]
fn link_trb_quirk_chains_every_link() {
    let h = Harness::new(ModelConfig::default(), Quirks::LINK_TRB_QUIRK, 2, 8);
    let ring = h.cmd_ring.ring();
    assert!(ring.read_trb(7).chain());
    assert!(ring.read_trb(15).chain());
    let plain = Harness::new(ModelConfig::default(), Quirks::NONE, 2, 8);
    assert!(!plain.cmd_ring.ring().read_trb(7).chain());
}

#[test]
fn etron_host_pads_setup_before_link_on_superspeed() {
    let mut h = Harness::new(ModelConfig::default(), Quirks::ETRON_HOST, 2, 4);
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    h.attach(3, DeviceSpeed::Super);
    sim.run(h.wait_port_event(3)).unwrap();
    let dev = sim.run(h.enumerate_checked(3)).unwrap();
    // Enumeration ended with a 2-TRB SET_CONFIGURATION, leaving the enqueue
    // one slot before a link on these 4-TRB segments; the next Setup would
    // sit right before the link, so a No Op is inserted first.
    let buf = h.sim.alloc(64, 64);
    let d = sim
        .run(h.control(
            dev.slot,
            SetupPacket::get_descriptor(1, 0, 0, 18),
            buf.bus_addr(),
        ))
        .unwrap();
    assert_eq!(d.transferred, 18);
    let ring = &h.slots[&dev.slot].eps[&1];
    let mut noops = 0;
    for i in 0..ring.ring().index().total() {
        if ring.ring().read_trb(i).trb_type() == Some(TrbType::NoOp) {
            noops += 1;
        }
    }
    assert!(noops >= 1, "no padding No Op found");
    let plain_quirks = pci_quirks(PciId::new(vendor::ETRON, device::ETRON_EJ168), 0, 0x100);
    assert!(plain_quirks.contains(Quirks::ETRON_HOST));
}

#[test]
fn no_64bit_support_reports_32bit_addressing() {
    let h = Harness::new(ModelConfig::default(), Quirks::NO_64BIT_SUPPORT, 1, 256);
    assert!(h.ctrl.capabilities().ac64());
    assert!(!h.ctrl.ac64());
}

#[test]
fn broken_port_ped_ignores_disable() {
    let mut h = Harness::new(ModelConfig::default(), Quirks::BROKEN_PORT_PED, 1, 256);
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    h.attach(1, DeviceSpeed::High);
    sim.run(h.wait_port_event(1)).unwrap();
    sim.run(h.ctrl.port(1).reset(&sim)).unwrap();
    h.ctrl.port(1).disable();
    assert!(h.ctrl.port(1).read().is_set(xhci::Portsc::PED));
}

#[test]
fn mtk_host_uses_1_0_td_size_on_0_96() {
    assert_eq!(xhci::wire::td_size(0x96, true, 0, 1024, 4096, 512, true), 8);
    assert_eq!(
        xhci::wire::td_size(0x96, false, 0, 1024, 4096, 512, true),
        4
    );
    assert_eq!(
        xhci::wire::td_size(0x100, false, 0, 1024, 4096, 512, true),
        6
    );
}
