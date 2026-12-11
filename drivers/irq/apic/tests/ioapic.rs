//! The I/O APIC: routing, masking, level and edge delivery through the
//! local APIC, both EOI paths, `clear_IO_APIC`, save/restore.

mod common;

use apic::regs::{IO_APIC_DATA, IO_APIC_EOI, IO_APIC_INDEX, Rte};
use apic::wire::inti::PCI_DEFAULT;
use apic::{DeliveryMode, Error, Invalid, IoApic, Polarity, Route, Trigger, Unsupported};
use apic_model::{Fault, IOAPIC_BASE, ModelConfig};
use common::*;
use hw::{Level, Window};
use sim::Access;

const DATA: usize = IOAPIC_BASE + IO_APIC_DATA.offset;
const INDEX: usize = IOAPIC_BASE + IO_APIC_INDEX.offset;
const EOI: usize = IOAPIC_BASE + IO_APIC_EOI.offset;

fn line(w: &World, pin: u8, high: bool) {
    w.sim.with_device(|m, _| m.set_line(pin, high));
}

/// The (index, data) pairs written, in order.
fn indexed_writes(t: &[Access]) -> Vec<(u64, u64)> {
    let mut out = Vec::new();
    let mut idx = None;
    for a in t {
        if let Access::Write { offset, value, .. } = a {
            if *offset == INDEX {
                idx = Some(*value);
            } else if *offset == DATA {
                out.push((idx.unwrap(), *value));
            }
        }
    }
    out
}

#[test]
fn level_pin_round_trip_with_broadcast_eoi() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let (trig, pol) = PCI_DEFAULT;
    let pin = w.io.route_gsi(16, 0x41, 0, trig, pol).unwrap();
    assert_eq!(pin, 16);
    let r = w.io.route(pin).unwrap();
    assert!(r.masked, "level routes start masked");
    assert_eq!((r.trigger, r.polarity), (Trigger::Level, Polarity::Low));
    // Active low: driving the line low asserts it, but it is masked.
    line(&w, pin, false);
    assert!(!w.apic.irr(0x41));
    w.io.unmask(pin).unwrap();
    assert!(w.apic.irr(0x41) && w.apic.tmr(0x41));
    assert!(w.io.is_active(pin).unwrap());
    assert_eq!(accept(&w.sim, 0), Some(0x41));
    line(&w, pin, true); // the handler quiets the device
    assert!(!w.apic.eoi_level(0x41), "TMR set: the broadcast EOI did it");
    assert!(!w.io.is_active(pin).unwrap());
    assert_eq!(w.sim.with_device(|m, _| m.ioapic_eois()), 0);
    // Mask: low word with the mask bit, then the sync read.
    w.sim.clear_trace();
    w.io.mask(pin).unwrap();
    let t = w.sim.trace();
    assert!(matches!(t.last(), Some(Access::Read { offset, .. }) if *offset == DATA));
    assert!(w.sim.with_device(|m, _| m.rte(pin)).is_set(Rte::MASKED));
    line(&w, pin, false);
    assert!(!w.apic.irr(0x41));
}

#[test]
fn level_delivered_as_edge_needs_the_ioapic_eoi() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim.with_device(|m, _| m.inject(Fault::LevelAsEdge(17)));
    w.io.route_gsi(17, 0x42, 0, Trigger::Level, Polarity::High)
        .unwrap();
    w.io.unmask(17).unwrap();
    line(&w, 17, true);
    assert!(w.apic.irr(0x42) && !w.apic.tmr(0x42));
    assert_eq!(accept(&w.sim, 0), Some(0x42));
    line(&w, 17, false);
    assert!(w.apic.eoi_level(0x42), "edge in TMR: misrouted");
    assert!(w.io.is_active(17).unwrap(), "remote IRR still set");
    w.sim.clear_trace();
    w.io.eoi(17, 0x42).unwrap();
    assert_eq!(writes(&w.sim.trace(), EOI), [(sim::Width::W32, 0x42)]);
    assert!(!w.io.is_active(17).unwrap());
}

#[test]
fn version_0x11_eoi_by_edge_rewrite() {
    let model = ModelConfig {
        ioapic_version: 0x11,
        ..ModelConfig::default()
    };
    let mut w = world(model);
    bring_up(&mut w);
    assert!(!w.io.has_eoi_register());
    w.sim.with_device(|m, _| m.inject(Fault::LevelAsEdge(5)));
    w.io.set_route(
        5,
        Route {
            masked: false,
            ..Route::fixed(0x43, 0, Trigger::Level, Polarity::High)
        },
    )
    .unwrap();
    line(&w, 5, true);
    accept(&w.sim, 0);
    line(&w, 5, false);
    assert!(w.apic.eoi_level(0x43));
    w.sim.clear_trace();
    w.io.eoi(5, 0x43).unwrap();
    let t = w.sim.trace();
    assert_eq!(count_writes(&t, EOI), 0);
    let ws = indexed_writes(&t);
    // Masked edge entry (high word first), then the original back; the
    // read-only remote IRR bit goes back as read, as in Linux.
    assert_eq!(ws.len(), 4);
    assert_eq!(ws[0].0, 0x1b);
    assert_eq!(ws[1], (0x1a, 0x1_4043));
    assert_eq!(ws[3], (0x1a, 0xc043));
    assert!(!w.io.is_active(5).unwrap());
    let e = w.sim.with_device(|m, _| m.rte(5));
    assert!(e.is_set(Rte::IS_LEVEL) && !e.is_set(Rte::MASKED));
}

#[test]
fn edge_pins_fire_on_rising_edges_only() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.io.route_gsi(2, 0x30, 0, Trigger::Edge, Polarity::High)
        .unwrap();
    // Edge routes are written unmasked (the irq core masks them if they fire).
    w.sim.clear_trace();
    w.io.set_route(2, Route::fixed(0x30, 0, Trigger::Edge, Polarity::High))
        .unwrap();
    let ws = indexed_writes(&w.sim.trace());
    assert_eq!(ws, [(0x15, 0), (0x14, 0x30)], "high word first");
    line(&w, 2, true);
    assert!(w.apic.irr(0x30) && !w.apic.tmr(0x30));
    assert_eq!(accept(&w.sim, 0), Some(0x30));
    w.apic.eoi();
    line(&w, 2, true); // still high: no new edge
    assert!(!w.apic.irr(0x30));
    line(&w, 2, false);
    w.io.mask(2).unwrap();
    line(&w, 2, true); // an edge while masked is lost
    w.io.unmask(2).unwrap();
    assert!(!w.apic.irr(0x30));
    assert!(
        !w.io.is_active(2).unwrap(),
        "remote IRR means nothing for edge"
    );
}

#[test]
fn clear_io_apic_unsticks_and_reports() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    // Firmware left pin 9 level, unmasked, fired and never EOId.
    w.io.set_route(
        9,
        Route {
            masked: false,
            ..Route::fixed(0x49, 0, Trigger::Level, Polarity::High)
        },
    )
    .unwrap();
    line(&w, 9, true);
    assert!(w.io.is_active(9).unwrap());
    // An SMI pin is left alone.
    let mut smi = Route::fixed(0, 0, Trigger::Edge, Polarity::High);
    smi.mode = DeliveryMode::Smi;
    w.io.set_route(10, smi).unwrap();
    w.io.clear_all(&w.sim).unwrap();
    let e = w.sim.with_device(|m, _| m.rte(9));
    assert_eq!(e.0, Rte(0).with(Rte::MASKED, 1).0);
    assert_eq!(w.sim.with_device(|m, _| m.ioapic_eois()), 1);
    assert_eq!(w.io.route(10).unwrap().mode, DeliveryMode::Smi);

    // A remote IRR that will not clear.
    w.sim
        .with_device(|m, _| m.inject(Fault::RemoteIrrStuck(11)));
    w.io.set_route(
        11,
        Route {
            masked: false,
            ..Route::fixed(0x4b, 0, Trigger::Level, Polarity::High)
        },
    )
    .unwrap();
    line(&w, 11, true);
    assert_eq!(
        w.io.clear_pin(11),
        Err(Error::Device(apic::Fault::RemoteIrrStuck { pin: 11 }))
    );
    assert!(
        w.sim.logs().is_empty(),
        "clear_pin reports through its error"
    );
    assert_eq!(
        w.io.clear_all(&w.sim),
        Err(Error::Device(apic::Fault::RemoteIrrStuck { pin: 11 }))
    );
    assert!(
        w.sim
            .logs()
            .iter()
            .any(|(l, s)| *l == Level::Error && s.contains("unable to reset IRR for pin 11"))
    );
}

#[test]
fn virtual_wire_entry_and_extint_search() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    assert_eq!(w.io.find_extint(), None);
    w.io.restore_virtual_wire(0, w.apic.id()).unwrap();
    assert_eq!(w.io.find_extint(), Some(0));
    assert_eq!(w.sim.with_device(|m, _| m.rte(0)).0, 0x700);
    line(&w, 0, true);
    assert_eq!(w.sim.with_device(|m, _| m.extints(0)), 1);
}

#[test]
fn save_mask_restore() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.io.set_route(3, Route::fixed(0x33, 0, Trigger::Edge, Polarity::High))
        .unwrap();
    let mut saved = [Rte(0); 24];
    assert_eq!(
        w.io.save(&mut saved[..4]),
        Err(Invalid::BufferTooSmall { need: 24, have: 4 }.into())
    );
    w.io.save(&mut saved).unwrap();
    assert_eq!(saved[3].0, 0x33);
    w.io.mask_saved(&saved).unwrap();
    assert!(w.io.route(3).unwrap().masked);
    w.io.restore(&saved).unwrap();
    assert!(!w.io.route(3).unwrap().masked);
    assert_eq!(
        w.io.restore(&saved[..1]),
        Err(Invalid::BufferTooSmall { need: 24, have: 1 }.into())
    );
}

#[test]
fn ids_and_argument_checks() {
    let mut w = world(ModelConfig {
        ioapic_id: 2,
        ..ModelConfig::default()
    });
    assert_eq!(w.io.id(), 2);
    w.io.set_id(5).unwrap();
    assert_eq!((w.io.id(), w.sim.with_device(|m, _| m.ioapic_id())), (5, 5));
    // The model keeps four ID bits: 0x15 does not stick.
    assert_eq!(w.io.set_id(0x15), Err(Unsupported::IoApicIdFixed.into()));
    assert_eq!(
        w.io.read_entry(24),
        Err(Invalid::Pin {
            pin: 24,
            entries: 24
        }
        .into())
    );
    let mut r = Route::fixed(0x40, 0, Trigger::Edge, Polarity::High);
    r.mode = DeliveryMode::StartUp;
    assert_eq!(w.io.set_route(1, r), Err(Invalid::DeliveryMode.into()));
    let far = Route::fixed(0x40, 0x300, Trigger::Edge, Polarity::High);
    assert_eq!(
        w.io.set_route(1, far),
        Err(Invalid::Dest { id: 0x300 }.into())
    );
    assert_eq!(
        w.io.route_gsi(40, 0x40, 0, Trigger::Edge, Polarity::High),
        Err(Invalid::Pin {
            pin: 40,
            entries: 24
        }
        .into())
    );
    // With a hypervisor's extended destination ID the entry takes it.
    let ext = IoApic::new(Window::new(w.sim.mmio(), IOAPIC_BASE), 24, true).unwrap();
    ext.set_route(1, far).unwrap();
    assert_eq!(ext.route(1).unwrap().dest, 0x300);
    assert_eq!(ext.pin_of(24), Some(0));
}
