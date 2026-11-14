//! Device attach, port reset and the Linux enumeration sequence, at both
//! context sizes and all speeds.

mod common;

use common::Harness;
use pure_hw::DmaBuffer;
use pure_xhci::Error;
use pure_xhci::quirks::Quirks;
use pure_xhci::regs::{LinkState, Speed};
use pure_xhci::wire::usb::SetupPacket;
use pure_xhci::wire::{Command, EpState, SlotState};
use pure_xhci_model::{DeviceSpeed, ModelConfig, Record};

fn attach_and_enumerate(
    cfg: ModelConfig,
    port: u8,
    speed: DeviceSpeed,
) -> (Harness, common::Enumerated) {
    let mut h = Harness::new(cfg, Quirks::NONE, 2, 16);
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    h.attach(port, speed);
    sim.run(h.wait_port_event(port)).unwrap();
    let st = h.ctrl.port(port).status();
    assert!(st.connected && st.connect_changed(), "{st:?}");
    h.ctrl
        .port(port)
        .clear_changes(pure_xhci::Portsc::CSC.mask());
    assert!(!h.ctrl.port(port).status().connect_changed());
    let dev = sim.run(h.enumerate_checked(port)).unwrap();
    (h, dev)
}

#[test]
fn high_speed_device_on_usb2_port() {
    let (h, dev) = attach_and_enumerate(ModelConfig::default(), 1, DeviceSpeed::High);
    assert_eq!(dev.speed, Speed::High);
    assert_eq!(dev.ep0_maxp, 64);
    assert_eq!(dev.bulk_maxp, 512);
    assert_eq!((dev.bulk_out, dev.bulk_in), (2, 3));
    let out = &h.slots[&dev.slot].out;
    assert_eq!(out.slot().slot_state, SlotState::Configured);
    assert_eq!(out.slot().usb_device_address, dev.slot);
    assert_eq!(out.slot().context_entries, 3);
    assert_eq!(out.endpoint(1).ep_state, EpState::Running);
    assert_eq!(out.endpoint(2).ep_state, EpState::Running);
    assert_eq!(out.endpoint(3).max_packet_size, 512);
    let d = h.sim.with_device(|m, _| m.device(1).cloned()).unwrap();
    assert_eq!(d.address, dev.slot);
    assert_eq!(d.configuration, 1);
    // The device saw SET_ADDRESS from the controller, not from a TRB.
    assert!(
        h.sim
            .with_device(|m, _| m.records.contains(&Record::SetAddress(1, dev.slot)))
    );
    // No EP0 fix-up was needed at high speed (64 guessed, 64 real).
    let cmds = h.sim.with_device(|m, _| m.commands());
    assert!(
        !cmds.iter().any(|c| c.0 == 13),
        "unexpected Evaluate Context: {cmds:?}"
    );
}

#[test]
fn full_speed_device_needs_ep0_fixup() {
    let (h, dev) = attach_and_enumerate(ModelConfig::default(), 2, DeviceSpeed::Full);
    assert_eq!(dev.speed, Speed::Full);
    assert_eq!(dev.ep0_maxp, 8, "FS device reports 8-byte EP0");
    assert_eq!(h.slots[&dev.slot].out.endpoint(1).max_packet_size, 8);
    assert_eq!(dev.bulk_maxp, 64);
    let cmds = h.sim.with_device(|m, _| m.commands());
    // Enable Slot, Address Device (BSR), Address Device, Evaluate Context, Configure Endpoint.
    let types: Vec<u32> = cmds.iter().map(|c| c.0).collect();
    assert_eq!(types, vec![9, 11, 11, 13, 12], "{cmds:?}");
    assert!(cmds.iter().all(|c| c.2 == 1));
}

#[test]
fn superspeed_device_on_usb3_port() {
    let (h, dev) = attach_and_enumerate(ModelConfig::default(), 3, DeviceSpeed::Super);
    assert_eq!(dev.speed, Speed::Super);
    assert_eq!(dev.ep0_maxp, 512);
    assert_eq!(dev.bulk_maxp, 1024);
    let out = &h.slots[&dev.slot].out;
    assert_eq!(
        out.endpoint(3).max_burst_size,
        3,
        "bMaxBurst from the SS companion"
    );
    assert_eq!(h.ctrl.port(3).status().link, LinkState::U0);
}

#[test]
fn superspeed_plus_device() {
    let (_h, dev) = attach_and_enumerate(ModelConfig::default(), 4, DeviceSpeed::SuperPlus);
    assert_eq!(dev.speed, Speed::SuperPlus);
}

#[test]
fn low_speed_device() {
    let (_h, dev) = attach_and_enumerate(ModelConfig::default(), 1, DeviceSpeed::Low);
    assert_eq!(dev.speed, Speed::Low);
    assert_eq!(dev.ep0_maxp, 8);
}

#[test]
fn sixty_four_byte_contexts() {
    let cfg = ModelConfig {
        csz64: true,
        ..ModelConfig::default()
    };
    let (mut h, dev) = attach_and_enumerate(cfg, 1, DeviceSpeed::High);
    assert_eq!(h.ctrl.context_size(), pure_xhci::wire::ContextSize::Bytes64);
    assert_eq!(
        h.slots[&dev.slot].out.slot().slot_state,
        SlotState::Configured
    );
    let sim = h.sim.clone();
    sim.run(h.loopback(&dev, &common::pattern(3000, 1), false))
        .unwrap();
}

#[test]
fn two_devices_two_slots() {
    let mut h = Harness::new(ModelConfig::default(), Quirks::NONE, 1, 64);
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    h.attach(1, DeviceSpeed::High);
    h.attach(3, DeviceSpeed::Super);
    sim.run(h.wait_port_event(1)).unwrap();
    sim.run(h.wait_port_event(3)).unwrap();
    let a = sim.run(h.enumerate_checked(1)).unwrap();
    let b = sim.run(h.enumerate_checked(3)).unwrap();
    assert_ne!(a.slot, b.slot);
    sim.run(h.loopback(&a, &common::pattern(777, 2), false))
        .unwrap();
    sim.run(h.loopback(&b, &common::pattern(4096, 3), false))
        .unwrap();
    // Disable one slot; the other keeps working.
    sim.run(h.disable_slot(a.slot)).unwrap();
    assert_eq!(h.sim.with_device(|m, _| m.slot_state(a.slot)), None);
    sim.run(h.loopback(&b, &common::pattern(10, 4), false))
        .unwrap();
}

#[test]
fn enable_slot_exhaustion_and_errors() {
    let cfg = ModelConfig {
        max_slots: 2,
        ..ModelConfig::default()
    };
    let mut h = Harness::new(cfg, Quirks::NONE, 1, 32);
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    let s1 = sim.run(h.enable_slot(0)).unwrap();
    let s2 = sim.run(h.enable_slot(0)).unwrap();
    assert_eq!((s1, s2), (1, 2));
    let e = sim.run(h.enable_slot(0));
    assert_eq!(
        e,
        Err(Error::Command(
            pure_xhci::CompletionCode::NoSlotsAvailableError
        ))
    );
    // Address Device on a port with nothing attached: the device does not answer.
    h.alloc_slot(s1);
    let deq = h.slots[&s1].eps[&1].dequeue_pointer();
    let (slot_ctx, ep0_ctx, _) = h.ctrl.new_device_contexts(1, h.ctrl.port(1).read(), deq);
    let addr = {
        let m = h.slots.get_mut(&s1).unwrap();
        m.input.prepare_address(&slot_ctx, &ep0_ctx);
        m.input.bus_addr()
    };
    let e = sim.run(h.address_device(s1, addr, false));
    assert_eq!(
        e,
        Err(Error::Command(
            pure_xhci::CompletionCode::UsbTransactionError
        ))
    );
    // Commands on a disabled slot.
    sim.run(h.disable_slot(s2)).unwrap();
    let e = sim.run(h.command(Command::ResetDevice { slot_id: s2 }));
    assert_eq!(
        e,
        Err(Error::Command(
            pure_xhci::CompletionCode::SlotNotEnabledError
        ))
    );
    // Configure Endpoint on an unaddressed slot is a Context State Error.
    let e = sim.run(h.configure_endpoint(s1, addr, false));
    assert_eq!(
        e,
        Err(Error::Command(pure_xhci::CompletionCode::ContextStateError))
    );
}

#[test]
fn reset_device_returns_to_default() {
    let (mut h, dev) = attach_and_enumerate(ModelConfig::default(), 1, DeviceSpeed::High);
    let sim = h.sim.clone();
    sim.run(h.reset_device(dev.slot)).unwrap();
    assert_eq!(h.slots[&dev.slot].out.slot().slot_state, SlotState::Default);
    assert_eq!(
        h.sim
            .with_device(|m, _| m.endpoint_state(dev.slot, dev.bulk_in)),
        Some(0)
    );
    // Re-address and talk to it again on EP0.
    let deq = h.slots[&dev.slot].eps[&1].dequeue_pointer();
    let addr = {
        let m = h.slots.get_mut(&dev.slot).unwrap();
        m.input.prepare_address_update(deq);
        m.input.bus_addr()
    };
    sim.run(h.address_device(dev.slot, addr, false)).unwrap();
    let buf = h.sim.alloc(64, 64);
    let d = sim
        .run(h.control(
            dev.slot,
            SetupPacket::get_descriptor(1, 0, 0, 18),
            buf.bus_addr(),
        ))
        .unwrap();
    assert_eq!(d.transferred, 18);
}

#[test]
fn warm_reset_usb3_port() {
    let (h, dev) = attach_and_enumerate(ModelConfig::default(), 3, DeviceSpeed::Super);
    let sim = h.sim.clone();
    let v = sim.run(h.ctrl.port(3).warm_reset(&sim)).unwrap();
    assert!(v.is_enabled());
    assert!(
        !v.is_set(pure_xhci::Portsc::WRC),
        "WRC cleared by the driver"
    );
    // The device went back to default; the slot still thinks it is configured.
    assert_eq!(
        h.sim.with_device(|m, _| m.device(3).map(|d| d.address)),
        Some(0)
    );
    assert_eq!(
        h.slots[&dev.slot].out.slot().slot_state,
        SlotState::Configured
    );
    // Warm reset is refused on a USB 2 port.
    assert_eq!(
        sim.run(h.ctrl.port(1).warm_reset(&sim)),
        Err(Error::Invalid(pure_xhci::Invalid::NotUsb3Port(1)))
    );
}

#[test]
fn port_power_and_link_state_writes_are_neutral() {
    let mut h = Harness::default();
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    h.attach(3, DeviceSpeed::Super);
    sim.run(h.wait_port_event(3)).unwrap();
    let port = h.ctrl.port(3);
    let before = port.read();
    assert!(before.is_set(pure_xhci::Portsc::CSC));
    // Setting power must not clear the change bit or trigger a reset.
    port.set_power(true);
    let after = port.read();
    assert!(after.is_set(pure_xhci::Portsc::CSC));
    assert!(!after.is_set(pure_xhci::Portsc::PR));
    assert_eq!(after.link_state(), LinkState::U0);
    port.set_link_state(LinkState::U3);
    assert_eq!(port.read().link_state(), LinkState::U3);
    assert!(port.read().is_set(pure_xhci::Portsc::PLC));
    port.clear_changes(pure_xhci::Portsc::PLC.mask() | pure_xhci::Portsc::CSC.mask());
    assert_eq!(port.read().0 & pure_xhci::Portsc::CHANGE_MASK, 0);
    port.set_link_state(LinkState::U0);
    assert_eq!(port.read().link_state(), LinkState::U0);
    // USB 3 ports cannot be disabled through PED.
    port.disable();
    assert!(port.read().is_set(pure_xhci::Portsc::PED));
    // A USB 2 port can.
    h.attach(1, DeviceSpeed::High);
    sim.run(h.wait_port_event(1)).unwrap();
    sim.run(h.ctrl.port(1).reset(&sim)).unwrap();
    assert!(h.ctrl.port(1).read().is_set(pure_xhci::Portsc::PED));
    h.ctrl.port(1).disable();
    assert!(!h.ctrl.port(1).read().is_set(pure_xhci::Portsc::PED));
    assert_eq!(h.ctrl.port(1).read().link_state(), LinkState::Disabled);
}
