//! Error recovery: stalls, Stop Endpoint cancellation, disconnect, command
//! timeout and abort, controller errors, event ring full.

mod common;
#[path = "recovery/posted.rs"]
mod posted;

use core::time::Duration;

use common::{Harness, pattern};
use hw::DmaBuffer;
use xhci::quirks::Quirks;
use xhci::wire::usb::SetupPacket;
use xhci::wire::{Command, CompletionCode, EpState};
use xhci::xfer::{CancelAction, Completion, Recovery};
use xhci::{Error, Irq};
use xhci_model::{DeviceSpeed, ModelConfig, Record};

fn setup() -> (Harness, common::Enumerated) {
    let mut h = Harness::new(ModelConfig::default(), Quirks::NONE, 2, 16);
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    h.attach(1, DeviceSpeed::High);
    sim.run(h.wait_port_event(1)).unwrap();
    h.ctrl.port(1).clear_changes(xhci::Portsc::CHANGE_MASK);
    let dev = sim.run(h.enumerate_checked(1)).unwrap();
    (h, dev)
}

#[test]
fn bulk_stall_reset_endpoint_set_dequeue() {
    let (mut h, dev) = setup();
    let sim = h.sim.clone();
    // Queue two OUT TDs; the first stalls.
    h.sim
        .with_device(|m, _| m.device_mut(1).unwrap().faults.stall_next_bulk_out = true);
    let mut out = h.sim.alloc(4096, 4096);
    out.write_bytes(0, &pattern(512, 1));
    out.sync_for_device(0, 512);
    let t1 = h
        .queue_bulk(dev.slot, dev.bulk_out, out.bus_addr(), 512, false, false)
        .unwrap();
    let t2 = h
        .queue_bulk(dev.slot, dev.bulk_out, out.bus_addr(), 512, false, false)
        .unwrap();
    let c = sim
        .run(h.wait_transfer(dev.slot, dev.bulk_out, t1, Duration::from_secs(1)))
        .unwrap();
    let Completion::Done(d) = c else {
        panic!("{c:?}")
    };
    assert_eq!(d.code, CompletionCode::StallError);
    assert_eq!(d.transferred, 0);
    let Recovery::ResetEndpoint { dequeue, dcs } = d.recovery else {
        panic!()
    };
    assert_eq!(
        h.sim
            .with_device(|m, _| m.endpoint_state(dev.slot, dev.bulk_out)),
        Some(2),
        "halted"
    );
    assert_eq!(
        h.slots[&dev.slot].out.endpoint(dev.bulk_out).ep_state,
        EpState::Halted
    );
    // The endpoint is halted: TD 2 does not run.
    assert_eq!(h.slots[&dev.slot].eps[&dev.bulk_out].in_flight(), 1);
    // Linux: Reset Endpoint, then Set TR Dequeue past the stalled TD, then
    // clear the device-side halt, then ring the doorbell.
    sim.run(h.reset_endpoint(dev.slot, dev.bulk_out, false))
        .unwrap();
    assert_eq!(
        h.slots[&dev.slot].out.endpoint(dev.bulk_out).ep_state,
        EpState::Stopped
    );
    sim.run(h.set_tr_dequeue(dev.slot, dev.bulk_out, dequeue, dcs))
        .unwrap();
    let ctx = h.slots[&dev.slot].out.endpoint(dev.bulk_out);
    assert_eq!(ctx.dequeue_pointer, dequeue.0);
    assert_eq!(ctx.dcs, dcs);
    let d = sim
        .run(h.control(
            dev.slot,
            SetupPacket::clear_endpoint_halt(0x01),
            hw::BusAddr(0),
        ))
        .unwrap();
    assert!(d.code.is_success());
    h.ctrl.doorbells().ring(&h.sim, dev.slot, dev.bulk_out, 0);
    let c = sim
        .run(h.wait_transfer(dev.slot, dev.bulk_out, t2, Duration::from_secs(1)))
        .unwrap();
    assert!(
        matches!(c, Completion::Done(d) if d.code.is_success() && d.transferred == 512),
        "{c:?}"
    );
    // TD 2's bytes are in the device; read them back before more loopback.
    let inb = h.sim.alloc(4096, 4096);
    let t = h
        .queue_bulk(dev.slot, dev.bulk_in, inb.bus_addr(), 512, true, false)
        .unwrap();
    let c = sim
        .run(h.wait_transfer(dev.slot, dev.bulk_in, t, Duration::from_secs(1)))
        .unwrap();
    assert!(
        matches!(c, Completion::Done(d) if d.transferred == 512),
        "{c:?}"
    );
    // And the loopback still lines up.
    sim.run(h.loopback(&dev, &pattern(2000, 5), false)).unwrap();
    xhci_model::audit::assert_audit_clean(&h.sim, h.ctrl.capabilities());
}

#[test]
fn control_stall_on_ep0() {
    let (mut h, dev) = setup();
    let sim = h.sim.clone();
    h.sim
        .with_device(|m, _| m.device_mut(1).unwrap().faults.stall_next_control = true);
    let buf = h.sim.alloc(64, 64);
    let d = sim
        .run(h.control(
            dev.slot,
            SetupPacket::get_descriptor(1, 0, 0, 18),
            buf.bus_addr(),
        ))
        .unwrap();
    assert_eq!(d.code, CompletionCode::StallError);
    let Recovery::ResetEndpoint { dequeue, dcs } = d.recovery else {
        panic!()
    };
    sim.run(h.reset_endpoint(dev.slot, 1, false)).unwrap();
    sim.run(h.set_tr_dequeue(dev.slot, 1, dequeue, dcs))
        .unwrap();
    // EP0 works again without a device-side CLEAR_FEATURE (protocol stall).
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
fn stop_endpoint_cancels_pending_td() {
    let (mut h, dev) = setup();
    let sim = h.sim.clone();
    // An IN with nothing to read NAKs forever: the TD stays on the ring.
    let inb = h.sim.alloc(4096, 4096);
    let t1 = h
        .queue_bulk(dev.slot, dev.bulk_in, inb.bus_addr(), 1024, true, false)
        .unwrap();
    let t2 = h
        .queue_bulk(dev.slot, dev.bulk_in, inb.bus_addr(), 1024, true, false)
        .unwrap();
    let r = sim.run(h.wait_transfer(dev.slot, dev.bulk_in, t1, Duration::from_millis(20)));
    assert!(matches!(r, Err(Error::Timeout { .. })));
    // Stop Endpoint: the controller reports where it stopped.
    sim.run(h.stop_endpoint(dev.slot, dev.bulk_in, false))
        .unwrap();
    let c = sim
        .run(h.wait_transfer(dev.slot, dev.bulk_in, t1, Duration::from_millis(50)))
        .unwrap();
    assert_eq!(
        c,
        Completion::Stopped {
            token: t1,
            transferred: 0
        }
    );
    assert_eq!(
        h.slots[&dev.slot].out.endpoint(dev.bulk_in).ep_state,
        EpState::Stopped
    );
    let hw_deq = h.slots[&dev.slot].out.endpoint(dev.bulk_in).dequeue_pointer;
    // Cancel TD 1 (the controller is on it) and TD 2 (it is not).
    let ring = h
        .slots
        .get_mut(&dev.slot)
        .unwrap()
        .eps
        .get_mut(&dev.bulk_in)
        .unwrap();
    let a2 = ring.cancel(&sim, t2, hw::BusAddr(hw_deq)).unwrap();
    assert_eq!(a2, CancelAction::NoOped);
    let a1 = ring.cancel(&sim, t1, hw::BusAddr(hw_deq)).unwrap();
    let CancelAction::SetDequeue { dequeue, dcs } = a1 else {
        panic!("{a1:?}")
    };
    assert_eq!(ring.in_flight(), 0);
    sim.run(h.set_tr_dequeue(dev.slot, dev.bulk_in, dequeue, dcs))
        .unwrap();
    // Fresh transfers run on the cleaned ring.
    sim.run(h.loopback(&dev, &pattern(3333, 7), false)).unwrap();
    // Stop Endpoint on a stopped endpoint: Context State Error, as the spec says.
    sim.run(h.stop_endpoint(dev.slot, dev.bulk_in, false))
        .unwrap();
    let e = sim.run(h.stop_endpoint(dev.slot, dev.bulk_in, false));
    assert_eq!(
        e,
        Err(Error::Device(xhci::Fault::Command(
            CompletionCode::ContextStateError
        )))
    );
    // Ringing the doorbell restarts it.
    h.ctrl.doorbells().ring(&h.sim, dev.slot, dev.bulk_in, 0);
    sim.run(h.loopback(&dev, &pattern(10, 8), false)).unwrap();
    xhci_model::audit::assert_audit_clean(&h.sim, h.ctrl.capabilities());
}

#[test]
fn disconnect_mid_transfer() {
    let (mut h, dev) = setup();
    let sim = h.sim.clone();
    let inb = h.sim.alloc(4096, 4096);
    let t1 = h
        .queue_bulk(dev.slot, dev.bulk_in, inb.bus_addr(), 1024, true, false)
        .unwrap();
    h.advance(Duration::from_millis(1));
    h.detach(1);
    // The pending TD fails with a transaction error and the endpoint halts.
    let c = sim
        .run(h.wait_transfer(dev.slot, dev.bulk_in, t1, Duration::from_millis(50)))
        .unwrap();
    match c {
        Completion::SoftRetry { token } => assert_eq!(token, t1), // Linux soft-retries first
        Completion::Done(d) => assert_eq!(d.code, CompletionCode::UsbTransactionError),
        other => panic!("{other:?}"),
    }
    // A Port Status Change Event with CSC and no CCS.
    sim.run(h.wait_port_event(1)).unwrap();
    let st = h.ctrl.port(1).status();
    assert!(!st.connected && st.connect_changed() && !st.enabled);
    h.ctrl.port(1).clear_changes(xhci::Portsc::CHANGE_MASK);
    // Tear the slot down as Linux does on disconnect: abandon TDs, disable slot.
    let n = h
        .slots
        .get_mut(&dev.slot)
        .unwrap()
        .eps
        .get_mut(&dev.bulk_in)
        .unwrap()
        .abandon_all();
    assert_eq!(n, 1);
    sim.run(h.disable_slot(dev.slot)).unwrap();
    h.dcbaa.clear(dev.slot).unwrap();
    // Plug it back in and enumerate again into (possibly) the same slot.
    h.attach(1, DeviceSpeed::High);
    sim.run(h.wait_port_event(1)).unwrap();
    let dev2 = sim.run(h.enumerate_checked(1)).unwrap();
    sim.run(h.loopback(&dev2, &pattern(100, 1), false)).unwrap();
    xhci_model::audit::assert_audit_clean(&h.sim, h.ctrl.capabilities());
}

#[test]
fn command_timeout_abort_and_recover() {
    let (mut h, dev) = setup();
    let sim = h.sim.clone();
    // The ring reports running but never executes: the command times out
    // after 5 s, the driver aborts, the model stops the ring.
    h.sim
        .with_device(|m, _| m.inject(xhci_model::Fault::StallCommandRing));
    let t0 = sim.now();
    let e = sim.run(h.command(Command::NoOp));
    assert_eq!(e, Err(Error::Device(xhci::Fault::CommandAborted)));
    assert!(sim.now() - t0 >= Duration::from_secs(5));
    assert!(
        h.sim
            .with_device(|m, _| m.records.contains(&Record::CommandAbort))
    );
    assert!(h.cmd_ring.is_stopped());
    // The stuck TRB became a No Op; the next command restarts the ring and
    // both complete in order (the No Op's completion is consumed silently).
    let ev = sim.run(h.command(Command::NoOp)).unwrap();
    assert!(ev.code.is_success());
    assert_eq!(h.cmd_ring.outstanding(), 0);
    let cmds = h.sim.with_device(|m, _| m.commands());
    let tail: Vec<u32> = cmds.iter().rev().take(2).map(|c| c.0).collect();
    assert_eq!(tail, vec![23, 23]);
    // Transfers still work afterwards.
    sim.run(h.loopback(&dev, &pattern(64, 2), false)).unwrap();
}

#[test]
fn command_abort_without_stop_event() {
    let (mut h, _dev) = setup();
    let sim = h.sim.clone();
    h.sim.with_device(|m, _| {
        m.inject(xhci_model::Fault::StallCommandRing);
        m.inject(xhci_model::Fault::DropCommandStopEvent);
    });
    let t0 = sim.now();
    let e = sim.run(h.command(Command::NoOp));
    assert_eq!(e, Err(Error::Device(xhci::Fault::CommandAborted)));
    // 5 s command timeout + 2 s waiting for the stop event that never came.
    assert!(sim.now() - t0 >= Duration::from_secs(7));
    assert!(sim.run(h.command(Command::NoOp)).is_ok());
}

#[test]
fn command_ring_stuck_halts_controller() {
    let (mut h, _dev) = setup();
    let sim = h.sim.clone();
    h.sim.with_device(|m, _| {
        m.inject(xhci_model::Fault::StallCommandRing);
        m.inject(xhci_model::Fault::IgnoreAbort);
    });
    let e = sim.run(h.command(Command::NoOp));
    assert_eq!(e, Err(Error::Device(xhci::Fault::CommandRingStuck)));
    assert!(h.ctrl.usbsts().is_set(xhci::regs::Usbsts::HCH));
}

#[test]
fn forced_command_failure_codes() {
    let (mut h, dev) = setup();
    let sim = h.sim.clone();
    h.sim
        .with_device(|m, _| m.inject(xhci_model::Fault::ForceNextCommandCode(7)));
    let e = sim.run(h.command(Command::NoOp));
    assert_eq!(
        e,
        Err(Error::Device(xhci::Fault::Command(
            CompletionCode::ResourceError
        )))
    );
    // Reset Endpoint on a running endpoint fails with Context State Error,
    // which the driver ignores like Linux does.
    sim.run(h.reset_endpoint(dev.slot, dev.bulk_out, true))
        .unwrap();
    // Set TR Dequeue on a running endpoint is refused and reported.
    let e = sim.run(h.set_tr_dequeue(dev.slot, dev.bulk_out, hw::BusAddr(0x1000), true));
    assert_eq!(
        e,
        Err(Error::Device(xhci::Fault::Command(
            CompletionCode::ContextStateError
        )))
    );
}

#[test]
fn dropped_command_event_is_detected_as_mismatch() {
    let (mut h, _dev) = setup();
    let sim = h.sim.clone();
    // The controller consumes the command but never reports it: the driver
    // times out and aborts; the next completion points past the TRB the
    // driver still thinks is at the dequeue, which is reported rather than
    // silently accepted.
    h.sim
        .with_device(|m, _| m.inject(xhci_model::Fault::DropNextCommandEvent));
    assert_eq!(
        sim.run(h.command(Command::NoOp)),
        Err(Error::Device(xhci::Fault::CommandAborted))
    );
    let e = sim.run(h.command(Command::NoOp));
    assert_eq!(e, Err(Error::Device(xhci::Fault::CommandMismatch)));
}

#[test]
fn soft_retry_then_hard_reset_on_transaction_errors() {
    let (mut h, dev) = setup();
    let sim = h.sim.clone();
    let mut out = h.sim.alloc(4096, 4096);
    out.write_bytes(0, &pattern(512, 3));
    out.sync_for_device(0, 512);
    h.sim
        .with_device(|m, _| m.device_mut(1).unwrap().faults.transaction_error_next_bulk = true);
    let t = h
        .queue_bulk(dev.slot, dev.bulk_out, out.bus_addr(), 512, false, false)
        .unwrap();
    let c = sim
        .run(h.wait_transfer(dev.slot, dev.bulk_out, t, Duration::from_secs(1)))
        .unwrap();
    assert_eq!(c, Completion::SoftRetry { token: t });
    // Linux: Reset Endpoint with TSP, then ring the doorbell; the TD continues.
    sim.run(h.reset_endpoint(dev.slot, dev.bulk_out, true))
        .unwrap();
    h.ctrl.doorbells().ring(&h.sim, dev.slot, dev.bulk_out, 0);
    let c = sim
        .run(h.wait_transfer(dev.slot, dev.bulk_out, t, Duration::from_secs(1)))
        .unwrap();
    assert!(
        matches!(c, Completion::Done(d) if d.code.is_success()),
        "{c:?}"
    );
    xhci_model::audit::assert_audit_clean(&h.sim, h.ctrl.capabilities());
}

#[test]
fn no_soft_retry_quirk_hard_resets() {
    let mut h = Harness::new(ModelConfig::default(), Quirks::NO_SOFT_RETRY, 1, 32);
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    h.attach(1, DeviceSpeed::High);
    sim.run(h.wait_port_event(1)).unwrap();
    let dev = sim.run(h.enumerate_checked(1)).unwrap();
    let out = h.sim.alloc(4096, 4096);
    h.sim
        .with_device(|m, _| m.device_mut(1).unwrap().faults.transaction_error_next_bulk = true);
    let t = h
        .queue_bulk(dev.slot, dev.bulk_out, out.bus_addr(), 512, false, false)
        .unwrap();
    let c = sim
        .run(h.wait_transfer(dev.slot, dev.bulk_out, t, Duration::from_secs(1)))
        .unwrap();
    assert!(
        matches!(c, Completion::Done(d) if d.code == CompletionCode::UsbTransactionError && matches!(d.recovery, Recovery::ResetEndpoint { .. })),
        "{c:?}"
    );
}

#[test]
fn host_controller_error_is_reported() {
    let (mut h, _dev) = setup();
    let sim = h.sim.clone();
    h.sim
        .with_device(|m, _| m.inject(xhci_model::Fault::RaiseHce));
    h.advance(Duration::from_millis(1));
    assert!(h.ctrl.usbsts().is_set(xhci::regs::Usbsts::HCE));
    // The controller halted itself; commands are refused without touching it.
    let e = sim.run(h.command(Command::NoOp));
    assert_eq!(
        e,
        Err(Error::Invalid(xhci::Invalid::Halted)),
        "halted controller refuses commands"
    );
    let st = h.ctrl.irq_handle(sim.mmio(), false).take_irq();
    assert!(matches!(st, Irq::NotOurs | Irq::ControllerError));
    // Recovery: halt, reset, bring up again.
    sim.run(h.ctrl.halt(&sim)).unwrap();
    sim.run(h.ctrl.reset(&sim)).unwrap();
    h.cmd_ring.reset();
    h.intr.reset();
    h.mailbox = common::Mailbox::default();
    h.ctrl.program(&h.sim, &h.dcbaa, &h.cmd_ring);
    h.intr.program(&h.sim, false);
    sim.run(h.ctrl.run(&sim, &h.intr, 40_000)).unwrap();
    assert!(!h.ctrl.usbsts().is_set(xhci::regs::Usbsts::HCE));
    assert!(sim.run(h.command(Command::NoOp)).is_ok());
    xhci_model::audit::assert_audit_clean(&h.sim, h.ctrl.capabilities());
}

#[test]
fn event_ring_full_is_signalled_and_recovers() {
    // A 16-entry single-segment event ring and many commands rung before
    // the handler runs: the controller fills the ring, writes Event Ring
    // Full Error as the last entry, and resumes once ERDP moves.
    let mut h = Harness::default();
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    // Fire 40 No Ops without servicing events.
    let mut tokens = Vec::new();
    for _ in 0..40 {
        tokens.push(h.cmd_ring.submit(&h.sim, Command::NoOp).unwrap());
    }
    h.ctrl.doorbells().ring_command(&h.sim);
    h.advance(Duration::from_millis(5));
    let dropped = h.sim.with_device(|m, _| {
        m.records
            .iter()
            .filter(|r| matches!(r, Record::EventDropped))
            .count()
    });
    assert!(dropped > 0, "the model dropped events while full");
    // Service: completions for the first 30 arrive in order, then the full error.
    h.pump();
    assert!(
        h.mailbox.other.iter().any(|e| matches!(
            e,
            xhci::Event::HostController {
                code: CompletionCode::EventRingFullError
            }
        )),
        "{:?}",
        h.mailbox.other
    );
    let mut n = 0;
    while let Some(ev) = h.mailbox.commands.pop_front() {
        assert_eq!(h.cmd_ring.complete(&ev).unwrap().unwrap(), tokens[n]);
        n += 1;
    }
    assert!((30..40).contains(&n), "{n}");
    // Completions were lost: the driver and controller disagree about the
    // command ring. Linux treats this as a dying host; recovery is a full
    // reset, after which commands work again.
    sim.run(h.ctrl.halt(&sim)).unwrap();
    sim.run(h.ctrl.reset(&sim)).unwrap();
    h.cmd_ring.reset();
    h.intr.reset();
    h.mailbox = common::Mailbox::default();
    h.ctrl.program(&h.sim, &h.dcbaa, &h.cmd_ring);
    h.intr.program(&h.sim, false);
    sim.run(h.ctrl.run(&sim, &h.intr, 40_000)).unwrap();
    assert!(sim.run(h.command(Command::NoOp)).is_ok());
    xhci_model::audit::assert_audit_clean(&h.sim, h.ctrl.capabilities());
}

/// A controller that leaves the bus (`XhciModel::vanish`): every wait
/// that reads a register sees all ones and reports `Gone` at once, not
/// after its bound, and the interrupt handle says `Gone`.
#[test]
fn vanished_controller_is_gone_at_once() {
    let h = Harness::new(ModelConfig::default(), Quirks::NONE, 1, 16);
    let sim = h.sim.clone();
    sim.with_device(|m, _| m.vanish());
    let start = sim.now();
    assert_eq!(sim.run(h.ctrl.halt(&sim)), Err(Error::Gone));
    assert_eq!(sim.run(h.ctrl.reset(&sim)), Err(Error::Gone));
    assert_eq!(sim.now(), start, "no wait ran out its bound");
    assert_eq!(h.ctrl.irq_handle(sim.mmio(), false).take_irq(), Irq::Gone);
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("ControllerReady") && e.contains("gone")),
        "{:?}",
        sim.events()
    );
}

/// A controller that leaves the bus while running: a command reports
/// `Gone`, not `Invalid(Halted)` (an all-ones USBSTS has HCH set too).
/// Regression: the HCH check ran first, so the USB core saw a host error
/// instead of a dead controller.
#[test]
fn removal_with_pending_port_events_quiesces_irq_and_dma() {
    let mut h = Harness::default();
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    h.attach(1, DeviceSpeed::High);
    h.attach(3, DeviceSpeed::Super);
    assert!(sim.irq_asserted());
    let count = sim.with_device(|m, _| {
        m.vanish();
        m.events_written()
    });
    assert!(!sim.irq_asserted());
    sim.advance(Duration::from_secs(1));
    assert_eq!(sim.with_device(|m, _| m.events_written()), count);
    assert_eq!(h.ctrl.irq_handle(sim.mmio(), false).take_irq(), Irq::Gone);
}

#[test]
fn command_on_a_vanished_controller_is_gone() {
    let (mut h, _dev) = setup();
    let sim = h.sim.clone();
    sim.with_device(|m, _| m.vanish());
    let start = sim.now();
    assert_eq!(sim.run(h.command(Command::NoOp)), Err(Error::Gone));
    assert_eq!(sim.now(), start, "no command timeout ran");
}
