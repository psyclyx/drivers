//! The driver, the model and the simulator compiled to WebAssembly: proof
//! that nothing in the stack assumes an operating system.
//!
//! ```text
//! cargo build -p halos-xhci-model --example xhci_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/xhci_wasm_demo.wasm
//! ```
//!
//! Brings the controller up, attaches a high-speed loopback device, runs
//! the Linux enumeration sequence (Address Device with BSR, 8-byte
//! descriptor read, Address Device, descriptors, Configure Endpoint,
//! SET_CONFIGURATION) and pushes a few kilobytes through the bulk loopback.

use core::time::Duration;
use std::collections::VecDeque;

use hw::DmaBuffer;
use sim::{Sim, SimDma, SimMmio};
use xhci::Irq;
use xhci::ctrl::{CommandContext, CommandRing, Controller};
use xhci::mem::{Dcbaa, DeviceContext, InputContext, Scratchpad};
use xhci::quirks::Quirks;
use xhci::ring::EventRing;
use xhci::wire::context::HostInfo;
use xhci::wire::usb::{self, DescriptorIter, DeviceDescriptor, EndpointDescriptor, SetupPacket};
use xhci::wire::{Command, CommandCompletionEvent, EndpointContext, Event, TransferEvent};
use xhci::xfer::{BulkRequest, Completion, ControlRequest, Interrupter, TransferRing};
use xhci_model::{DeviceSpeed, ModelConfig, VirtualDevice, XhciModel};

type M = SimMmio<XhciModel>;
type D = SimDma<XhciModel>;

/// The "interrupt handler" and its mailboxes.
struct Events {
    commands: VecDeque<CommandCompletionEvent>,
    transfers: VecDeque<TransferEvent>,
    ports: Vec<u8>,
}

fn pump(sim: &Sim<XhciModel>, ctrl: &Controller<M>, intr: &mut Interrupter<M, D>, ev: &mut Events) {
    sim.tick();
    if ctrl.irq_handle(sim.mmio(), false).take_irq() == Irq::Events {
        for e in intr.events(sim) {
            match e {
                Event::CommandCompletion(c) => ev.commands.push_back(c),
                Event::Transfer(t) => ev.transfers.push_back(t),
                Event::PortStatusChange { port_id, .. } => ev.ports.push(port_id),
                _ => {}
            }
        }
    }
}

fn main() {
    let sim = Sim::new(XhciModel::new(ModelConfig::default()), sim::DMA_BASE);
    sim.set_tracing(false);
    let ctrl = Controller::new(sim.mmio(), xhci::Config::new(Quirks::NONE)).expect("probe");
    let caps = *ctrl.capabilities();
    println!(
        "xHCI {:x}.{:02x}: {} slots, {} ports, {} scratchpads, {}-byte contexts",
        caps.hci_version >> 8,
        caps.hci_version & 0xff,
        caps.max_slots(),
        caps.max_ports(),
        caps.max_scratchpad_buffers(),
        ctrl.context_size().bytes()
    );

    let handoff = sim.run(ctrl.bios_handoff(&sim, false)).expect("handoff");
    println!("BIOS handoff: {handoff:?}");
    sim.run(ctrl.halt(&sim)).expect("halt");
    sim.run(ctrl.reset(&sim)).expect("reset");

    let mut dcbaa = Dcbaa::new(sim.alloc(2048, 64), caps.max_slots()).unwrap();
    let n_sp = caps.max_scratchpad_buffers();
    let mut sp = Scratchpad::new(sim.alloc(8 * n_sp.max(1) as usize, 64), n_sp).unwrap();
    for i in 0..n_sp {
        let page = sim.alloc(4096, 4096);
        sp.set(i, page.bus_addr()).unwrap();
    }
    dcbaa.set_scratchpad(sp.bus_addr());
    let mut cmd_ring = CommandRing::new(sim.alloc(256 * 16, 64), 256, ctrl.quirks()).unwrap();
    let event_ring = EventRing::new(sim.alloc(2 * 64 * 16, 64), 64).unwrap();
    let mut intr = Interrupter::new(
        ctrl.interrupter_window(sim.mmio(), 0),
        event_ring,
        sim.alloc(64, 64),
        ctrl.quirks(),
    )
    .unwrap();
    ctrl.program(&sim, &dcbaa, &cmd_ring);
    intr.program(&sim, false);
    sim.run(ctrl.run(&sim, &intr, 40_000)).expect("run");
    println!("controller running at t={} us", sim.now().as_nanos() / 1000);

    let mut ev = Events {
        commands: VecDeque::new(),
        transfers: VecDeque::new(),
        ports: Vec::new(),
    };
    let port = 1u8;
    sim.with_device(|m, _| m.attach(port, VirtualDevice::new(DeviceSpeed::High)));
    sim.run(hw::wait::until(
        &sim,
        xhci::Wait::PortReset,
        hw::Bound::new(Duration::from_secs(1), Duration::from_millis(1)),
        || {
            pump(&sim, &ctrl, &mut intr, &mut ev);
            ev.ports.pop().map(drop)
        },
    ))
    .expect("port event");
    let st = ctrl.port(port).status();
    println!(
        "port {port}: connected={} changes={:#x}",
        st.connected, st.changes
    );
    ctrl.port(port).clear_changes(xhci::Portsc::CHANGE_MASK);
    let portsc = sim.run(ctrl.port(port).reset(&sim)).expect("port reset");
    println!(
        "port {port} reset: enabled={} speed={:?}",
        portsc.is_enabled(),
        ctrl.port(port).speed()
    );

    // Commands run through a context borrowing the ring and the mailbox.
    macro_rules! cmd {
        ($body:expr) => {{
            let mut events = || {
                pump(&sim, &ctrl, &mut intr, &mut ev);
                ev.commands.pop_front()
            };
            let mut cx = CommandContext {
                hal: &sim,
                ring: &mut cmd_ring,
                events: &mut events,
            };
            let cx = &mut cx;
            sim.run($body(cx))
        }};
    }

    let slot_type = ctrl.slot_type(port);
    let slot = cmd!(|cx| ctrl.enable_slot(cx, slot_type)).expect("enable slot");
    println!("slot {slot} enabled");
    let csz = ctrl.context_size();
    let out = DeviceContext::new(sim.alloc(32 * 64, 64), csz).unwrap();
    let mut input = InputContext::new(sim.alloc(33 * 64, 64), csz).unwrap();
    dcbaa.set(slot, out.bus_addr()).unwrap();
    let mut ep0 = TransferRing::<D>::new(
        sim.alloc(64 * 16, 64),
        64,
        ctrl.quirks(),
        ctrl.hci_version(),
    )
    .unwrap();
    let (slot_ctx, ep0_ctx, speed) = ctrl.new_device_contexts(port, portsc, ep0.dequeue_pointer());
    input.prepare_address(&slot_ctx, &ep0_ctx);
    cmd!(|cx| ctrl.address_device(cx, slot, input.bus_addr(), true)).expect("address device (BSR)");
    println!("slot {slot}: default state, speed {speed:?}");

    let buf = sim.alloc(4096, 4096);
    let mut token = 100u32;
    let mut control = |setup: SetupPacket,
                       ep0: &mut TransferRing<D>,
                       ev: &mut Events,
                       intr: &mut Interrupter<M, D>| {
        token += 1;
        let req = ControlRequest {
            setup,
            buffer: buf.bus_addr(),
            token,
            interrupter: 0,
        };
        let mut events = || {
            pump(&sim, &ctrl, intr, ev);
            ev.transfers.pop_front()
        };
        sim.run(ctrl.control_transfer(&sim, slot, ep0, &req, speed.is_superspeed(), &mut events))
    };

    let d = control(
        SetupPacket::get_descriptor(usb::descriptor::DEVICE, 0, 0, 8),
        &mut ep0,
        &mut ev,
        &mut intr,
    )
    .expect("GET_DESCRIPTOR(8)");
    let mut first8 = [0u8; 8];
    buf.read_bytes(0, &mut first8);
    let dd = DeviceDescriptor::parse(&first8).unwrap();
    let ep0_maxp = dd.ep0_max_packet(speed.is_superspeed());
    println!(
        "GET_DESCRIPTOR(8): {} bytes, bMaxPacketSize0 = {ep0_maxp}",
        d.transferred
    );

    input.prepare_address_update(ep0.dequeue_pointer());
    cmd!(|cx| ctrl.address_device(cx, slot, input.bus_addr(), false)).expect("address device");
    println!(
        "slot {slot}: addressed as USB address {}",
        out.slot().usb_device_address
    );
    if out.endpoint(1).max_packet_size != ep0_maxp {
        input.prepare_ep0_max_packet(&out.endpoint(1), ep0_maxp);
        cmd!(|cx| ctrl.evaluate_context(cx, slot, input.bus_addr())).expect("evaluate context");
        println!("EP0 max packet fixed up to {ep0_maxp}");
    }

    let d = control(
        SetupPacket::get_descriptor(usb::descriptor::DEVICE, 0, 0, 18),
        &mut ep0,
        &mut ev,
        &mut intr,
    )
    .expect("GET_DESCRIPTOR(18)");
    let mut full = [0u8; 18];
    buf.read_bytes(0, &mut full);
    let dd = DeviceDescriptor::parse(&full).unwrap();
    println!(
        "device {:04x}:{:04x}, {} bytes",
        dd.vendor_id, dd.product_id, d.transferred
    );
    control(
        SetupPacket::get_descriptor(usb::descriptor::CONFIG, 0, 0, 9),
        &mut ep0,
        &mut ev,
        &mut intr,
    )
    .expect("config header");
    let mut hdr = [0u8; 9];
    buf.read_bytes(0, &mut hdr);
    let cfg = usb::ConfigDescriptor::parse(&hdr).unwrap();
    control(
        SetupPacket::get_descriptor(usb::descriptor::CONFIG, 0, 0, cfg.total_length),
        &mut ep0,
        &mut ev,
        &mut intr,
    )
    .expect("config");
    let mut blob = vec![0u8; cfg.total_length as usize];
    buf.read_bytes(0, &mut blob);

    let host = HostInfo {
        hci_version: ctrl.hci_version(),
        lec: false,
        limits: ctrl.quirks().interval_limits(),
    };
    let mut rings = Vec::new();
    let mut add = Vec::new();
    for (ty, d) in DescriptorIter::new(&blob) {
        if ty != usb::descriptor::ENDPOINT {
            continue;
        }
        let ed = EndpointDescriptor::parse(d).unwrap();
        let ring = TransferRing::<D>::new(
            sim.alloc(64 * 16, 64),
            64,
            ctrl.quirks(),
            ctrl.hci_version(),
        )
        .unwrap();
        let (deq, dcs) = ring.dequeue_pointer();
        add.push((
            ed.dci(),
            EndpointContext::from_descriptor(&ed, None, speed, host, deq.0, dcs),
        ));
        rings.push((ed, ring));
        println!(
            "endpoint {:#04x}: {:?} maxp {} -> DCI {}",
            ed.address,
            ed.kind(),
            ed.maxp(),
            ed.dci()
        );
    }
    input.prepare_configure(&out.slot(), &add, 0);
    cmd!(|cx| ctrl.configure_endpoint(cx, slot, input.bus_addr(), false))
        .expect("configure endpoint");
    control(
        SetupPacket::set_configuration(cfg.configuration_value),
        &mut ep0,
        &mut ev,
        &mut intr,
    )
    .expect("SET_CONFIGURATION");
    println!("slot {slot}: configured ({:?})", out.slot().slot_state);

    // Bulk loopback.
    let (out_ep, in_ep) = {
        let mut o = None;
        let mut i = None;
        for (ed, ring) in rings {
            if ed.is_in() {
                i = Some((ed, ring));
            } else {
                o = Some((ed, ring));
            }
        }
        (o.unwrap(), i.unwrap())
    };
    let (ed_out, mut ring_out) = out_ep;
    let (ed_in, mut ring_in) = in_ep;
    let data: Vec<u8> = (0..3000u32).map(|i| (i * 7 % 251) as u8).collect();
    let mut src = sim.alloc(4096, 4096);
    src.write_bytes(0, &data);
    let dst = sim.alloc(4096, 4096);
    for (ring, ed, buffer, dir_in, token) in [
        (&mut ring_out, &ed_out, &src, false, 1u32),
        (&mut ring_in, &ed_in, &dst, true, 2u32),
    ] {
        let maxp = out.endpoint(ed.dci()).max_packet_size;
        ring.queue_bulk(
            &sim,
            &BulkRequest {
                buffer: buffer.bus_addr(),
                len: data.len() as u32,
                dir_in,
                max_packet: maxp,
                token,
                event_data: None,
                zero_packet: false,
                interrupter: 0,
            },
        )
        .unwrap();
        ctrl.doorbells().ring(&sim, slot, ed.dci(), 0);
    }
    for (ring, ed, token) in [(&mut ring_out, &ed_out, 1u32), (&mut ring_in, &ed_in, 2u32)] {
        let done = sim
            .run(hw::wait::until(
                &sim,
                xhci::Wait::ControlTransfer,
                hw::Bound::new(Duration::from_secs(1), Duration::from_micros(100)),
                || {
                    pump(&sim, &ctrl, &mut intr, &mut ev);
                    while let Some(te) = ev.transfers.pop_front() {
                        if te.ep_id != ed.dci() {
                            continue;
                        }
                        if let Completion::Done(d) = ring.complete(&te)
                            && d.token == token
                        {
                            return Some(d);
                        }
                    }
                    None
                },
            ))
            .expect("bulk completion");
        println!(
            "bulk {} DCI {}: {} bytes, {:?}",
            if ed.is_in() { "IN " } else { "OUT" },
            ed.dci(),
            done.transferred,
            done.code
        );
    }
    let mut got = vec![0u8; data.len()];
    dst.sync_for_cpu(0, got.len());
    dst.read_bytes(0, &mut got);
    assert_eq!(got, data, "loopback mismatch");
    println!(
        "loopback of {} bytes verified; {} commands executed; virtual time {} ms",
        data.len(),
        sim.with_device(|m, _| m.commands().len()),
        sim.now().as_nanos() / 1_000_000
    );
    let mut ports = xhci::SuspendedPorts::default();
    let mut image = xhci::SavedState::<1>::empty();
    for dci in [ed_in.dci(), ed_out.dci(), 1] {
        cmd!(|cx| ctrl.stop_endpoint(cx, slot, dci, true)).expect("suspend endpoint");
    }
    sim.run(ctrl.suspend_ports(&sim, &mut ports, |_| true))
        .expect("suspend ports");
    sim.run(ctrl.suspend(&sim, &mut cmd_ring, &mut image))
        .expect("save state");
    sim.with_device(|m, _| {
        m.gate_power();
        m.remote_wake(port);
    });
    assert_eq!(
        sim.run(ctrl.resume(&sim, &mut image, false)),
        Ok(xhci::Resume::Retained)
    );
    assert!(
        sim.run(ctrl.resume_ports(&sim, &mut ports))
            .unwrap()
            .contains(port)
    );
    for dci in [ed_in.dci(), ed_out.dci(), 1] {
        ctrl.doorbells().ring(&sim, slot, dci, 0);
    }
    cmd!(|cx| ctrl.command(cx, Command::NoOp)).expect("resume command");
    println!("restored xHCI context and remote wake on port {port}");
}
