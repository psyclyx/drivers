//! xHCI through `halos-xhci` against QEMU's `qemu-xhci` with a
//! `usb-storage` device attached.
//!
//! The crate's "wiring it into a kernel" sequence, polled: BIOS handoff,
//! halt, reset, program DCBAA/command ring/interrupter 0, run, find the
//! connected root port, reset it, Enable Slot, Address Device (BSR=1),
//! GET_DESCRIPTOR(8), fix EP0 max packet if full-speed, Address Device
//! (BSR=0), GET_DESCRIPTOR(18) and the configuration descriptor, then
//! Disable Slot and stop the controller.

use core::fmt;
use halos::pure::drivers::xhci;

use hal_baremetal::CoherentDma;
use halos::pure::drivers::hw::{DmaBuffer, Mmio, hal::block_on};
use halos::pure::drivers::hw::{PciId, PciKey};
use halos::pure::drivers::xhci::wire::usb::{SetupPacket, descriptor};
use halos::pure::drivers::xhci::wire::{ConfigDescriptor, DeviceDescriptor};
use halos::pure::drivers::xhci::{
    CommandContext, CommandRing, Config, Controller, Dcbaa, DeviceContext, Event, EventRing,
    InputContext, Interrupter, Portsc, Scratchpad, Speed, TRBS_PER_SEGMENT, TransferRing,
};

use crate::bus::FunctionConfig;
use crate::bus::bar0;
use crate::ctx::{Ctx, DEVICE_QEMU_XHCI, VENDOR_REDHAT_QEMU};
use crate::hal::QemuHal;
use crate::mmio::Mapped;
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// Interrupter 0 moderation, as Linux programs it (`xhci_run`: 160 * 250 ns).
const IMOD_NS: u32 = 40_000;
/// Linux `TRBS_PER_SEGMENT` is 256; one segment per ring is plenty here.
const RING_BYTES: usize = TRBS_PER_SEGMENT as usize * 16;

fn err(e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{e}"))
}

fn alloc(ctx: &mut Ctx, len: usize) -> core::result::Result<CoherentDma, Failure> {
    ctx.dma.alloc_pages(len).ok_or_else(|| {
        Failure::new(
            false,
            format_args!("dma: out of memory allocating {len} bytes"),
        )
    })
}

/// Harness-side event routing. The driver leaves "move an event from the
/// interrupt handler to whoever owns the ring" to the kernel; with one core
/// and no interrupts, that is a direct poll of interrupter 0, discarding
/// anything the caller is not waiting for (port change events here).
struct Events<'a> {
    hal: &'a QemuHal,
    intr: &'a mut Interrupter<Mapped, CoherentDma>,
    port_changes: u32,
}

impl Events<'_> {
    fn next(&mut self, want: impl Fn(Event) -> bool) -> Option<Event> {
        // Dropping the iterator ends the service pass (ERDP, EHB).
        for ev in self.intr.events(self.hal) {
            if want(ev) {
                return Some(ev);
            }
            match ev {
                Event::PortStatusChange { port_id, .. } => {
                    self.port_changes += 1;
                    println!("  event: port {port_id} status change");
                }
                other => println!("  event ignored: {other:?}"),
            }
        }
        None
    }
    fn command(&mut self) -> Option<xhci::CommandCompletionEvent> {
        match self.next(|e| matches!(e, Event::CommandCompletion(_)))? {
            Event::CommandCompletion(e) => Some(e),
            _ => None,
        }
    }
    fn transfer(&mut self) -> Option<xhci::TransferEvent> {
        match self.next(|e| matches!(e, Event::Transfer(_)))? {
            Event::Transfer(e) => Some(e),
            _ => None,
        }
    }
}

/// Init, reset a port, read the attached device's descriptor.
pub fn enumerate_device(ctx: &mut Ctx) -> Result {
    let Some(func) = ctx
        .pci
        .find(PciId::new(VENDOR_REDHAT_QEMU, DEVICE_QEMU_XHCI))
        .copied()
    else {
        skip!("no xHCI controller on the bus");
    };
    let regs = bar0(&func)?;
    let hci_version = (regs.read32(0) >> 16) as u16;
    let key = PciKey::read_from(&FunctionConfig::new(&ctx.cfg, func.bdf));
    let cfg = Config::for_pci(key, hci_version).ok_or_else(|| err("xhci: no Config"))?;
    let quirks = cfg.quirks;
    let ctrl = Controller::new(regs, cfg).map_err(err)?;
    let caps = ctrl.capabilities();
    let csz = caps.context_size();
    println!(
        "  probe: hci {:#06x} slots {} intrs {} ports {} scratchpad {} erst max {} csz {:?} ac64 {} page {} quirks {:?}",
        ctrl.hci_version(),
        caps.max_slots(),
        caps.max_interrupters(),
        caps.max_ports(),
        caps.max_scratchpad_buffers(),
        caps.erst_max_entries(),
        csz,
        ctrl.ac64(),
        ctrl.page_size(),
        ctrl.quirks()
    );
    let (usb2, usb3) = ctrl.port_map().port_counts();
    println!("  ports: {usb2} usb2, {usb3} usb3");

    let hal = &ctx.hal;
    let handoff = block_on(ctrl.bios_handoff(hal, false), || {}).map_err(err)?;
    block_on(ctrl.halt(hal), || {}).map_err(err)?;
    let t0 = hal.now();
    block_on(ctrl.reset(hal), || {}).map_err(err)?;
    println!(
        "  handoff {handoff:?}; halted; reset in {:?}",
        hal.now() - t0
    );

    // Memory the controller reads: DCBAA, scratchpad, command ring, event
    // ring + ERST, interrupter 0.
    let dcbaa_buf = alloc(ctx, 4096)?;
    let mut dcbaa = Dcbaa::new(dcbaa_buf, caps.max_slots()).map_err(err)?;
    let spb = caps.max_scratchpad_buffers();
    if spb > 0 {
        let arr = alloc(ctx, 8 * spb as usize)?;
        let mut sp = Scratchpad::new(arr, spb).map_err(err)?;
        for i in 0..spb {
            let page = alloc(ctx, ctrl.page_size() as usize)?;
            sp.set(i, page.bus_addr()).map_err(err)?;
        }
        dcbaa.set_scratchpad(sp.bus_addr());
        println!("  {spb} scratchpad page(s) handed over");
    }
    let mut cmd_ring =
        CommandRing::new(alloc(ctx, RING_BYTES)?, TRBS_PER_SEGMENT, quirks).map_err(err)?;
    let event_ring = EventRing::new(alloc(ctx, RING_BYTES)?, TRBS_PER_SEGMENT).map_err(err)?;
    let erst = alloc(ctx, 64)?;
    // Per-device memory, allocated up front so nothing below needs `&mut ctx`.
    let out_buf = alloc(ctx, 4096)?;
    let in_buf = alloc(ctx, 4096)?;
    let ep0_buf = alloc(ctx, RING_BYTES)?;
    let data = alloc(ctx, 256)?;
    let mut intr = Interrupter::new(ctrl.interrupter_window(regs, 0), event_ring, erst, quirks)
        .map_err(err)?;

    let hal = &ctx.hal;
    ctrl.program(hal, &dcbaa, &cmd_ring);
    intr.program(hal, !ctrl.ac64());
    block_on(ctrl.run(hal, &intr, IMOD_NS), || {}).map_err(err)?;
    println!(
        "  running: USBCMD {:#x} USBSTS {:#x}",
        ctrl.usbcmd().0,
        ctrl.usbsts().0
    );
    ensure!(
        !ctrl.usbsts().is_set(xhci::regs::Usbsts::HCH),
        "HCHalted still set after run"
    );

    // Give the model a moment to attach devices and report connections.
    block_on(hal.sleep(core::time::Duration::from_millis(20)), || {});
    let mut connected = None;
    for id in 1..=caps.max_ports() {
        let p = ctrl.port(id);
        let v = p.read();
        println!(
            "  port {id} ({}) PORTSC {:#010x} CCS={} PED={} PLS={:?} speed {:?}",
            if p.is_usb3() { "usb3" } else { "usb2" },
            v.0,
            v.get(Portsc::CCS),
            v.get(Portsc::PED),
            v.link_state(),
            p.speed()
        );
        if v.is_set(Portsc::CCS) && connected.is_none() {
            connected = Some(id);
        }
    }
    let Some(port_id) = connected else {
        fail!("no port reports a connected device (is usb-storage attached?)");
    };

    let port = ctrl.port(port_id);
    let portsc = if port.is_usb3() && port.read().is_set(Portsc::PED) {
        // USB 3 ports enable themselves after link training.
        port.read()
    } else {
        let t0 = hal.now();
        let v = block_on(port.reset(hal), || {}).map_err(err)?;
        println!(
            "  port {port_id} reset in {:?}: PORTSC {:#010x}",
            hal.now() - t0,
            v.0
        );
        v
    };
    ensure!(
        portsc.is_set(Portsc::PED),
        "port {port_id} not enabled after reset"
    );
    port.clear_changes(Portsc::CHANGE_MASK);

    let mut events = Events {
        hal,
        intr: &mut intr,
        port_changes: 0,
    };

    // Enable Slot.
    let slot_type = ctrl.port_map().protocol(port_id).map_or(0, |p| p.slot_type);
    let slot = {
        let mut ev = || events.command();
        let mut cx = CommandContext {
            hal,
            ring: &mut cmd_ring,
            events: &mut ev,
        };
        block_on(ctrl.enable_slot(&mut cx, slot_type), || {}).map_err(err)?
    };
    println!("  slot {slot} enabled (slot type {slot_type})");

    // Device contexts and the EP0 transfer ring.
    let out_ctx = DeviceContext::new(out_buf, csz).map_err(err)?;
    let mut input = InputContext::new(in_buf, csz).map_err(err)?;
    let mut ep0 =
        TransferRing::<CoherentDma, 8>::new(ep0_buf, TRBS_PER_SEGMENT, quirks, hci_version)
            .map_err(err)?;
    dcbaa.set(slot, out_ctx.bus_addr()).map_err(err)?;

    let (slot_ctx, ep0_ctx, speed) =
        ctrl.new_device_contexts(port_id, portsc, ep0.dequeue_pointer());
    println!(
        "  device speed {speed:?}, ep0 max packet {}, route {:#x}",
        speed.ep0_max_packet(),
        slot_ctx.route_string
    );
    input.prepare_address(&slot_ctx, &ep0_ctx);
    {
        let mut ev = || events.command();
        let mut cx = CommandContext {
            hal,
            ring: &mut cmd_ring,
            events: &mut ev,
        };
        block_on(
            ctrl.address_device(&mut cx, slot, input.bus_addr(), true),
            || {},
        )
        .map_err(err)?;
    }
    println!(
        "  address device (BSR=1): slot state {:?}, ep0 state {:?}",
        out_ctx.slot().slot_state,
        out_ctx.endpoint(1).ep_state
    );

    // First 8 bytes of the device descriptor, to learn bMaxPacketSize0.
    let superspeed = speed.is_superspeed();
    let mut token = 1u32;
    let mut get_descriptor = |events: &mut Events<'_>,
                              ep0: &mut TransferRing<CoherentDma, 8>,
                              desc_type: u8,
                              len: u16|
     -> core::result::Result<u32, Failure> {
        let req = xhci::ControlRequest {
            setup: SetupPacket::get_descriptor(desc_type, 0, 0, len),
            buffer: data.bus_addr(),
            token,
            interrupter: 0,
        };
        token += 1;
        let mut ev = || events.transfer();
        let done = block_on(
            ctrl.control_transfer(hal, slot, ep0, &req, superspeed, &mut ev),
            || {},
        )
        .map_err(err)?;
        if !done.code.is_success() {
            fail!(
                "GET_DESCRIPTOR({desc_type:#x}, {len}) completed with {:?}",
                done.code
            );
        }
        data.sync_for_cpu(0, usize::from(len));
        Ok(done.transferred)
    };

    let n = get_descriptor(&mut events, &mut ep0, descriptor::DEVICE, 8)?;
    let mut head = [0u8; 8];
    data.read_bytes(0, &mut head);
    println!("  GET_DESCRIPTOR(device, 8): {n} bytes: {head:02x?}");
    ensure!(
        n == 8 && head[1] == descriptor::DEVICE,
        "short or wrong first descriptor read"
    );
    let mps0 = if superspeed {
        1u16 << head[7]
    } else {
        u16::from(head[7])
    };
    if speed == Speed::Full && mps0 != ep0_ctx.max_packet_size {
        input.prepare_ep0_max_packet(&out_ctx.endpoint(1), mps0);
        let mut ev = || events.command();
        let mut cx = CommandContext {
            hal,
            ring: &mut cmd_ring,
            events: &mut ev,
        };
        block_on(
            ctrl.evaluate_context(&mut cx, slot, input.bus_addr()),
            || {},
        )
        .map_err(err)?;
        println!("  evaluate context: ep0 max packet {mps0}");
    }

    // Real Address Device, then the full descriptors. The command reloads
    // EP0's dequeue pointer from the input context, so it must be the ring's
    // *current* position, not the start it had before the first transfer
    // (Linux `xhci_copy_ep0_dequeue_into_input_ctx`).
    let (slot_ctx, mut ep0_ctx, _) =
        ctrl.new_device_contexts(port_id, portsc, ep0.dequeue_pointer());
    ep0_ctx.max_packet_size = mps0;
    input.prepare_address(&slot_ctx, &ep0_ctx);
    {
        let mut ev = || events.command();
        let mut cx = CommandContext {
            hal,
            ring: &mut cmd_ring,
            events: &mut ev,
        };
        block_on(
            ctrl.address_device(&mut cx, slot, input.bus_addr(), false),
            || {},
        )
        .map_err(err)?;
    }
    let addressed = out_ctx.slot();
    println!(
        "  address device (BSR=0): slot state {:?}, USB address {}",
        addressed.slot_state, addressed.usb_device_address
    );
    ensure!(
        addressed.usb_device_address != 0,
        "device address still 0 after Address Device"
    );

    let n = get_descriptor(
        &mut events,
        &mut ep0,
        descriptor::DEVICE,
        DeviceDescriptor::SIZE as u16,
    )?;
    let mut raw = [0u8; DeviceDescriptor::SIZE];
    data.read_bytes(0, &mut raw);
    let Some(dev) = DeviceDescriptor::parse(&raw) else {
        fail!("device descriptor did not parse: {raw:02x?}");
    };
    println!("  device descriptor ({n} bytes):");
    println!(
        "    USB {:x}.{:02x}  vendor {:#06x} product {:#06x} device {:x}.{:02x}",
        dev.usb_version >> 8,
        dev.usb_version & 0xff,
        dev.vendor_id,
        dev.product_id,
        dev.device_version >> 8,
        dev.device_version & 0xff
    );
    println!(
        "    class {:#04x}/{:#04x}/{:#04x}  bMaxPacketSize0 {}  strings mfr={} prod={} serial={}  configurations {}",
        dev.class,
        dev.sub_class,
        dev.protocol,
        dev.max_packet_size0,
        dev.manufacturer,
        dev.product,
        dev.serial_number,
        dev.num_configurations
    );
    ensure!(
        n as usize == DeviceDescriptor::SIZE,
        "short device descriptor"
    );
    ensure!(
        dev.vendor_id == 0x46f4,
        "expected QEMU's vendor id 0x46f4, got {:#06x}",
        dev.vendor_id
    );
    ensure!(dev.num_configurations >= 1, "device has no configurations");

    let n = get_descriptor(
        &mut events,
        &mut ep0,
        descriptor::CONFIG,
        ConfigDescriptor::SIZE as u16,
    )?;
    let mut raw = [0u8; ConfigDescriptor::SIZE];
    data.read_bytes(0, &mut raw);
    match ConfigDescriptor::parse(&raw) {
        Some(cfg) => println!("  config descriptor ({n} bytes): {cfg:?}"),
        None => fail!("config descriptor did not parse: {raw:02x?}"),
    }

    // Teardown: Disable Slot, stop and reset the controller.
    {
        let mut ev = || events.command();
        let mut cx = CommandContext {
            hal,
            ring: &mut cmd_ring,
            events: &mut ev,
        };
        block_on(ctrl.disable_slot(&mut cx, slot), || {}).map_err(err)?;
    }
    dcbaa.clear(slot).map_err(err)?;
    let port_changes = events.port_changes;
    block_on(ctrl.stop(hal, &intr, true), || {}).map_err(err)?;
    println!(
        "  slot {slot} disabled, controller stopped and reset ({port_changes} port change events seen); USBSTS {:#x}",
        ctrl.usbsts().0
    );
    Ok(())
}
