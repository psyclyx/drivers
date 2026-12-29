//! The USB core (`halos-usb`) over `halos-xhci` against QEMU's
//! `qemu-xhci` with `usb-storage` and `usb-kbd` attached.
//!
//! Bring the controller up with `halos-xhci`, hand it to
//! `xhci::hcd::XhciHost`, then run the hub driver the way Linux's
//! `hub_event` does: `hub_activate` on the root hub, `port_event` and
//! `hub_port_connect` for each changed port, `usb_new_device` (choose and
//! set a configuration). Bind the class drivers: Bulk-Only mass storage
//! (GET_MAX_LUN, INQUIRY, READ CAPACITY, WRITE + READ back) and the HID
//! boot keyboard (SET_PROTOCOL/SET_IDLE, LEDs, one pending report
//! transfer, cancelled). Finally stop and reset the controller.

use core::fmt;
use core::time::Duration;
use halos::pure::drivers::usb;

use hal_baremetal::CoherentDma;
use halos::pure::drivers::hw::{
    DmaBuffer, DmaBytes, Hal, Mmio, PciId, PciKey, Segment, hal::block_on,
};
use halos::pure::drivers::scsi::{Command, Inquiry, ReadCapacity10};
use halos::pure::drivers::usb::class::storage::BulkOnly;
use halos::pure::drivers::usb::config::Configuration;
use halos::pure::drivers::usb::enumerate::{self, Device};
use halos::pure::drivers::usb::host::{HostController, Polled, PortOp};
use halos::pure::drivers::usb::hub::Hub;
use halos::pure::drivers::usb::port::{Action, PortMachine};
use halos::pure::drivers::usb::wire::bot::CswStatus;
use halos::pure::drivers::usb::wire::hid::led;
use halos::pure::drivers::usb::wire::hub::{PortChange, PortStatus, port_feature};
use halos::pure::drivers::usb::{BootInterface, BootKind};
use halos::pure::drivers::xhci::hcd::{SlotMemory, XhciHost};
use halos::pure::drivers::xhci::{
    CommandRing, Config, Controller, Dcbaa, EventRing, Interrupter, Scratchpad, TRBS_PER_SEGMENT,
};

use crate::bus::FunctionConfig;
use crate::bus::bar0;
use crate::ctx::{Ctx, DEVICE_QEMU_XHCI, VENDOR_REDHAT_QEMU};
use crate::mmio::Mapped;
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

const RING_BYTES: usize = TRBS_PER_SEGMENT as usize * 16;
const SLOTS: usize = 4;
const EPS: usize = 4;
type Host = XhciHost<Mapped, CoherentDma, SLOTS, EPS>;
type Cfg = Configuration<8, 16>;

fn err(e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{e}"))
}
fn errd(e: impl fmt::Debug) -> Failure {
    Failure::new(false, format_args!("{e:?}"))
}

/// An INQUIRY string field.
fn text(b: &[u8]) -> &str {
    core::str::from_utf8(b).unwrap_or("?").trim_end()
}

fn alloc(ctx: &mut Ctx, len: usize) -> core::result::Result<CoherentDma, Failure> {
    ctx.dma.alloc_pages(len).ok_or_else(|| {
        Failure::new(
            false,
            format_args!("dma: out of memory allocating {len} bytes"),
        )
    })
}

/// Enumerate everything on the root hub and drive the class drivers.
pub fn storage_and_keyboard(ctx: &mut Ctx) -> Result {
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
    let caps = *ctrl.capabilities();

    // Memory: controller structures, then one set per device slot.
    let mut dcbaa = Dcbaa::new(alloc(ctx, 4096)?, caps.max_slots()).map_err(err)?;
    let spb = caps.max_scratchpad_buffers();
    if spb > 0 {
        let mut sp = Scratchpad::new(alloc(ctx, 8 * spb as usize)?, spb).map_err(err)?;
        for i in 0..spb {
            let page = alloc(ctx, ctrl.page_size() as usize)?;
            sp.set(i, page.bus_addr()).map_err(err)?;
        }
        dcbaa.set_scratchpad(sp.bus_addr());
    }
    let cmd = CommandRing::new(alloc(ctx, RING_BYTES)?, TRBS_PER_SEGMENT, quirks).map_err(err)?;
    let events = EventRing::new(alloc(ctx, RING_BYTES)?, TRBS_PER_SEGMENT).map_err(err)?;
    let erst = alloc(ctx, 64)?;
    let intr =
        Interrupter::new(ctrl.interrupter_window(regs, 0), events, erst, quirks).map_err(err)?;
    let mut mem: [Option<SlotMemory<CoherentDma, EPS>>; SLOTS] = [const { None }; SLOTS];
    for m in &mut mem {
        let output = alloc(ctx, 4096)?;
        let input = alloc(ctx, 4096)?;
        let ep0_ring = alloc(ctx, RING_BYTES)?;
        let r0 = alloc(ctx, RING_BYTES)?;
        let r1 = alloc(ctx, RING_BYTES)?;
        let r2 = alloc(ctx, RING_BYTES)?;
        let r3 = alloc(ctx, RING_BYTES)?;
        *m = Some(SlotMemory {
            output,
            input,
            ep0_ring,
            rings: [r0, r1, r2, r3],
        });
    }
    let mem = mem.map(|m| m.unwrap_or_else(|| unreachable!()));
    let mut scratch = alloc(ctx, 4096)?;
    let mut iobuf = alloc(ctx, 64)?;
    let mut data = alloc(ctx, 4096)?;
    let mut report = alloc(ctx, 64)?;

    let hal = &ctx.hal;
    block_on(ctrl.bios_handoff(hal, false), || {}).map_err(err)?;
    block_on(ctrl.halt(hal), || {}).map_err(err)?;
    block_on(ctrl.reset(hal), || {}).map_err(err)?;
    ctrl.program(hal, &dcbaa, &cmd);
    intr.program(hal, !ctrl.ac64());
    block_on(ctrl.run(hal, &intr, 40_000), || {}).map_err(err)?;
    let mut host: Host = Host::new(ctrl, cmd, intr, dcbaa, mem, TRBS_PER_SEGMENT).map_err(err)?;
    println!("  xhci running; root hub has {} ports", host.root_ports());

    // hub_activate + hub_event over the root hub.
    let ucfg = usb::Config::LINUX;
    block_on(hal.sleep(Duration::from_millis(20)), || {});
    let mut root = Hub::root(&host);
    let changed =
        block_on(root.activate(&mut host, hal, &ucfg, &mut scratch), || {}).map_err(err)?;
    let changed = u64::from(changed) | host.take_port_changes();
    let mut devices: [Option<(Device, Cfg)>; SLOTS] = [const { None }; SLOTS];
    let mut found = 0;
    for port in 1..=root.ports() {
        if changed & (1 << port) == 0 {
            continue;
        }
        let ev = block_on(
            root.port_event(&mut host, hal, &ucfg, &mut scratch, port, true),
            || {},
        )
        .map_err(err)?;
        if !ev.connect_change {
            continue;
        }
        let Some(mut dev) = connect(
            &mut root,
            &mut host,
            hal,
            &ucfg,
            &mut scratch,
            port,
            ev.status,
            ev.change,
        )?
        else {
            continue;
        };
        let config: Cfg = block_on(
            enumerate::configure(&mut host, hal, &ucfg, &mut dev, &mut scratch),
            || {},
        )
        .map_err(err)?;
        let d = dev.descriptor;
        println!(
            "  port {port}: {} device {:04x}:{:04x} class {:#04x} address {} ep0 {} config {} ({} interfaces, {} endpoints)",
            dev.speed.name(),
            d.vendor_id,
            d.product_id,
            d.class,
            dev.address,
            dev.ep0_max_packet,
            dev.configuration,
            config.interfaces().len(),
            config.endpoints().len()
        );
        if found < SLOTS {
            devices[found] = Some((dev, config));
            found += 1;
        }
    }
    ensure!(found >= 1, "no USB device enumerated");

    let mut saw_storage = false;
    let mut saw_keyboard = false;
    for (dev, config) in devices.iter().flatten() {
        if let Some(mut bo) = BulkOnly::probe(config) {
            saw_storage = true;
            let lun = block_on(
                bo.get_max_lun(&mut host, hal, &ucfg, dev, &mut iobuf),
                || {},
            )
            .map_err(err)?;
            println!(
                "  usb-storage: interface {} bulk in {:#04x} out {:#04x}, max LUN {lun}",
                bo.interface, bo.bulk_in, bo.bulk_out
            );
            let mut scsi = |bo: &mut BulkOnly,
                            host: &mut Host,
                            data: &CoherentDma,
                            cmd: &Command|
             -> core::result::Result<CswStatus, Failure> {
                let s = block_on(
                    bo.execute(host, hal, &ucfg, dev, &mut iobuf, 0, cmd, data.bus_addr()),
                    || {},
                )
                .map_err(err)?;
                Ok(s.status)
            };
            // INQUIRY.
            let st = scsi(&mut bo, &mut host, &data, &Command::inquiry(36))?;
            ensure!(st == CswStatus::Passed, "INQUIRY failed: {st:?}");
            let inq = Inquiry::parse(&DmaBytes(&data)).ok_or_else(|| err("short INQUIRY"))?;
            println!(
                "  INQUIRY: type {:?} vendor '{}' product '{}' rev '{}'",
                inq.peripheral_type,
                text(&inq.vendor),
                text(&inq.product),
                text(&inq.revision)
            );
            // READ CAPACITY(10), once more after REQUEST SENSE on a unit attention.
            let mut st = scsi(&mut bo, &mut host, &data, &Command::read_capacity10())?;
            if st == CswStatus::Failed {
                let _ = scsi(
                    &mut bo,
                    &mut host,
                    &data,
                    &Command::request_sense(18, false),
                )?;
                st = scsi(&mut bo, &mut host, &data, &Command::read_capacity10())?;
            }
            ensure!(st == CswStatus::Passed, "READ CAPACITY failed: {st:?}");
            let cap = ReadCapacity10::parse(&DmaBytes(&data))
                .ok_or_else(|| err("short READ CAPACITY"))?;
            let (last, bs) = (cap.last_lba, cap.block_len);
            println!(
                "  READ CAPACITY: {} blocks of {bs} bytes",
                u64::from(last) + 1
            );
            ensure!(bs == 512 && last > 1, "unexpected capacity");
            // WRITE(10) one block at LBA 1 with a pattern, READ(10) it back,
            // and READ(10) LBA 0.
            for i in 0..512 {
                data.write_u8(i, (i as u8).wrapping_mul(7) ^ 0x5a);
            }
            let st = scsi(
                &mut bo,
                &mut host,
                &data,
                &Command::write10(1, 1, false, 512),
            )?;
            ensure!(st == CswStatus::Passed, "WRITE(10) failed: {st:?}");
            data.zero(0, 1024);
            let st = scsi(
                &mut bo,
                &mut host,
                &data,
                &Command::read10(1, 1, false, 512),
            )?;
            ensure!(st == CswStatus::Passed, "READ(10) failed: {st:?}");
            for i in 0..512 {
                let want = (i as u8).wrapping_mul(7) ^ 0x5a;
                let got = data.read_u8(i);
                if got != want {
                    fail!("LBA 1 byte {i}: wrote {want:#04x}, read {got:#04x}");
                }
            }
            let st = scsi(
                &mut bo,
                &mut host,
                &data,
                &Command::read10(0, 1, false, 512),
            )?;
            ensure!(st == CswStatus::Passed, "READ(10) LBA 0 failed: {st:?}");
            let mut head = [0u8; 8];
            data.read_bytes(0, &mut head);
            println!(
                "  WRITE(10)+READ(10) LBA 1 matched; LBA 0 starts {head:02x?} (next tag {})",
                bo.next_tag()
            );
        }
        let mut n = 0;
        while let Some(b) = BootInterface::probe(config, n) {
            n += 1;
            println!(
                "  hid boot {:?}: interface {} endpoint {:#04x} interval {} report {} bytes",
                b.kind, b.interface, b.endpoint.address, b.endpoint.interval, b.report_len
            );
            block_on(b.start(&mut host, hal, &ucfg, dev), || {}).map_err(err)?;
            if b.kind != BootKind::Keyboard {
                continue;
            }
            saw_keyboard = true;
            block_on(
                b.set_leds(
                    &mut host,
                    hal,
                    &ucfg,
                    dev,
                    &mut iobuf,
                    led::NUM_LOCK | led::CAPS_LOCK,
                ),
                || {},
            )
            .map_err(err)?;
            block_on(b.set_leds(&mut host, hal, &ucfg, dev, &mut iobuf, 0), || {}).map_err(err)?;
            report.zero(0, 8);
            b.submit(&mut host, hal, dev, Segment::new(report.bus_addr(), 8), 77)
                .map_err(errd)?;
            // Nobody is typing: the report stays pending (NAKed).
            block_on(hal.sleep(Duration::from_millis(30)), || {});
            // The interrupt path: take the cause, hand it to the host.
            let irq = host.controller().irq_handle(regs, false).take_irq();
            let p = host.on_irq(hal, irq);
            ensure!(p != Polled::Backpressure, "completion queue full: {p:?}");
            ensure!(
                host.poll(hal) != Polled::Backpressure,
                "completion queue full"
            );
            if let Some(c) = host.take_completion(dev.handle, b.endpoint.address) {
                fail!("keyboard report completed with nobody typing: {c:?}");
            }
            block_on(
                host.cancel(hal, dev.handle, b.endpoint.address, ucfg.timeouts.ctrl_set),
                || {},
            )
            .map_err(errd)?;
            println!("  keyboard: LEDs set and cleared; report transfer pending, then cancelled");
        }
    }
    ensure!(saw_storage, "usb-storage did not bind (is it attached?)");
    ensure!(saw_keyboard, "usb-kbd did not bind (is it attached?)");

    // Release every device, then stop and reset the controller.
    for (dev, _) in devices.iter_mut().flatten() {
        block_on(
            enumerate::disconnect(&mut root, &mut host, hal, &ucfg, dev),
            || {},
        )
        .map_err(err)?;
    }
    let parts = host.into_parts();
    block_on(parts.ctrl.stop(hal, &parts.intr, true), || {}).map_err(err)?;
    println!("  devices released, controller stopped and reset");
    Ok(())
}

/// `hub_port_connect` driven through the sync `usb::PortMachine`: this
/// loop performs each action (port reads, change clears, enumeration
/// attempts, power steps); the 2 s debounce is a deadline it sleeps to,
/// not a borrow of the host held across it.
#[allow(clippy::too_many_arguments)]
fn connect<H: Hal>(
    root: &mut Hub,
    host: &mut Host,
    hal: &H,
    ucfg: &usb::Config,
    scratch: &mut CoherentDma,
    port: u8,
    status: PortStatus,
    change: PortChange,
) -> core::result::Result<Option<Device>, Failure> {
    let (mut pm, mut action) = PortMachine::connect(
        hal.now(),
        ucfg,
        root.power_on_good_delay(ucfg),
        status,
        change,
    );
    let mut polls = 0u32;
    loop {
        action = match action {
            Action::Poll {
                at,
                clear_connect_change,
            } => {
                polls += 1;
                if clear_connect_change {
                    let op = PortOp::Clear(port_feature::C_CONNECTION);
                    block_on(root.port_op(host, hal, ucfg, port, op), || {}).map_err(err)?;
                }
                while hal.now() < at {
                    block_on(hal.sleep(at.since(hal.now())), || {});
                }
                let (s, c) = block_on(root.port_status(host, hal, ucfg, scratch, port), || {})
                    .map_err(err)?;
                pm.on_status(hal.now(), s, c)
            }
            Action::Settled { status, .. } => {
                if !status.connected() {
                    pm.stop();
                    return Ok(None);
                }
                pm.start()
            }
            Action::Init { attempt } => {
                match block_on(
                    enumerate::port_init(root, host, hal, ucfg, scratch, port, attempt, None),
                    || {},
                ) {
                    Ok(mut dev) => {
                        pm.on_init(hal.now(), true, false);
                        dev.state = usb::DeviceState::Address;
                        root.set_attached(port, true);
                        if polls == 0 {
                            // No connect or enable change left: hub_activate()
                            // cleared C_CONNECTION and waited HUB_DEBOUNCE_STABLE
                            // itself, so hub_port_connect() skips the debounce.
                            println!(
                                "  port {port}: enumerated on attempt {attempt} (debounced by hub_activate)"
                            );
                        } else {
                            println!(
                                "  port {port}: debounced over {polls} status reads, enumerated on attempt {attempt}"
                            );
                        }
                        return Ok(Some(dev));
                    }
                    Err(e) => {
                        println!("  port {port}: attempt {attempt} failed: {e}");
                        pm.on_init(hal.now(), false, !usb::ErrorExt::is_gone(&e))
                    }
                }
            }
            Action::PowerOff { until } | Action::PowerOn { until } => {
                let on = matches!(action, Action::PowerOn { .. });
                block_on(root.set_port_power(host, hal, ucfg, port, on), || {}).map_err(err)?;
                while hal.now() < until {
                    block_on(hal.sleep(until.since(hal.now())), || {});
                }
                pm.on_power(hal.now())
            }
            Action::GiveUp | Action::Done => fail!("port {port}: unable to enumerate"),
        };
    }
}
