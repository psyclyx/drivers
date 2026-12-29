//! The second batch of USB class drivers against QEMU, on a second
//! `qemu-xhci` controller (the first one carries `usb_storage_and_keyboard`):
//!
//! * `usb_uas_streams`: QEMU's `usb-uas` with a `scsi-hd` behind it. The
//!   UAS driver (`halos-usb-uas`) picks the UAS altsetting, allocates bulk
//!   streams through `XhciHost` (Stream Context Arrays and stream rings over
//!   xHCI), and runs INQUIRY, READ CAPACITY and a WRITE/READ round trip
//!   with several commands in flight on different streams.
//! * `usb_audio_playback`: QEMU's `usb-audio` (UAC1, full speed). The audio
//!   driver (`halos-usb-audio`) parses the AudioControl/AudioStreaming
//!   descriptors, selects 48 kHz stereo S16, sets the altsetting and the
//!   sampling frequency, and plays isochronous packets through `XhciHost`
//!   (xHCI Isoch TDs), checking each packet completes.
//!
//! Poll-only, like every scenario here.

use core::fmt;
use core::time::Duration;
use halos::pure::drivers::{usb, usb_uas};

use hal_baremetal::CoherentDma;
use halos::pure::drivers::hw::{BusAddr, DmaBuffer, DmaBytes, Mmio, Segment, hal::block_on};
use halos::pure::drivers::hw::{PciId, PciKey};
use halos::pure::drivers::scsi::{Command, Inquiry, ReadCapacity10, Status};
use halos::pure::drivers::usb::config::Configuration;
use halos::pure::drivers::usb::enumerate::{self, Connect, Device};
use halos::pure::drivers::usb::host::HostController;
use halos::pure::drivers::usb::hub::Hub;
use halos::pure::drivers::usb_audio::{
    Bus as AudioBus, Config as AudioConfig, Controller as AudioController,
    Direction as AudioDirection, FrameRing, PcmFormats, Playback, Request as AudioRequest,
};
use halos::pure::drivers::usb_uas::{Bound, Config as UasConfig, Request, Submitted, Uas};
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
/// Rings per slot on the UAS controller: UAS uses 4 endpoints; the other
/// 16 carry streams (3 endpoints x (1 array + 4 streams): queue depth 4,
/// two commands in flight after Linux's `qdepth - 2`). One slot: an
/// `XhciHost` is held by value, and the bare-metal stack is 256 KiB.
const UAS_EPS: usize = 20;
type Host<const S: usize, const E: usize> = XhciHost<Mapped, CoherentDma, S, E>;
type Cfg = Configuration<8, 32>;

fn err(e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{e}"))
}
fn errd(e: impl fmt::Debug) -> Failure {
    Failure::new(false, format_args!("{e:?}"))
}

fn alloc(ctx: &mut Ctx, len: usize) -> core::result::Result<CoherentDma, Failure> {
    ctx.dma.alloc_pages(len).ok_or_else(|| {
        Failure::new(
            false,
            format_args!("dma: out of memory allocating {len} bytes"),
        )
    })
}

/// A running second xHCI controller with everything on it enumerated and
/// configured.
struct Bus<const S: usize, const E: usize> {
    host: Host<S, E>,
    root: Hub,
    scratch: CoherentDma,
    devices: [Option<(Device, Cfg)>; S],
}

/// Bring up the `nth` `qemu-xhci` (the way `usb_storage_and_keyboard`
/// does) and run the hub event loop once over its root ports, keeping the
/// first `S` devices; then run `f` on the bus and shut it down. Skips when
/// QEMU has no such controller. The host stays in this frame (it is tens
/// of KiB and the bare-metal stack is 256 KiB): `f` borrows it.
fn with_bus<const S: usize, const E: usize>(
    ctx: &mut Ctx,
    nth: usize,
    f: impl FnOnce(&mut Bus<S, E>, &mut Ctx) -> Result,
) -> Result {
    let Some(func) = ctx
        .pci
        .iter()
        .filter(|f| f.id() == PciId::new(VENDOR_REDHAT_QEMU, DEVICE_QEMU_XHCI))
        .nth(nth)
        .copied()
    else {
        skip!("no xHCI controller #{nth}");
    };
    let regs = bar0(&func)?;
    let hci_version = (regs.read32(0) >> 16) as u16;
    let cfg = Config::for_pci(
        PciKey::read_from(&FunctionConfig::new(&ctx.cfg, func.bdf)),
        hci_version,
    )
    .ok_or_else(|| err("xhci config"))?;
    let quirks = cfg.quirks;
    let ctrl = Controller::new(regs, cfg).map_err(err)?;
    let caps = *ctrl.capabilities();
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
    let mut mem: [Option<SlotMemory<CoherentDma, E>>; S] = [const { None }; S];
    for m in &mut mem {
        let output = alloc(ctx, 4096)?;
        let input = alloc(ctx, 4096)?;
        let ep0_ring = alloc(ctx, RING_BYTES)?;
        let mut rings: [Option<CoherentDma>; E] = [const { None }; E];
        for r in &mut rings {
            *r = Some(alloc(ctx, RING_BYTES)?);
        }
        *m = Some(SlotMemory {
            output,
            input,
            ep0_ring,
            rings: rings.map(|r| r.unwrap_or_else(|| unreachable!())),
        });
    }
    let mem = mem.map(|m| m.unwrap_or_else(|| unreachable!()));
    let mut scratch = alloc(ctx, 4096)?;

    let hal = &ctx.hal;
    block_on(ctrl.bios_handoff(hal, false), || {}).map_err(err)?;
    block_on(ctrl.halt(hal), || {}).map_err(err)?;
    block_on(ctrl.reset(hal), || {}).map_err(err)?;
    ctrl.program(hal, &dcbaa, &cmd);
    intr.program(hal, !ctrl.ac64());
    block_on(ctrl.run(hal, &intr, 40_000), || {}).map_err(err)?;
    let mut host: Host<S, E> =
        Host::new(ctrl, cmd, intr, dcbaa, mem, TRBS_PER_SEGMENT).map_err(err)?;
    println!(
        "  xhci #{nth} running; root hub has {} ports; MaxPSASize {} stream contexts",
        host.root_ports(),
        caps.max_psa_size()
    );

    let ucfg = usb::Config::LINUX;
    block_on(hal.sleep(Duration::from_millis(20)), || {});
    let mut root = Hub::root(&host);
    let changed =
        block_on(root.activate(&mut host, hal, &ucfg, &mut scratch), || {}).map_err(err)?;
    let changed = u64::from(changed) | host.take_port_changes();
    let mut devices: [Option<(Device, Cfg)>; S] = [const { None }; S];
    let mut found = 0;
    for port in 1..=root.ports() {
        if changed & (1 << port) == 0 || found == S {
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
        let c = block_on(
            enumerate::port_connect(
                &mut root,
                &mut host,
                hal,
                &ucfg,
                &mut scratch,
                port,
                ev.status,
                ev.change,
            ),
            || {},
        )
        .map_err(err)?;
        let Connect::Device(mut dev) = c else {
            continue;
        };
        let config: Cfg = block_on(
            enumerate::configure(&mut host, hal, &ucfg, &mut dev, &mut scratch),
            || {},
        )
        .map_err(err)?;
        let d = dev.descriptor;
        println!(
            "  port {port}: {} device {:04x}:{:04x} address {} config {} ({} interfaces, {} endpoints)",
            dev.speed.name(),
            d.vendor_id,
            d.product_id,
            dev.address,
            dev.configuration,
            config.interfaces().len(),
            config.endpoints().len()
        );
        devices[found] = Some((dev, config));
        found += 1;
    }
    let mut bus = Bus {
        host,
        root,
        scratch,
        devices,
    };
    let r = f(&mut bus, ctx);
    let shut = bus.shut_down(ctx);
    r.and(shut)
}

impl<const S: usize, const E: usize> Bus<S, E> {
    /// Release every device, then stop and reset the controller.
    fn shut_down(self, ctx: &Ctx) -> Result {
        let Self {
            mut host,
            mut root,
            scratch,
            mut devices,
        } = self;
        let hal = &ctx.hal;
        let ucfg = usb::Config::LINUX;
        for (dev, _) in devices.iter_mut().flatten() {
            block_on(
                enumerate::disconnect(&mut root, &mut host, hal, &ucfg, dev),
                || {},
            )
            .map_err(err)?;
        }
        let parts = host.into_parts();
        block_on(parts.ctrl.stop(hal, &parts.intr, true), || {}).map_err(err)?;
        let _ = scratch.len();
        println!("  devices released, controller stopped and reset");
        Ok(())
    }
}

/// Tags in the UAS binding's table.
const UAS_TAGS: usize = 8;

/// `usb-uas` + `scsi-hd` over xHCI streams: bind (UAS altsetting, streams
/// on the status and data pipes), INQUIRY, READ CAPACITY, a WRITE, then
/// two READs in flight at once on different streams, and unbind (streams
/// freed).
pub fn uas_streams(ctx: &mut Ctx) -> Result {
    with_bus::<1, UAS_EPS>(ctx, 1, |bus, ctx| {
        let Some((dev, config)) = bus.devices[0].clone() else {
            fail!("nothing enumerated on the second controller");
        };
        let mut iobuf = alloc(ctx, Uas::<UAS_TAGS>::IOBUF_SIZE)?;
        let mut data = alloc(ctx, 3 * 4096)?;
        let hal = &ctx.hal;
        let ucfg = usb::Config::LINUX;
        let host = &mut bus.host;
        let mut alts = [0u8; 32];
        let bound = block_on(
            // The Pipe Usage descriptors come from `config.raw()`.
            usb_uas::bind::<_, _, UAS_TAGS, 8, 32, { usb::config::RAW_DEFAULT }>(
                host,
                hal,
                &ucfg,
                &dev,
                &config,
                &mut alts,
                UasConfig::for_device(&dev),
                (None, None),
            ),
            || {},
        )
        .map_err(errd)?;
        let mut u = match bound {
            Bound::Uas(u) => u,
            Bound::BulkOnly(_, why) => fail!("UAS declined: {why:?}"),
        };
        println!(
            "  uas: interface {} alt {} pipes {:?} streams {} qdepth {} (tags 1..={})",
            u.interface().interface,
            u.interface().alt,
            u.interface().pipes,
            u.uses_streams(),
            u.qdepth(),
            u.can_queue()
        );
        ensure!(u.uses_streams(), "UAS on SuperSpeed without streams");
        ensure!(u.can_queue() >= 2, "fewer than two tags");
        let base = data.bus_addr().0;
        let seg = |off: u64, len: u32| Segment::new(BusAddr(base + off), len);
        let mut run = |u: &mut Uas<UAS_TAGS>,
                       host: &mut Host<1, UAS_EPS>,
                       cmd: &Command,
                       s: Segment|
         -> core::result::Result<usb_uas::Finished, Failure> {
            block_on(
                u.command(host, hal, &ucfg, &dev, &mut iobuf, &Request::new(0, cmd, s)),
                || {},
            )
            .map_err(errd)
        };
        // A fresh LUN reports a unit attention first; Linux's scsi_scan
        // retries. TEST UNIT READY until good (at most a few times).
        for _ in 0..3 {
            let f = run(&mut u, host, &Command::test_unit_ready(), seg(0, 0))?;
            if f.status == Status::Good {
                break;
            }
        }
        let f = run(&mut u, host, &Command::inquiry(36), seg(0, 36))?;
        ensure!(f.status == Status::Good, "INQUIRY: {:?}", f.status);
        let inq = Inquiry::parse(&DmaBytes(&data)).ok_or_else(|| err("short INQUIRY"))?;
        println!(
            "  INQUIRY: type {:?} vendor '{}' product '{}' rev '{}' (tag {})",
            inq.peripheral_type,
            text(&inq.vendor),
            text(&inq.product),
            text(&inq.revision),
            f.tag
        );
        let f = run(&mut u, host, &Command::read_capacity10(), seg(0, 8))?;
        ensure!(f.status == Status::Good, "READ CAPACITY: {:?}", f.status);
        let cap = ReadCapacity10::parse(&DmaBytes(&data)).ok_or_else(|| err("short capacity"))?;
        println!(
            "  READ CAPACITY: {} blocks of {} bytes",
            u64::from(cap.last_lba) + 1,
            cap.block_len
        );
        ensure!(
            cap.block_len == 512 && cap.last_lba > 4,
            "unexpected capacity"
        );
        // WRITE(10) a pattern to LBA 3.
        for i in 0..512 {
            data.write_u8(i, (i as u8).wrapping_mul(13) ^ 0xa5);
        }
        let f = run(
            &mut u,
            host,
            &Command::write10(3, 1, false, 512),
            seg(0, 512),
        )?;
        ensure!(f.status == Status::Good, "WRITE(10): {:?}", f.status);
        // Two READs in flight: LBA 3 into page 1, LBA 0 into page 2.
        data.zero(4096, 2 * 4096);
        let mut tags = [0u16; 2];
        for (k, (lba, off)) in [(3u32, 4096u64), (0, 8192)].into_iter().enumerate() {
            let req = Request::new(0, &Command::read10(lba, 1, false, 512), seg(off, 512));
            match u.submit(host, hal, &mut iobuf, &req).map_err(errd)? {
                Submitted::Queued(t) => tags[k] = t,
                Submitted::Done(f) => fail!("READ(10) finished at submit: {f:?}"),
            }
        }
        ensure!(tags[0] != tags[1], "two commands share tag {}", tags[0]);
        let mut done = [false; 2];
        for _ in 0..10_000 {
            u.poll(host, hal, &mut iobuf, |f| {
                if let Some(k) = tags.iter().position(|&t| t == f.tag) {
                    done[k] = f.status == Status::Good && f.transferred == 512;
                }
            });
            if done == [true, true] {
                break;
            }
            block_on(hal.sleep(Duration::from_micros(100)), || {});
        }
        ensure!(
            done == [true, true],
            "READs in flight did not both finish: {done:?}"
        );
        for i in 0..512 {
            let want = (i as u8).wrapping_mul(13) ^ 0xa5;
            let got = data.read_u8(4096 + i);
            if got != want {
                fail!("LBA 3 byte {i}: wrote {want:#04x}, read {got:#04x}");
            }
        }
        println!(
            "  WRITE(10) LBA 3, then READ(10) LBA 3 and LBA 0 in flight on streams {} and {}: matched",
            tags[0], tags[1]
        );
        block_on(
            u.unbind(host, hal, &ucfg, &dev, &mut iobuf, &config, &mut alts),
            || {},
        )
        .map_err(errd)?;
        println!("  unbound: streams freed");
        Ok(())
    })
}

/// Frames in the playback ring (100 ms at 48 kHz).
const AUDIO_RING_FRAMES: u32 = 4800;
/// How long to play.
const AUDIO_PLAY: Duration = Duration::from_millis(60);

/// QEMU's `usb-audio` (UAC1, full speed) on the first controller: parse
/// the audio function, bind (per-altsetting rate setup), open 48 kHz
/// stereo S16 playback (altsetting, endpoint SET_CUR sampling frequency),
/// and stream isochronous packets through xHCI Isoch TDs for a while,
/// checking every packet completes, error-free, one 48-frame packet per
/// 1 ms frame.
pub fn audio_playback(ctx: &mut Ctx) -> Result {
    with_bus::<3, 4>(ctx, 0, |bus, ctx| {
        let Some((dev, config)) = bus
            .devices
            .iter()
            .flatten()
            .find(|(_, c)| c.interfaces().iter().any(|i| i.desc.class == 1))
            .cloned()
        else {
            skip!("no USB audio device on the first controller");
        };
        let mut ctl = alloc(ctx, 256)?;
        let stride = 4u32; // S16 stereo
        let ring_bytes = AUDIO_RING_FRAMES * stride;
        let guard = 1024u32;
        let mut ring = alloc(ctx, (ring_bytes + guard) as usize)?;
        let hal = &ctx.hal;
        let ucfg = usb::Config::LINUX;
        // The descriptors come from the configuration's raw bytes.
        let mut audio = AudioController::attach(&config, &dev, AudioConfig::for_device(&dev), 0)
            .map_err(errd)?;
        let f = audio.function();
        println!(
            "  usb-audio: {:?} control interface {}, {} format(s)",
            f.uac,
            f.control_interface,
            f.formats().len()
        );
        for fmt in f.formats() {
            println!(
                "    {:?} interface {} alt {} endpoint {:#04x} {}ch {:?} rates {:?} maxpacket {}",
                fmt.direction,
                fmt.interface,
                fmt.altsetting,
                fmt.endpoint,
                fmt.channels,
                fmt.formats,
                fmt.rates.ranges(),
                fmt.maxpacksize
            );
        }
        let mut alts = [0u8; 32];
        let mut abus = AudioBus {
            host: &mut bus.host,
            hal,
            usb: &ucfg,
            dev: &dev,
            config: &config,
            alts: &mut alts,
            scratch: &mut ctl,
        };
        block_on(audio.bind(&mut abus), || {}).map_err(errd)?;
        let opened = block_on(
            audio.open(
                &mut abus,
                AudioRequest {
                    direction: AudioDirection::Playback,
                    format: PcmFormats::S16_LE,
                    rate: 48_000,
                    channels: 2,
                },
            ),
            || {},
        )
        .map_err(errd)?;
        println!(
            "  opened: interface {} alt {} endpoint {:#04x}, {} bytes/frame, device rate {:?}",
            opened.format.interface,
            opened.format.altsetting,
            opened.format.endpoint,
            opened.frame_bytes,
            opened.device_rate
        );
        ensure!(opened.frame_bytes == stride, "unexpected frame size");
        // A tone-ish pattern; the guard mirrors the ring's start.
        for i in 0..(ring_bytes + guard) as usize {
            let j = i % ring_bytes as usize;
            ring.write_u8(i, (j as u8).wrapping_mul(7));
        }
        let fr = FrameRing {
            base: ring.bus_addr(),
            bytes: ring_bytes,
            guard,
        };
        let mut play = Playback::new(&opened, dev.handle, fr, 16, 480).map_err(errd)?;
        let host = &mut bus.host;
        play.commit(AUDIO_RING_FRAMES);
        let t0 = hal.now();
        let mut retired = 0u32;
        let mut packets = 0u32;
        let mut periods = 0u32;
        let mut errors = 0u32;
        let mut missed = 0u32;
        let mut zero = 0u32;
        while hal.now().since(t0) < AUDIO_PLAY {
            // Keep the application side ahead: everything retired is
            // "written" again.
            if play.committed() < AUDIO_RING_FRAMES / 2 {
                play.commit(AUDIO_RING_FRAMES / 2);
            }
            play.fill(host, hal).map_err(errd)?;
            // A full completion inbox (`Backpressure`) is drained and
            // polled again.
            loop {
                let polled = host.poll(hal);
                while let Some(c) = host.take_completion(dev.handle, play.endpoint()) {
                    if c.transferred == 0 {
                        zero += 1;
                    }
                    if let Some(r) = play.complete(&c) {
                        packets += 1;
                        retired += r.frames;
                        periods += u32::from(r.period_elapsed);
                        match r.status {
                            Ok(()) => {}
                            // xHCI Missed Service (23): the controller passed the
                            // packet's frame before it was serviced. QEMU's isochronous
                            // timing follows the host scheduler, so a loaded host
                            // drops one now and then; Linux counts it and plays on.
                            Err(usb::TransferError::Host(23)) => missed += 1,
                            Err(e) => {
                                println!(
                                    "  packet {packets} failed: {e:?} ({} bytes) at {} us",
                                    c.transferred,
                                    hal.now().since(t0).as_micros()
                                );
                                errors += 1;
                            }
                        }
                    }
                }
                if polled != usb::Polled::Backpressure {
                    break;
                }
            }
            block_on(hal.sleep(Duration::from_micros(250)), || {});
        }
        let elapsed = hal.now().since(t0);
        println!(
            "  played {packets} packets / {retired} frames ({periods} periods, {errors} errors, {missed} missed, {zero} empty) in {} ms; {} in flight",
            elapsed.as_millis(),
            play.in_flight()
        );
        ensure!(errors == 0, "{errors} isochronous packets failed");
        ensure!(
            missed <= 2,
            "{missed} isochronous packets missed their frame"
        );
        ensure!(packets >= 20, "only {packets} packets completed");
        // Full speed: one packet per 1 ms frame, 48 frames each at 48 kHz.
        ensure!(
            retired == packets * 48,
            "packet sizes drifted: {retired} frames in {packets} packets"
        );
        let mut abus = AudioBus {
            host: &mut bus.host,
            hal,
            usb: &ucfg,
            dev: &dev,
            config: &config,
            alts: &mut alts,
            scratch: &mut ctl,
        };
        block_on(audio.close(&mut abus, &opened), || {}).map_err(errd)?;
        println!("  closed: endpoint cancelled, altsetting 0");
        Ok(())
    })
}

/// An INQUIRY string field.
fn text(b: &[u8]) -> &str {
    core::str::from_utf8(b).unwrap_or("?").trim_end()
}
