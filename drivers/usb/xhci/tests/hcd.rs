//! The USB core over `XhciHost` against the spec-derived xHCI model:
//! root hub bring-up, enumeration at every speed (both schemes' ep0
//! handling), configuration, bulk loopback through `usb_bulk_msg`, a
//! stall cleared with CLEAR_HALT, cancel on timeout, and disconnect.

#![allow(clippy::std_instead_of_core, clippy::missing_panics_doc)]

mod common;
#[path = "hcd/isoch.rs"]
mod isoch;
#[path = "hcd/ownership.rs"]
mod ownership;

use std::time::Duration;

use hw::{BusAddr, DmaBuffer, Segment};
use sim::{Sim, SimDma, SimMmio};
use usb::config::Configuration;
use usb::ctrl::Config;
use usb::enumerate::{self, Connect, Device, DeviceState};
use usb::host::{HostController, IsochStart, Polled, Transfer, TransferError, transfer_msg};
use usb::hub::Hub;
use usb::wire::ch9::Speed;
use xhci::ctrl::{CommandRing, Config as XConfig, Controller};
use xhci::hcd::{SlotMemory, XhciHost};
use xhci::mem::{Dcbaa, Scratchpad};
use xhci::ring::EventRing;
use xhci::xfer::Interrupter;
use xhci_model::{DeviceSpeed, ModelConfig, VirtualDevice, XhciModel};

type M = SimMmio<XhciModel>;
type D = SimDma<XhciModel>;
type Host = XhciHost<M, D, 4, 4>;
type HostN<const E: usize, const Q: usize = 64> = XhciHost<M, D, 4, E, Q>;
type S = Sim<XhciModel>;

const TRBS: u32 = 64;

/// Bring the controller up the way a kernel's probe does, then hand it to
/// the USB core's host.
fn world() -> (S, Host, Hub, D) {
    world_n::<4, 64>()
}

/// [`world`] with `E` rings per slot (spare rings carry streams).
fn world_n<const E: usize, const Q: usize>() -> (S, HostN<E, Q>, Hub, D) {
    world_config(ModelConfig::default(), xhci::Quirks::NONE)
}

fn world_config<const E: usize, const Q: usize>(
    config: ModelConfig,
    quirks: xhci::Quirks,
) -> (S, HostN<E, Q>, Hub, D) {
    let sim = Sim::new(XhciModel::new(config), sim::DMA_BASE);
    let xcfg = XConfig {
        timeouts: xhci::ctrl::Timeouts {
            command: hw::Bound::new(hw::time::ms(10), hw::time::us(100)),
            ..common::fast()
        },
        ..XConfig::new(quirks)
    };
    let ctrl = Controller::new(sim.mmio(), xcfg).expect("probe");
    let caps = *ctrl.capabilities();
    let mut dcbaa = Dcbaa::new(sim.alloc(8 * 256, 64), caps.max_slots()).unwrap();
    let cmd = CommandRing::new(sim.alloc(TRBS as usize * 16, 64), TRBS, ctrl.quirks()).unwrap();
    let ev = EventRing::new(sim.alloc(2 * 32 * 16, 64), 32).unwrap();
    let intr = Interrupter::new(
        ctrl.interrupter_window(sim.mmio(), 0),
        ev,
        sim.alloc(32, 64),
        ctrl.quirks(),
    )
    .unwrap();
    sim.run(async {
        ctrl.bios_handoff(&sim, false).await?;
        ctrl.halt(&sim).await?;
        ctrl.reset(&sim).await
    })
    .unwrap();
    let n = caps.max_scratchpad_buffers();
    if n > 0 {
        let page = ctrl.page_size() as usize;
        let mut sp = Scratchpad::new(sim.alloc(8 * n as usize, 64), n).unwrap();
        for i in 0..n {
            sp.set(i, sim.alloc(page, page as u64).bus_addr()).unwrap();
        }
        dcbaa.set_scratchpad(sp.bus_addr());
        // The model reads the array through the bus; the value can go.
        drop(sp);
    }
    ctrl.program(&sim, &dcbaa, &cmd);
    intr.program(&sim, false);
    sim.run(ctrl.run(&sim, &intr, 40_000)).unwrap();
    let ctx = 33 * 64;
    let mem = core::array::from_fn(|_| SlotMemory {
        output: sim.alloc(ctx, 64),
        input: sim.alloc(ctx, 64),
        ep0_ring: sim.alloc(TRBS as usize * 16, 64),
        rings: core::array::from_fn(|_| sim.alloc(TRBS as usize * 16, 64)),
    });
    let host = HostN::<E, Q>::new(ctrl, cmd, intr, dcbaa, mem, TRBS).unwrap();
    let root = Hub::root(&host);
    let scratch = sim.alloc(4096, 64);
    (sim, host, root, scratch)
}

/// `probe`'s fence and sync auditors over everything the scenario did.
fn audit<const E: usize, const Q: usize>(sim: &S, host: &HostN<E, Q>) {
    xhci_model::audit::assert_audit_clean(sim, host.controller().capabilities());
}

fn cfg() -> Config {
    Config::LINUX
}

fn attach(sim: &S, port: u8, speed: DeviceSpeed) {
    sim.with_device(|m, _| m.attach(port, VirtualDevice::new(speed)));
    sim.tick();
}

/// `hub_activate` + the event loop over every changed port; returns the
/// devices enumerated and configured, by port.
fn bring_up<const E: usize, const Q: usize>(
    sim: &S,
    host: &mut HostN<E, Q>,
    root: &mut Hub,
    scratch: &mut D,
) -> Vec<(u8, Device, Configuration<4, 8>)> {
    let cfg = cfg();
    // Let the model report connections (USB 3 link training takes a while).
    sim.run(hw::Sleep::sleep(sim, Duration::from_millis(200)));
    let changed = sim.run(root.activate(host, sim, &cfg, scratch)).unwrap();
    let changed = u64::from(changed) | host.take_port_changes();
    let mut out = Vec::new();
    for port in 1..=root.ports() {
        if changed & (1 << port) == 0 {
            continue;
        }
        let ev = sim
            .run(root.port_event(host, sim, &cfg, scratch, port, true))
            .unwrap();
        if !ev.connect_change {
            continue;
        }
        match sim
            .run(enumerate::port_connect(
                root, host, sim, &cfg, scratch, port, ev.status, ev.change,
            ))
            .unwrap()
        {
            Connect::Device(mut dev) => {
                let c = sim
                    .run(enumerate::configure::<
                        _,
                        _,
                        _,
                        4,
                        8,
                        { usb::config::RAW_DEFAULT },
                    >(host, sim, &cfg, &mut dev, scratch))
                    .unwrap();
                out.push((port, dev, c));
            }
            Connect::Nothing => {}
        }
    }
    out
}

fn pattern(len: usize, seed: u8) -> Vec<u8> {
    (0..len)
        .map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed))
        .collect()
}

/// OUT then IN through `usb_bulk_msg`, comparing the bytes.
fn loopback<const E: usize, const Q: usize>(
    sim: &S,
    host: &mut HostN<E, Q>,
    dev: &Device,
    len: usize,
    seed: u8,
) -> Result<(), TransferError> {
    let mut out = sim.alloc(len.max(1), 64);
    let mut inb = sim.alloc(len.max(1), 64);
    let data = pattern(len, seed);
    out.write_bytes(0, &data);
    out.sync_for_device(0, len);
    let t = Duration::from_secs(5);
    let p = Duration::from_micros(100);
    let n = sim.run(transfer_msg(
        host,
        sim,
        dev.handle,
        Transfer {
            endpoint: 0x01,
            data: Segment::new(out.bus_addr(), len as u32),
            token: 1,
            flags: usb::TransferFlags::NONE,
        },
        t,
        p,
    ))?;
    assert_eq!(n as usize, len);
    let n = sim.run(transfer_msg(
        host,
        sim,
        dev.handle,
        Transfer {
            endpoint: 0x81,
            data: Segment::new(inb.bus_addr(), len as u32),
            token: 2,
            flags: usb::TransferFlags::NONE,
        },
        t,
        p,
    ))?;
    assert_eq!(n as usize, len);
    let mut got = vec![0u8; len];
    inb.sync_for_cpu(0, len);
    inb.read_bytes(0, &mut got);
    assert_eq!(got, data);
    let _ = &mut inb;
    Ok(())
}

#[test]
fn enumerates_every_speed_and_loops_back() {
    let (sim, mut host, mut root, mut scratch) = world();
    // Default model: ports 1-2 USB 2, 3-4 USB 3.
    attach(&sim, 1, DeviceSpeed::Full);
    attach(&sim, 2, DeviceSpeed::High);
    attach(&sim, 3, DeviceSpeed::Super);
    let devs = bring_up(&sim, &mut host, &mut root, &mut scratch);
    assert_eq!(devs.len(), 3, "{devs:?}");
    let speeds: Vec<_> = devs.iter().map(|(_, d, _)| d.speed).collect();
    assert_eq!(speeds, vec![Speed::Full, Speed::High, Speed::Super]);
    for (port, dev, c) in &devs {
        assert_eq!(dev.state, DeviceState::Configured);
        assert_ne!(dev.address, 0);
        assert_eq!(dev.descriptor.vendor_id, 0x1d6b);
        assert_eq!(c.endpoints().len(), 2);
        // The ep0 fix-up ran: the full-speed device has 8-byte packets.
        let want = match *port {
            1 => 8,
            2 => 64,
            _ => 512,
        };
        assert_eq!(dev.ep0_max_packet, want);
        // The model's slot is configured.
        assert_eq!(sim.with_device(|m, _| m.slot_state(dev.handle.0)), Some(3));
        for (i, len) in [0usize, 1, 512, 4096, 70_000].into_iter().enumerate() {
            loopback(&sim, &mut host, dev, len, i as u8).unwrap();
        }
    }
    audit(&sim, &host);
}

#[test]
fn stall_is_reported_and_cleared() {
    let (sim, mut host, mut root, mut scratch) = world();
    attach(&sim, 2, DeviceSpeed::High);
    let devs = bring_up(&sim, &mut host, &mut root, &mut scratch);
    let (_, dev, _) = devs[0].clone();
    sim.with_device(|m, _| m.device_mut(2).unwrap().faults.stall_next_bulk_out = true);
    assert_eq!(
        loopback(&sim, &mut host, &dev, 512, 1),
        Err(TransferError::Stall)
    );
    // The endpoint stays halted until the core clears it.
    let buf = sim.alloc(64, 64);
    let x = Transfer {
        endpoint: 0x01,
        data: Segment::new(buf.bus_addr(), 64),
        token: 9,
        flags: usb::TransferFlags::NONE,
    };
    assert_eq!(host.submit(&sim, dev.handle, x), Err(TransferError::Stall));
    sim.run(enumerate::clear_halt(&mut host, &sim, &cfg(), &dev, 0x01))
        .unwrap();
    loopback(&sim, &mut host, &dev, 512, 2).unwrap();
    // A control stall leaves EP0 usable.
    sim.with_device(|m, _| m.device_mut(2).unwrap().faults.stall_next_control = true);
    let r = sim.run(enumerate::get_descriptor(
        &mut host,
        &sim,
        &cfg(),
        &dev,
        &mut scratch,
        usb::wire::ch9::descriptor::DEVICE,
        0,
        18,
        usb::Wait::DeviceDescriptor,
    ));
    // usb_get_descriptor retries after the stall and succeeds.
    assert_eq!(r.unwrap(), 18);
    audit(&sim, &host);
}

#[test]
fn timeout_cancels_the_transfer() {
    let (sim, mut host, mut root, mut scratch) = world();
    attach(&sim, 2, DeviceSpeed::High);
    let (_, dev, _) = bring_up(&sim, &mut host, &mut root, &mut scratch)[0].clone();
    sim.with_device(|m, _| m.device_mut(2).unwrap().faults.nak_bulk_in = true);
    let buf = sim.alloc(512, 64);
    let r = sim.run(transfer_msg(
        &mut host,
        &sim,
        dev.handle,
        Transfer {
            endpoint: 0x81,
            data: Segment::new(buf.bus_addr(), 512),
            token: 5,
            flags: usb::TransferFlags::NONE,
        },
        Duration::from_millis(50),
        Duration::from_millis(1),
    ));
    assert!(matches!(r, Err(TransferError::Timeout(_))), "{r:?}");
    // The endpoint works again once the device answers.
    sim.with_device(|m, _| m.device_mut(2).unwrap().faults.nak_bulk_in = false);
    loopback(&sim, &mut host, &dev, 1024, 3).unwrap();
    audit(&sim, &host);
}

#[test]
fn disconnect_is_seen_and_slot_released() {
    let (sim, mut host, mut root, mut scratch) = world();
    attach(&sim, 1, DeviceSpeed::High);
    let (_, mut dev, _) = bring_up(&sim, &mut host, &mut root, &mut scratch)[0].clone();
    let cfg = cfg();
    sim.with_device(|m, bus| m.detach(1, bus));
    sim.tick();
    host.poll(&sim);
    assert_ne!(host.take_port_changes() & (1 << 1), 0);
    let ev = sim
        .run(root.port_event(&mut host, &sim, &cfg, &mut scratch, 1, false))
        .unwrap();
    assert!(ev.connect_change);
    assert!(!ev.status.connected());
    let slot = dev.handle.0;
    sim.run(enumerate::disconnect(
        &mut root, &mut host, &sim, &cfg, &mut dev,
    ))
    .unwrap();
    assert_eq!(sim.with_device(|m, _| m.slot_state(slot)), None);
    let r = sim
        .run(enumerate::port_connect(
            &mut root,
            &mut host,
            &sim,
            &cfg,
            &mut scratch,
            1,
            ev.status,
            ev.change,
        ))
        .unwrap();
    assert_eq!(r, Connect::Nothing);
    // The slot memory is reused by the next device.
    attach(&sim, 1, DeviceSpeed::High);
    let devs = bring_up(&sim, &mut host, &mut root, &mut scratch);
    assert_eq!(devs.len(), 1);
    loopback(&sim, &mut host, &devs[0].1, 4096, 4).unwrap();
    audit(&sim, &host);
}

/// `usb_alloc_streams` over xHCI: the spare rings become Stream Context
/// Arrays and stream rings, Configure Endpoint installs them, and each
/// stream loops back on its own (completions routed by the TRB's ring;
/// served out of submission order). Then `usb_free_streams` and plain
/// bulk again.
#[test]
fn streams_route_per_stream_and_free() {
    let (sim, mut host, mut root, mut scratch) = world_n::<12, 64>();
    sim.with_device(|m, _| m.attach(3, VirtualDevice::new(DeviceSpeed::Super).with_streams(4)));
    sim.tick();
    let devs = bring_up(&sim, &mut host, &mut root, &mut scratch);
    let (_, dev, _) = &devs[0];
    let t = Duration::from_secs(1);
    // 10 spare rings for 2 endpoints: 5 each, one for the array: 4 streams.
    let n = sim
        .run(host.alloc_streams(&sim, dev.handle, &[0x01, 0x81], 16, t))
        .unwrap();
    assert_eq!(n, 4);
    // Plain submit on a stream endpoint is refused.
    let seg = Segment::new(scratch.bus_addr(), 8);
    let x = |endpoint, token| Transfer {
        endpoint,
        data: seg,
        token,
        flags: usb::TransferFlags::NONE,
    };
    assert_eq!(
        host.submit(&sim, dev.handle, x(0x81, 9)),
        Err(TransferError::Unsupported)
    );
    // IN on streams 1..=4 first (they NAK), then OUT on 4, 3, 2, 1.
    let ins: Vec<D> = (0..4).map(|_| sim.alloc(64, 64)).collect();
    for (s, b) in ins.iter().enumerate() {
        let xfer = Transfer {
            endpoint: 0x81,
            data: Segment::new(b.bus_addr(), 64),
            token: 100 + s as u32,
            flags: usb::TransferFlags::NONE,
        };
        host.submit_stream(&sim, dev.handle, xfer, s as u16 + 1)
            .unwrap();
    }
    let mut outs = Vec::new();
    let mut done = Vec::new();
    for s in [3u16, 1, 4, 2] {
        let mut b = sim.alloc(64, 64);
        b.write_bytes(0, &pattern(16 * usize::from(s), s as u8));
        b.sync_for_device(0, 16 * usize::from(s));
        let xfer = Transfer {
            endpoint: 0x01,
            data: Segment::new(b.bus_addr(), 16 * u32::from(s)),
            token: 200 + u32::from(s),
            flags: usb::TransferFlags::NONE,
        };
        host.submit_stream(&sim, dev.handle, xfer, s).unwrap();
        outs.push(b);
        if s == 3 {
            // Only stream 3 has data: only its IN completes, ahead of 1, 2, 4.
            sim.run(hw::Sleep::sleep(&sim, Duration::from_millis(2)));
            host.poll(&sim);
            while let Some(c) = host.take_completion(dev.handle, 0x81) {
                done.push(c);
            }
            assert_eq!(done.iter().map(|c| c.token).collect::<Vec<_>>(), vec![102]);
        }
    }
    for _ in 0..200 {
        sim.run(hw::Sleep::sleep(&sim, Duration::from_micros(200)));
        host.poll(&sim);
        while let Some(c) = host.take_completion(dev.handle, 0x81) {
            done.push(c);
        }
        if done.len() == 4 {
            break;
        }
    }
    assert_eq!(done.len(), 4, "{done:?}");
    for c in &done {
        assert_eq!(c.status, Ok(()));
        let s = c.token - 100 + 1;
        assert_eq!(c.transferred, 16 * s);
        let mut got = vec![0u8; c.transferred as usize];
        ins[(s - 1) as usize].sync_for_cpu(0, got.len());
        ins[(s - 1) as usize].read_bytes(0, &mut got);
        assert_eq!(got, pattern(got.len(), s as u8));
    }
    while host.take_completion(dev.handle, 0x01).is_some() {}
    // An IN pending on stream 2 is cancelled with the endpoint.
    host.submit_stream(&sim, dev.handle, x(0x81, 7), 2).unwrap();
    sim.run(host.cancel(&sim, dev.handle, 0x81, t)).unwrap();
    assert!(host.submit_stream(&sim, dev.handle, x(0x81, 8), 5).is_err());
    // Back to plain rings.
    sim.run(host.free_streams(&sim, dev.handle, &[0x01, 0x81], t))
        .unwrap();
    loopback(&sim, &mut host, dev, 1000, 3).unwrap();
    // Streams cannot be had on a host-speed device or twice in a row.
    let n = sim.run(host.alloc_streams(&sim, dev.handle, &[0x01, 0x81], 2, t));
    assert_eq!(n, Ok(2));
    assert_eq!(
        sim.run(host.alloc_streams(&sim, dev.handle, &[0x01], 2, t)),
        Err(TransferError::Unsupported)
    );
    audit(&sim, &host);
}

/// Isochronous TDs over xHCI: each packet completes on its own, an IN
/// interval with nothing to send is a zero-length completion (no halt),
/// and the frame counter reads MFINDEX.
#[test]
fn isoch_packets_complete_one_by_one() {
    let (sim, mut host, mut root, mut scratch) = world_n::<4, 64>();
    sim.with_device(|m, _| m.attach(2, VirtualDevice::new(DeviceSpeed::High).with_isoch()));
    sim.tick();
    let devs = bring_up(&sim, &mut host, &mut root, &mut scratch);
    let (_, dev, c) = &devs[0];
    assert_eq!(c.endpoints().len(), 4);
    assert!(host.frame_number().is_some());
    let mut out = sim.alloc(3 * 1024, 64);
    out.write_bytes(0, &pattern(3 * 1024, 7));
    out.sync_for_device(0, 3 * 1024);
    // Three OUT packets of 1000, 1024 and 0 bytes, scheduled ASAP and by frame.
    for (k, len) in [1000u32, 1024, 0].into_iter().enumerate() {
        let xfer = Transfer {
            endpoint: 0x02,
            data: Segment::new(BusAddr(out.bus_addr().0 + 1024 * k as u64), len),
            token: k as u32,
            flags: usb::TransferFlags::NONE,
        };
        let start = if k == 1 {
            IsochStart::Frame(host.frame_number().unwrap().wrapping_add(2))
        } else {
            IsochStart::Asap
        };
        host.submit_isoch(&sim, dev.handle, xfer, start).unwrap();
    }
    // Plain submit on an isochronous endpoint is refused.
    let seg = Segment::new(out.bus_addr(), 8);
    let refused = host.submit(
        &sim,
        dev.handle,
        Transfer {
            endpoint: 0x02,
            data: seg,
            token: 9,
            flags: usb::TransferFlags::NONE,
        },
    );
    assert_eq!(refused, Err(TransferError::Unsupported));
    // Four IN packets: the 2024 bytes come back in 1024-byte packets, the
    // last finds nothing and completes empty.
    let inb = sim.alloc(4 * 1024, 64);
    let mut got = Vec::new();
    for k in 0..4u32 {
        let xfer = Transfer {
            endpoint: 0x82,
            data: Segment::new(BusAddr(inb.bus_addr().0 + 1024 * u64::from(k)), 1024),
            token: 10 + k,
            flags: usb::TransferFlags::NONE,
        };
        // Give the frame-scheduled OUT and the following ASAP interval
        // time to land before submitting the first IN.
        sim.run(hw::Sleep::sleep(
            &sim,
            Duration::from_millis(if k == 0 { 3 } else { 1 }),
        ));
        host.poll(&sim);
        host.submit_isoch(&sim, dev.handle, xfer, IsochStart::Asap)
            .unwrap();
    }
    for _ in 0..100 {
        sim.run(hw::Sleep::sleep(&sim, Duration::from_micros(500)));
        host.poll(&sim);
        while let Some(c) = host.take_completion(dev.handle, 0x82) {
            got.push(c);
        }
        if got.len() == 4 {
            break;
        }
    }
    let lens: Vec<u32> = got.iter().map(|c| c.transferred).collect();
    assert_eq!(lens, vec![1024, 1000, 0, 0], "{got:?}");
    assert!(got.iter().all(|c| c.status.is_ok()));
    let mut outs = Vec::new();
    while let Some(c) = host.take_completion(dev.handle, 0x02) {
        outs.push((c.token, c.transferred, c.status));
    }
    assert_eq!(
        outs,
        vec![(0, 1000, Ok(())), (1, 1024, Ok(())), (2, 0, Ok(()))]
    );
    let mut b = vec![0u8; 2024];
    inb.sync_for_cpu(0, 2024);
    inb.read_bytes(0, &mut b[..1024]);
    inb.read_bytes(1024, &mut b[1024..]);
    let want = pattern(3 * 1024, 7);
    assert_eq!(&b[..1000], &want[..1000]);
    assert_eq!(&b[1000..], &want[1024..2048]);
    audit(&sim, &host);
}

fn take_all<const E: usize, const Q: usize>(
    host: &mut HostN<E, Q>,
    out: &mut Vec<usb::host::Completion>,
) {
    while let Some(c) = host.take_any_completion() {
        out.push(c);
    }
}

/// `TransferFlags::ZERO_PACKET` ends a whole-packet OUT transfer with a
/// zero-length TD (Linux `need_zero_pkt`); it completes once with the data
/// length; a short or flagless transfer gets none.
#[test]
fn zero_packet_flag_adds_a_zero_length_td() {
    let (sim, mut host, mut root, mut scratch) = world();
    attach(&sim, 2, DeviceSpeed::High);
    let (_, dev, _) = bring_up(&sim, &mut host, &mut root, &mut scratch)[0].clone();
    let mut out = sim.alloc(1024, 64);
    out.write_bytes(0, &pattern(1024, 7));
    out.sync_for_device(0, 1024);
    let t = Duration::from_secs(1);
    let p = Duration::from_micros(100);
    let zlp = |sim: &S| sim.with_device(|m, _| m.device(2).unwrap().zero_length_out);
    let before = zlp(&sim);
    let send = |host: &mut Host, len: u32, flags: usb::TransferFlags| {
        let x = Transfer::new(0x01, Segment::new(out.bus_addr(), len), 9).with_flags(flags);
        sim.run(transfer_msg(host, &sim, dev.handle, x, t, p))
    };
    assert_eq!(
        send(&mut host, 512, usb::TransferFlags::ZERO_PACKET),
        Ok(512)
    );
    assert_eq!(zlp(&sim), before + 1);
    assert_eq!(
        send(&mut host, 100, usb::TransferFlags::ZERO_PACKET),
        Ok(100)
    );
    assert_eq!(send(&mut host, 1024, usb::TransferFlags::NONE), Ok(1024));
    assert_eq!(zlp(&sim), before + 1, "only whole-packet flagged transfers");
    // Every byte arrived, in order.
    let inb = sim.alloc(1636, 64);
    let x = Transfer::new(0x81, Segment::new(inb.bus_addr(), 1636), 10);
    assert_eq!(
        sim.run(transfer_msg(&mut host, &sim, dev.handle, x, t, p)),
        Ok(1636)
    );
    audit(&sim, &host);
}

/// With a full completion queue the host stops reading the event ring and
/// says `Backpressure`; nothing is dropped, and once the caller takes
/// completions the rest arrive (also through the interrupt path).
#[test]
fn a_full_completion_queue_is_backpressure_not_loss() {
    let (sim, mut host, mut root, mut scratch) = world_n::<4, 2>();
    attach(&sim, 2, DeviceSpeed::High);
    let (_, dev, _) = bring_up(&sim, &mut host, &mut root, &mut scratch)[0].clone();
    let out = sim.alloc(4 * 64, 64);
    for k in 0..4u32 {
        let x = Transfer::new(
            0x01,
            Segment::new(out.bus_addr().offset(u64::from(k) * 64), 64),
            100 + k,
        );
        host.submit(&sim, dev.handle, x).unwrap();
    }
    sim.advance(Duration::from_millis(5));
    assert_eq!(host.poll(&sim), Polled::Backpressure);
    assert_eq!(host.poll(&sim), Polled::Backpressure, "nothing more fits");
    let mut got = Vec::new();
    take_all(&mut host, &mut got);
    assert_eq!(got.len(), 2);
    // The interrupt path: take the cause, hand it to the host.
    let irq = host.controller().irq_handle(sim.mmio(), false).take_irq();
    assert!(host.on_irq(&sim, irq).any() || host.poll(&sim).any());
    take_all(&mut host, &mut got);
    while host.poll(&sim) != Polled::Idle {
        take_all(&mut host, &mut got);
    }
    take_all(&mut host, &mut got);
    let mut tokens: Vec<u32> = got.iter().map(|c| c.token).collect();
    tokens.sort_unstable();
    assert_eq!(tokens, [100, 101, 102, 103], "each exactly once");
    assert!(got.iter().all(|c| c.status.is_ok() && c.transferred == 64));
    audit(&sim, &host);
    // Taking the host apart gives every slot's memory back.
    let parts = host.into_parts();
    assert_eq!(parts.memory.len(), 4);
}

/// `cancel_transfer` removes one queued transfer; the endpoint's others
/// complete in order, and cancelling something not in flight says so.
#[test]
fn cancel_one_transfer_keeps_the_others() {
    let (sim, mut host, mut root, mut scratch) = world();
    attach(&sim, 2, DeviceSpeed::High);
    let (_, dev, _) = bring_up(&sim, &mut host, &mut root, &mut scratch)[0].clone();
    sim.with_device(|m, _| m.device_mut(2).unwrap().faults.nak_bulk_in = true);
    let inb = sim.alloc(3 * 512, 64);
    for k in 0..3u32 {
        let x = Transfer::new(
            0x81,
            Segment::new(inb.bus_addr().offset(u64::from(k) * 512), 512),
            k + 1,
        );
        host.submit(&sim, dev.handle, x).unwrap();
    }
    sim.advance(Duration::from_millis(2));
    let t = Duration::from_secs(1);
    assert_eq!(
        sim.run(host.cancel_transfer(&sim, dev.handle, 0x81, 2, t)),
        Ok(true)
    );
    assert_eq!(
        sim.run(host.cancel_transfer(&sim, dev.handle, 0x81, 99, t)),
        Ok(false)
    );
    sim.with_device(|m, _| m.device_mut(2).unwrap().faults.nak_bulk_in = false);
    // Two packets of data for the two transfers left.
    let mut out = sim.alloc(1024, 64);
    out.write_bytes(0, &pattern(1024, 3));
    out.sync_for_device(0, 1024);
    let x = Transfer::new(0x01, Segment::new(out.bus_addr(), 1024), 50);
    sim.run(transfer_msg(
        &mut host,
        &sim,
        dev.handle,
        x,
        t,
        Duration::from_micros(100),
    ))
    .unwrap();
    let mut got = Vec::new();
    for _ in 0..100 {
        sim.advance(Duration::from_micros(200));
        host.poll(&sim);
        while let Some(c) = host.take_completion(dev.handle, 0x81) {
            got.push((c.token, c.transferred));
        }
        if got.len() == 2 {
            break;
        }
    }
    assert_eq!(got, [(1, 512), (3, 512)]);
    audit(&sim, &host);
}

#[test]
fn host_retains_its_slots_and_recovers_idle_endpoints() {
    let (sim, mut host, mut root, mut scratch) = world();
    attach(&sim, 1, DeviceSpeed::High);
    attach(&sim, 3, DeviceSpeed::Super);
    let devices = bring_up(&sim, &mut host, &mut root, &mut scratch);
    for (port, dev, _) in &devices {
        loopback(&sim, &mut host, dev, 257, *port).unwrap();
    }
    sim.run(host.suspend(&sim, |_| true)).unwrap();
    assert!(host.suspended());
    assert!(host.frame_number().is_none());
    assert_eq!(
        sim.run(host.disable_device(&sim, devices[0].1.handle, Duration::from_secs(1))),
        Err(TransferError::Busy)
    );
    sim.with_device(|m, _| {
        m.gate_power();
        m.remote_wake(1);
    });
    assert_eq!(
        sim.run(host.resume(&sim, false)),
        Ok(xhci::Resume::Retained)
    );
    assert!(!host.suspended());
    for (port, dev, _) in &devices {
        loopback(&sim, &mut host, dev, 512, *port).unwrap();
    }
    sim.run(host.suspend(&sim, |_| false)).unwrap();
    assert_eq!(sim.run(host.resume(&sim, true)), Ok(xhci::Resume::Reset));
    assert!(host.suspended());
    audit(&sim, &host);
}

#[test]
fn evaluate_context_tracks_link_allowances() {
    use xhci::lpm::{Latency, Usb2Lpm, Usb3Lpm, Usb3Plan};
    let (sim, mut host, mut root, mut scratch) = world_config::<4, 64>(
        ModelConfig {
            usb2_besl: true,
            ..ModelConfig::default()
        },
        xhci::Quirks::LPM_SUPPORT,
    );
    attach(&sim, 1, DeviceSpeed::High);
    attach(&sim, 3, DeviceSpeed::Super);
    let devices = bring_up(&sim, &mut host, &mut root, &mut scratch);
    let hs = devices[0].1.handle;
    let ss = devices[1].1.handle;
    let ext = usb::wire::Usb2Extension {
        attributes: 0b1110 | (5 << 8),
    };
    sim.run(host.set_usb2_lpm(&sim, hs, Usb2Lpm::from_bos(ext)))
        .unwrap();
    assert_eq!(host.max_exit_latency(hs), Ok(500));
    sim.run(host.set_usb2_lpm(&sim, hs, None)).unwrap();
    assert_eq!(host.max_exit_latency(hs), Ok(0));
    let params = usb::lpm::LpmParams {
        mel: 100_001,
        sel: 104_000,
        pel: 103_000,
    };
    let plan = Usb3Lpm {
        u2: Some(Latency::from(params)),
        ..Usb3Lpm::default()
    }
    .plan(host.controller().quirks(), 2, []);
    sim.run(host.set_usb3_lpm(&sim, ss, plan)).unwrap();
    assert_eq!(host.max_exit_latency(ss), Ok(101));
    assert_eq!(host.controller().port(3).portpmsc(), 0x100);
    assert_eq!(
        sim.run(host.set_usb3_lpm(&sim, hs, plan)),
        Err(TransferError::Unsupported)
    );
    sim.run(host.set_usb3_lpm(&sim, ss, Usb3Plan::default()))
        .unwrap();
    assert_eq!(host.max_exit_latency(ss), Ok(0));
    loopback(&sim, &mut host, &devices[1].1, 512, 43).unwrap();
    audit(&sim, &host);
}

#[test]
fn external_isoch_ring_and_secondary_interrupter() {
    use hw::{Mmio, time::ms};
    use xhci::{
        regs::{Iman, InterrupterRegs as Ir},
        wire::{Isoch, NormalFlags},
    };
    let (sim, mut host, mut root, mut scratch) = world();
    sim.with_device(|m, _| m.attach(1, VirtualDevice::new(DeviceSpeed::High).with_isoch()));
    sim.tick();
    let devices = bring_up(&sim, &mut host, &mut root, &mut scratch);
    let dev = devices[0].1.handle;
    let ring = EventRing::new(sim.alloc(4096, 4096), 256).unwrap();
    let mut events = host
        .controller()
        .secondary(sim.mmio(), 1, ring, sim.alloc(64, 64))
        .unwrap();
    let seg = events.start(&sim, true).unwrap();
    assert!(events.active() && seg.len == 4096);
    let desc = usb::host::IsochOffload::lend_isoch(&mut host, &sim, dev, 0x02).unwrap();
    assert!(desc.matches(dev, 2));
    assert_eq!(desc.mapping(), Some(Segment::new(desc.first, TRBS * 16)));
    assert_eq!(desc.slot, dev.0);
    assert_eq!(desc.dci, 4);
    assert_eq!(desc.free, TRBS - 2);
    assert_eq!(host.lend_isoch(&sim, dev, 0x02), Err(TransferError::Busy));
    let data = sim.alloc(1024, 64);
    let xfer = Transfer {
        endpoint: 2,
        data: Segment::new(data.bus_addr(), 4),
        token: 1,
        flags: usb::TransferFlags::NONE,
    };
    assert_eq!(
        host.submit_isoch(&sim, dev, xfer, IsochStart::Asap),
        Err(TransferError::Busy)
    );
    assert_eq!(
        sim.run(host.suspend(&sim, |_| true)),
        Err(xhci::Invalid::Busy.into())
    );
    assert_eq!(
        sim.run(host.configure_endpoints(&sim, dev, &[], ms(50))),
        Err(TransferError::Busy)
    );
    let remote = Isoch {
        buffer: data.bus_addr().0,
        length: 4,
        interrupter: events.index(),
        sia: true,
        flags: NormalFlags {
            ioc: true,
            ..NormalFlags::default()
        },
        ..Isoch::default()
    }
    .encode(desc.cycle);
    sim.with_device(|_, cx| cx.write(desc.first, &remote.to_bytes()));
    host.controller().doorbells().ring(&sim, dev.0, desc.dci, 0);
    sim.run(hw::wait::delay(&sim, ms(1)));
    let ir = host.controller().interrupter_window(sim.mmio(), 1);
    assert!(ir.read(Ir::IMAN).is_set(Iman::IP));
    sim.with_device(|_, cx| assert_eq!(cx.read_u64_le(seg.addr), desc.first.0));
    sim.run(host.reclaim_isoch(&sim, dev, 0x02)).unwrap();
    events.stop(&sim).unwrap();
    assert!(!events.active());
    assert_eq!(ir.read(Ir::IMAN), Iman(0));
    assert_eq!(ir.read(Ir::ERSTBA), 0);
    host.submit_isoch(&sim, dev, xfer, IsochStart::Asap)
        .unwrap();
    sim.run(hw::wait::delay(&sim, ms(1)));
    host.poll(&sim);
    assert_eq!(host.take_completion(dev, 2).unwrap().token, 1);
    audit(&sim, &host);
}
#[test]
fn out_of_range_ports_never_reach_mmio() {
    use hw::time::ms;
    use usb::{PortOp, Topology};
    let (sim, mut host, _, _) = world();
    let before = sim.trace().len();
    for port in [0, host.root_ports() + 1, u8::MAX] {
        assert!(!host.root_port_is_usb3(port));
        assert!(host.root_port_status(port).is_none());
        assert_eq!(
            host.root_port_op(port, PortOp::Set(usb::wire::hub::port_feature::POWER)),
            Err(TransferError::Unsupported)
        );
        assert_eq!(
            sim.run(host.enable_device(&sim, Topology::root(port), Speed::High, ms(2))),
            Err(TransferError::Unsupported)
        );
    }
    assert_eq!(
        sim.run(host.enable_device(
            &sim,
            Topology {
                depth: 8,
                ..Topology::root(1)
            },
            Speed::High,
            ms(2)
        )),
        Err(TransferError::Unsupported)
    );
    assert_eq!(sim.trace().len(), before);
}

#[test]
fn root_hub_refuses_overlapping_reset_commands() {
    use usb::{host::PortOp, wire::hub::port_feature};
    let (sim, mut host, _, _) = world();
    attach(&sim, 3, DeviceSpeed::Super);
    sim.advance(hw::time::ms(30));
    host.root_port_op(3, PortOp::Set(port_feature::BH_PORT_RESET))
        .unwrap();
    for reset in [port_feature::RESET, port_feature::BH_PORT_RESET] {
        assert_eq!(
            host.root_port_op(3, PortOp::Set(reset)),
            Err(TransferError::Busy)
        );
    }
    sim.advance(hw::time::ms(100));
    host.root_port_op(3, PortOp::Set(port_feature::RESET))
        .unwrap();
    sim.with_device(|m, _| m.vanish());
    assert_eq!(
        host.root_port_op(3, PortOp::Clear(port_feature::C_RESET)),
        Err(TransferError::ControllerGone)
    );
}
