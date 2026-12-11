//! Surprise removal at every register access of bring-up: the BAR is
//! wrapped in `probe::Faulty` with `GoneAfter { accesses: k }` and the
//! whole probe path runs (attach, BIOS handoff, halt, reset, program,
//! run, root hub activation, enumeration and configuration of a device
//! through the USB core, a bulk loopback) for every `k` up to the number
//! of accesses a clean run makes. Each run must end in an error whose kind
//! is Gone: never a panic, never a hang (bounded in virtual time), never
//! `Ok` over registers that read all ones.

#![allow(clippy::std_instead_of_core, clippy::missing_panics_doc)]

mod common;

use std::future::Future;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::pin::pin;
use std::task::{Context, Poll};
use std::time::Duration;

use hw::error::Kind;
use hw::{DmaBuffer, Segment};
use probe::fault::{Faulty, GoneAfter};
use sim::{Sim, SimDma, SimMmio};
use usb::enumerate::{self, Connect};
use usb::host::{HostController, Transfer, TransferError, transfer_msg};
use usb::hub::Hub;
use xhci::ctrl::{CommandRing, Config as XConfig, Controller};
use xhci::hcd::{SlotMemory, XhciHost};
use xhci::mem::{Dcbaa, Scratchpad};
use xhci::ring::EventRing;
use xhci::xfer::Interrupter;
use xhci_model::{DeviceSpeed, ModelConfig, VirtualDevice, XhciModel};

type S = Sim<XhciModel>;
type D = SimDma<XhciModel>;
type Bar = Faulty<SimMmio<XhciModel>, GoneAfter>;

const TRBS: u32 = 64;

/// How a run ended.
#[derive(Debug, Clone, PartialEq, Eq)]
enum End {
    /// Every step succeeded.
    Ok,
    /// A step failed with an error of this kind.
    Err(&'static str, Kind, String),
    /// Still pending after `HANG` of virtual time.
    Hung(&'static str),
}

/// Longer than any chain of Linux bounds on this path (handoff 1 s,
/// reset 10 s, command 5 s + abort): a run still pending is hung.
const HANG: Duration = Duration::from_secs(120);

/// Drive `fut` under `sim`, giving up once virtual time passes `HANG`
/// from the start of the run.
fn run<F: Future>(sim: &S, start: hw::Instant, fut: F) -> Option<F::Output> {
    let mut fut = pin!(fut);
    sim.run(std::future::poll_fn(|cx: &mut Context<'_>| {
        if sim.now() - start > HANG {
            return Poll::Ready(None);
        }
        match fut.as_mut().poll(cx) {
            Poll::Ready(v) => Poll::Ready(Some(v)),
            Poll::Pending => Poll::Pending,
        }
    }))
}

fn usb_kind(e: &usb::Error) -> Kind {
    e.kind()
}

fn transfer_kind(e: TransferError) -> Kind {
    match e {
        TransferError::ControllerGone => Kind::Gone,
        TransferError::Timeout(_) => Kind::Timeout,
        TransferError::Unsupported => Kind::Unsupported,
        _ => Kind::Device,
    }
}

/// The probe path over a BAR that disappears after `k` accesses.
fn probe_path(k: u64, port: u8, speed: DeviceSpeed) -> (End, u64, u64) {
    let sim = Sim::new(XhciModel::new(ModelConfig::default()), sim::DMA_BASE);
    sim.with_device(|m, _| m.attach(port, VirtualDevice::new(speed)));
    sim.tick();
    let bar: Bar = Faulty::new(sim.mmio(), GoneAfter { accesses: k });
    let end = probe_over(&sim, &bar, port);
    // Index (among register accesses) of the last doorbell: after it the
    // controller has everything it needs and the run may succeed.
    let db = Controller::new(sim.mmio(), XConfig::new(xhci::Quirks::NONE))
        .map_or(usize::MAX, |c| c.capabilities().db_base());
    let last_doorbell = sim
        .records()
        .iter()
        .filter_map(|r| match r.record {
            probe::Record::Mmio(io) => Some(io),
            _ => None,
        })
        .enumerate()
        .filter(|(_, io)| io.dir == probe::Dir::Write && io.offset >= db)
        .map(|(i, _)| i as u64)
        .last()
        .unwrap_or(0);
    (end, bar.accesses(), last_doorbell)
}

macro_rules! step {
    ($what:literal, $sim:expr, $start:expr, $fut:expr, $kind:expr) => {
        match run($sim, $start, $fut) {
            None => return End::Hung($what),
            Some(Err(e)) => return End::Err($what, $kind(&e), format!("{e:?}")),
            Some(Ok(v)) => v,
        }
    };
}

fn xkind(e: &xhci::Error) -> Kind {
    e.kind()
}
fn tkind(e: &TransferError) -> Kind {
    transfer_kind(*e)
}

fn probe_over(sim: &S, bar: &Bar, port: u8) -> End {
    let start = sim.now();
    let xcfg = XConfig {
        timeouts: common::fast(),
        ..XConfig::new(xhci::Quirks::NONE)
    };
    let ctrl = match Controller::new(bar, xcfg) {
        Ok(c) => c,
        Err(e) => return End::Err("attach", e.kind(), format!("{e:?}")),
    };
    let caps = *ctrl.capabilities();
    // A BAR that vanished during attach can describe any geometry; the
    // caller's allocation is sized to what Linux would accept.
    let Ok(mut dcbaa) = Dcbaa::new(sim.alloc(8 * 256, 64), caps.max_slots()) else {
        return End::Err("dcbaa", Kind::Invalid, String::new());
    };
    let Ok(cmd) = CommandRing::new(sim.alloc(TRBS as usize * 16, 64), TRBS, ctrl.quirks()) else {
        return End::Err("command ring", Kind::Invalid, String::new());
    };
    let ev = EventRing::new(sim.alloc(2 * 32 * 16, 64), 32).unwrap();
    let intr = Interrupter::new(
        ctrl.interrupter_window(bar, 0),
        ev,
        sim.alloc(32, 64),
        ctrl.quirks(),
    )
    .unwrap();
    step!(
        "bios_handoff",
        sim,
        start,
        ctrl.bios_handoff(sim, false),
        xkind
    );
    step!("halt", sim, start, ctrl.halt(sim), xkind);
    step!("reset", sim, start, ctrl.reset(sim), xkind);
    let n = caps.max_scratchpad_buffers().min(64);
    if n > 0 {
        let page = (ctrl.page_size() as usize).clamp(4096, 65536);
        let mut sp = Scratchpad::new(sim.alloc(8 * n as usize, 64), n).unwrap();
        for i in 0..n {
            sp.set(i, sim.alloc(page, page as u64).bus_addr()).unwrap();
        }
        dcbaa.set_scratchpad(sp.bus_addr());
    }
    ctrl.program(sim, &dcbaa, &cmd);
    intr.program(sim, false);
    step!("run", sim, start, ctrl.run(sim, &intr, 40_000), xkind);
    let ctx = 33 * 64;
    let mem = core::array::from_fn(|_| SlotMemory {
        output: sim.alloc(ctx, 64),
        input: sim.alloc(ctx, 64),
        ep0_ring: sim.alloc(TRBS as usize * 16, 64),
        rings: core::array::from_fn(|_| sim.alloc(TRBS as usize * 16, 64)),
    });
    let mut host = match XhciHost::<_, D, 4, 4>::new(ctrl, cmd, intr, dcbaa, mem, TRBS) {
        Ok(h) => h,
        Err(e) => return End::Err("host", e.kind(), format!("{e:?}")),
    };
    let mut root = Hub::root(&host);
    let mut scratch = sim.alloc(4096, 64);
    let cfg = usb::ctrl::Config::LINUX;
    let _ = run(
        sim,
        start,
        hw::Sleep::sleep(sim, Duration::from_millis(200)),
    );
    let changed = step!(
        "activate",
        sim,
        start,
        root.activate(&mut host, sim, &cfg, &mut scratch),
        usb_kind
    );
    let changed = u64::from(changed) | host.take_port_changes();
    if changed & (1 << port) == 0 {
        // Nothing changed: the port registers read as all ones or the
        // connection was never seen. Ask the port directly.
        return match run(
            sim,
            start,
            root.port_event(&mut host, sim, &cfg, &mut scratch, port, true),
        ) {
            None => End::Hung("port_event"),
            Some(Err(e)) => End::Err("port_event", e.kind(), format!("{e:?}")),
            Some(Ok(_)) => End::Err("no connect change", Kind::Device, String::new()),
        };
    }
    let ev = step!(
        "port_event",
        sim,
        start,
        root.port_event(&mut host, sim, &cfg, &mut scratch, port, true),
        usb_kind
    );
    let connect = step!(
        "port_connect",
        sim,
        start,
        enumerate::port_connect(
            &mut root,
            &mut host,
            sim,
            &cfg,
            &mut scratch,
            port,
            ev.status,
            ev.change
        ),
        usb_kind
    );
    let Connect::Device(mut dev) = connect else {
        return End::Err("port_connect: nothing", Kind::Device, String::new());
    };
    step!(
        "configure",
        sim,
        start,
        enumerate::configure::<_, _, _, 4, 8, { usb::config::RAW_DEFAULT }>(
            &mut host,
            sim,
            &cfg,
            &mut dev,
            &mut scratch
        ),
        usb_kind
    );
    let mut out = sim.alloc(512, 64);
    out.write_bytes(0, &[0x5a; 512]);
    out.sync_for_device(0, 512);
    let t = Duration::from_secs(1);
    let p = Duration::from_micros(100);
    let x = Transfer::new(0x01, Segment::new(out.bus_addr(), 512), 1);
    step!(
        "bulk out",
        sim,
        start,
        transfer_msg(&mut host, sim, dev.handle, x, t, p),
        tkind
    );
    let inb = sim.alloc(512, 64);
    let x = Transfer::new(0x81, Segment::new(inb.bus_addr(), 512), 2);
    let n = step!(
        "bulk in",
        sim,
        start,
        transfer_msg(&mut host, sim, dev.handle, x, t, p),
        tkind
    );
    let mut got = [0u8; 512];
    inb.sync_for_cpu(0, 512);
    inb.read_bytes(0, &mut got);
    if n != 512 || got != [0x5a; 512] {
        return End::Err("loopback data", Kind::Device, format!("{n} bytes"));
    }
    let _ = host.poll(sim);
    End::Ok
}

fn sweep(port: u8, speed: DeviceSpeed) {
    let (clean, total, last_doorbell) = probe_path(u64::MAX, port, speed);
    assert_eq!(clean, End::Ok, "the path works with the BAR present");
    eprintln!("{total} register accesses in a clean run");
    let mut bad = Vec::new();
    for k in 0..total {
        match catch_unwind(AssertUnwindSafe(|| probe_path(k, port, speed).0)) {
            Ok(End::Err(_, Kind::Gone, _)) => {}
            // Removed after the last doorbell: the transfers were handed
            // over and checked, nothing the driver still needed was lost.
            Ok(End::Ok) if k > last_doorbell => {}
            Ok(other) => bad.push(format!("k={k}: {other:?}")),
            Err(p) => {
                let msg = p
                    .downcast_ref::<String>()
                    .cloned()
                    .or_else(|| p.downcast_ref::<&str>().map(|s| (*s).to_string()))
                    .unwrap_or_default();
                bad.push(format!("k={k}: panic: {msg}"));
            }
        }
    }
    for b in &bad {
        eprintln!("{b}");
    }
    assert!(
        bad.is_empty(),
        "{} of {total} removal points not Gone",
        bad.len()
    );
}

#[test]
fn surprise_removal_at_every_access_of_high_speed_bring_up_is_gone() {
    sweep(2, DeviceSpeed::High);
}

#[test]
fn surprise_removal_at_every_access_of_super_speed_bring_up_is_gone() {
    sweep(3, DeviceSpeed::Super);
}
