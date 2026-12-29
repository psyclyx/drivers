//! Three controllers brought up at once, with no executor, no allocation
//! and no threads: `concurrent_bring_up`.
//!
//! nvme + ahci + virtio-blk on aarch64 `virt`, nvme + ahci + hda on x86
//! q35. Each bring-up is the driver's ordinary `async` control path, run on
//! [`PollingQemuHal`], whose `sleep` is a [`Deadline`](halos::pure::drivers::hw::time::Deadline)
//! that stays `Pending` until it passes instead of spinning. The three
//! futures are pinned on the stack, wrapped in [`hw::exec::Task`](halos::pure::drivers::hw::exec::Task) and
//! polled round-robin by one loop that also does unrelated work (a running
//! checksum, standing in for the rest of a kernel's boot). Whenever a
//! driver waits (an admin completion, a COMRESET debounce, a codec
//! response, a virtqueue completion) its task yields and the loop moves on.
//!
//! Each bring-up records its milestones in a shared `Progress` log. The
//! scenario passes when all three complete and the log is interleaved, not
//! the three disjoint runs that three `block_on`s in a row would give: some
//! device's milestones are split by another device's (two bring-ups made
//! progress interleaved), and the loop made passes in which no driver
//! progressed while one was still waiting on its hardware (it did its own
//! work meanwhile). Nothing depends on which device is fast: a device whose
//! waits all complete on the first poll (QEMU's NVMe and virtio-blk often
//! do) may finish inside one turn.

use core::cell::Cell;
use core::fmt;
use core::pin::pin;
use core::time::Duration;
#[cfg(target_arch = "x86_64")]
use halos::pure::drivers::hda;
use halos::pure::drivers::{ahci, hw, nvme};

use hal_baremetal::CoherentDma;
use halos::pure::drivers::ahci::ctrl::Debounce;
use halos::pure::drivers::ahci::port::Port;
use halos::pure::drivers::ahci::wire::DeviceClass;
use halos::pure::drivers::hw::exec::Task;
use halos::pure::drivers::hw::testing::assert_send;
use halos::pure::drivers::hw::{Instant, PciId};

use crate::bus::{FunctionConfig, bar, bar0};
use crate::ctx::{Ctx, DEVICE_ICH9_AHCI, DEVICE_QEMU_NVME, VENDOR_INTEL, VENDOR_REDHAT_QEMU};
use crate::hal::PollingQemuHal;
use crate::mmio::Mapped;
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// Index of each device in the log.
const NVME: u8 = 0;
const AHCI: u8 = 1;
const THIRD: u8 = 2;
/// Display names, by index.
#[cfg(target_arch = "aarch64")]
const NAMES: [&str; 3] = ["nvme", "ahci", "virtio-blk"];
#[cfg(target_arch = "x86_64")]
const NAMES: [&str; 3] = ["nvme", "ahci", "hda"];
/// Log capacity: milestones across all three.
const LOG: usize = 32;
/// The whole run must finish within this: a hang guard, not a timing
/// check (a bring-up takes ~300 ms; a loaded host may stretch it).
const BOUND: Duration = Duration::from_secs(30);
/// The AHCI port QEMU attaches the disk to.
const AHCI_PORT: u8 = 0;

type Res<T> = core::result::Result<T, Failure>;

fn err(e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{e}"))
}

fn err_dbg(e: impl fmt::Debug) -> Failure {
    Failure::new(false, format_args!("{e:?}"))
}

fn alloc(ctx: &mut Ctx, len: usize, align: usize) -> Res<CoherentDma> {
    ctx.dma
        .alloc(len, align)
        .ok_or_else(|| Failure::new(false, format_args!("dma: out of memory ({len} B)")))
}

/// One milestone of one device, as the loop saw it.
#[derive(Debug, Clone, Copy)]
struct Step {
    dev: u8,
    what: &'static str,
    pass: u32,
    at: Instant,
}

/// The shared milestone log. `Cell`s, because three futures hold `&` to it
/// at once; nothing else touches it while they run.
struct Progress {
    steps: [Cell<Option<Step>>; LOG],
    len: Cell<usize>,
    pass: Cell<u32>,
    hal: PollingQemuHal,
}

impl Progress {
    fn new() -> Self {
        Self {
            steps: [const { Cell::new(None) }; LOG],
            len: Cell::new(0),
            pass: Cell::new(0),
            hal: PollingQemuHal::polling(),
        }
    }

    fn mark(&self, dev: u8, what: &'static str) {
        let n = self.len.get();
        if let Some(slot) = self.steps.get(n) {
            slot.set(Some(Step {
                dev,
                what,
                pass: self.pass.get(),
                at: self.hal.now(),
            }));
            self.len.set(n + 1);
        }
    }

    fn iter(&self) -> impl Iterator<Item = Step> + '_ {
        self.steps[..self.len.get()].iter().filter_map(Cell::get)
    }
}

/// NVMe: enable, identify the controller, negotiate one I/O queue pair,
/// identify namespace 1, disable.
async fn nvme_up(
    hal: &PollingQemuHal,
    log: &Progress,
    mut ctrl: nvme::Controller<Mapped, CoherentDma>,
    mut idbuf: CoherentDma,
) -> Res<()> {
    log.mark(NVME, "start");
    ctrl.enable(hal).await.map_err(err)?;
    log.mark(NVME, "enabled");
    let id = ctrl
        .identify_controller(hal, &mut idbuf)
        .await
        .map_err(err)?;
    ensure!(
        id.sn.starts_with(b"deadbeef"),
        "nvme: serial should be 'deadbeef'"
    );
    log.mark(NVME, "identified");
    let granted = ctrl.set_io_queue_count(hal, 1).await.map_err(err)?;
    ensure!(granted >= 1, "nvme: no I/O queues granted");
    log.mark(NVME, "queues");
    let ns = ctrl
        .identify_namespace(hal, 1, &mut idbuf)
        .await
        .map_err(err)?;
    ensure!(ns.is_present(), "nvme: namespace 1 not present");
    log.mark(NVME, "namespace");
    ctrl.disable(hal).await.map_err(err)?;
    log.mark(NVME, "disabled");
    Ok(())
}

/// AHCI: BIOS handoff, HBA reset, port init, COMRESET, IDENTIFY.
async fn ahci_up(
    hal: &PollingQemuHal,
    log: &Progress,
    ctrl: ahci::ctrl::Controller<Mapped>,
    mut port: Port<Mapped, CoherentDma>,
    mut idbuf: CoherentDma,
) -> Res<()> {
    log.mark(AHCI, "start");
    ctrl.bios_handoff(hal).await.map_err(err)?;
    ctrl.reset(hal).await.map_err(err)?;
    log.mark(AHCI, "hba reset");
    port.init(hal).await.map_err(err)?;
    log.mark(AHCI, "port init");
    let class = port.reset_link(hal, Debounce::Normal).await.map_err(err)?;
    ensure!(class == DeviceClass::Ata, "ahci: found {class:?}, not ATA");
    log.mark(AHCI, "link up");
    let id = port.identify(hal, &mut idbuf, class).await.map_err(err)?;
    ensure!(
        id.model_str().starts_with(b"QEMU HARDDISK"),
        "ahci: model should be QEMU HARDDISK"
    );
    log.mark(AHCI, "identified");
    Ok(())
}

/// virtio-blk: reset, negotiate, one split queue, `DRIVER_OK`, read sector
/// 0, reset.
#[cfg(target_arch = "aarch64")]
async fn third_up(hal: &PollingQemuHal, log: &Progress, dev: VirtioBlk) -> Res<()> {
    use halos::pure::drivers::hw::{DmaBuffer, Segment};
    use halos::pure::drivers::virtio::blk::{self, ReqBuf, Request, Transfer};
    use halos::pure::drivers::virtio::features::Features;
    use halos::pure::drivers::virtio::ring::layout::MODERN_ALIGN;
    use halos::pure::drivers::virtio::ring::split::SplitQueue;
    use halos::pure::drivers::virtio::ring::{QueueOptions, Virtqueue};

    use crate::virtio::{RING, Split};

    let VirtioBlk {
        mut ctrl,
        ring,
        mut hdrs,
        data,
    } = dev;
    log.mark(THIRD, "start");
    ctrl.reset(hal).await.map_err(err)?;
    log.mark(THIRD, "reset");
    let f = ctrl
        .negotiate(hal, blk::wanted(ctrl.kind()).without(Features::RING_PACKED))
        .map_err(err)?;
    ctrl.features_ok(hal).map_err(err)?;
    let opts = QueueOptions::from_features(f).polled();
    let mut vq: Split = SplitQueue::new(
        RING,
        ring,
        MODERN_ALIGN,
        ctrl.notifier(0).map_err(err)?,
        opts,
    )
    .map_err(err)?;
    ctrl.setup_queue(hal, 0, RING, &vq.addrs()).map_err(err)?;
    ctrl.set_queue_vector(0, None).map_err(err)?;
    ctrl.set_config_vector(None).map_err(err)?;
    ctrl.enable_queue(0);
    ctrl.driver_ok(hal).map_err(err)?;
    log.mark(THIRD, "driver ok");
    let segs = [Segment::new(data.bus_addr(), 4096)];
    let xfer = Transfer::new(Request::In { sector: 0 }, &segs);
    let n = blk::exec(
        hal,
        &mut vq,
        &xfer,
        &ReqBuf { offset: 0 },
        &mut hdrs,
        1u32,
        ctrl.timeouts(),
    )
    .await
    .map_err(err)?;
    ensure!(n == 4097, "virtio-blk: read returned {n} bytes");
    log.mark(THIRD, "read");
    ctrl.reset(hal).await.map_err(err)?;
    log.mark(THIRD, "reset again");
    Ok(())
}

/// The virtio-blk controller and its memory.
#[cfg(target_arch = "aarch64")]
struct VirtioBlk {
    ctrl: crate::virtio::Ctrl,
    ring: CoherentDma,
    hdrs: CoherentDma,
    data: CoherentDma,
}

#[cfg(target_arch = "aarch64")]
fn third(ctx: &mut Ctx) -> Res<VirtioBlk> {
    use halos::pure::drivers::virtio::ring::layout::{MODERN_ALIGN, SplitLayout};
    let Some((func, ctrl)) = crate::virtio::find_blk(ctx, false)? else {
        skip!("no modern virtio-blk without packed rings on the bus");
    };
    println!("  virtio-blk at {}", func.bdf);
    Ok(VirtioBlk {
        ctrl,
        ring: alloc(
            ctx,
            SplitLayout::size(crate::virtio::RING, MODERN_ALIGN),
            4096,
        )?,
        hdrs: alloc(ctx, 4096, 4096)?,
        data: alloc(ctx, 4096, 4096)?,
    })
}

/// HDA: controller reset (`init_chip`), codec probe, read the codec's
/// vendor id, stop.
#[cfg(target_arch = "x86_64")]
async fn third_up(
    hal: &PollingQemuHal,
    log: &Progress,
    mut ctrl: hda::Controller<Mapped, CoherentDma>,
) -> Res<()> {
    use halos::pure::drivers::hda::wire::verb::param;
    log.mark(THIRD, "start");
    ctrl.init_chip(hal, true).await.map_err(err)?;
    ensure!(ctrl.codec_mask() != 0, "hda: no codecs in STATESTS");
    log.mark(THIRD, "chip init");
    let mask = ctrl.detect_codecs(hal).await.map_err(err)?;
    log.mark(THIRD, "codecs");
    let cad = mask.trailing_zeros() as u8;
    let vendor = ctrl
        .read_parm(hal, cad, 0, param::VENDOR_ID)
        .await
        .map_err(err)?;
    ensure!(vendor >> 16 == 0x1af4, "hda: codec vendor {vendor:#x}");
    log.mark(THIRD, "vendor id");
    ctrl.stop_chip(hal).await.map_err(err)?;
    log.mark(THIRD, "stopped");
    Ok(())
}

#[cfg(target_arch = "x86_64")]
fn third(ctx: &mut Ctx) -> Res<hda::Controller<Mapped, CoherentDma>> {
    use crate::ctx::DEVICE_INTEL_HDA_ICH6;
    let Some(func) = ctx
        .pci
        .find(PciId::new(VENDOR_INTEL, DEVICE_INTEL_HDA_ICH6))
        .copied()
    else {
        skip!("no Intel HDA controller on the bus");
    };
    let cfgsp = FunctionConfig::new(&ctx.cfg, func.bdf);
    let Some(cfg) = hda::Config::for_pci(hw::PciKey::read_from(&cfgsp)) else {
        fail!("snd-hda-intel would not bind {}", func.bdf);
    };
    let rb = alloc(ctx, 4096, 4096)?;
    let posbuf = alloc(ctx, 4096, 4096)?;
    let ctrl = hda::Controller::new(bar0(&func)?, rb, Some(posbuf), cfg).map_err(err)?;
    ctrl.init_pci(&FunctionConfig::new(&ctx.cfg, func.bdf));
    println!("  hda at {}", func.bdf);
    Ok(ctrl)
}

/// Bring all three up at once; check they finished and interleaved.
pub fn bring_up(ctx: &mut Ctx) -> Result {
    // Attach (sync, touches nothing that waits) and allocate first: the
    // futures then own everything they need.
    let Some(nv) = ctx
        .pci
        .find(PciId::new(VENDOR_REDHAT_QEMU, DEVICE_QEMU_NVME))
        .copied()
    else {
        skip!("no NVMe controller on the bus");
    };
    let Some(nv_cfg) = nvme::Config::for_pci(hw::PciKey::read_from(&FunctionConfig::new(
        &ctx.cfg, nv.bdf,
    ))) else {
        fail!("nvme_id_table does not bind {}", nv.bdf);
    };
    let sq = alloc(ctx, 4096, 4096)?;
    let cq = alloc(ctx, 4096, 4096)?;
    let nv_id = alloc(ctx, 4096, 4096)?;
    let nvme = nvme::Controller::new(bar0(&nv)?, sq, cq, nv_cfg).map_err(err)?;
    println!("  nvme at {}", nv.bdf);

    let Some(ah) = ctx
        .pci
        .find(PciId::new(VENDOR_INTEL, DEVICE_ICH9_AHCI))
        .copied()
    else {
        skip!("no ICH9 AHCI controller on the bus");
    };
    let Some(ah_cfg) = ahci::ctrl::Config::for_pci(hw::PciKey::read_from(&FunctionConfig::new(
        &ctx.cfg, ah.bdf,
    ))) else {
        fail!("ahci_pci_tbl does not bind {}", ah.bdf);
    };
    let ah_regs = bar(&ah, 5)?;
    let ahci = ahci::ctrl::Controller::<Mapped>::new(ah_regs, ah_cfg).map_err(err)?;
    ensure!(
        ahci.has_port(AHCI_PORT),
        "ahci: port {AHCI_PORT} not implemented"
    );
    let pc = ahci.port_config_with(AHCI_PORT, 16).map_err(err_dbg)?;
    let cmd_list = alloc(ctx, pc.layout.cmd_list_bytes(), 1024)?;
    let rx_fis = alloc(ctx, pc.layout.rx_fis_bytes(), 256)?;
    let tables = alloc(ctx, pc.layout.cmd_tables_bytes(), 128)?;
    let ah_id = alloc(ctx, 512, 512)?;
    let port: Port<Mapped, CoherentDma> =
        Port::new(pc, ah_regs, cmd_list, rx_fis, tables).map_err(err_dbg)?;
    println!("  ahci at {}", ah.bdf);

    let dev3 = third(ctx)?;

    let hal = PollingQemuHal::polling();
    // The drivers' control futures over hal-baremetal's types are `Send`
    // (cohesion pass 4, D5.4): each is built and dropped unpolled, so this
    // is a compile-time check. (The milestone futures below are not `Send`:
    // they share the `Cell`-based log.)
    let (mut nvme, mut port, mut dev3) = (nvme, port, dev3);
    assert_send(&nvme.enable(&hal));
    assert_send(&ahci.reset(&hal));
    assert_send(&port.reset_link(&hal, Debounce::Normal));
    #[cfg(target_arch = "aarch64")]
    assert_send(&dev3.ctrl.reset(&hal));
    #[cfg(target_arch = "x86_64")]
    assert_send(&dev3.init_chip(&hal, true));

    let log = Progress::new();
    let a = pin!(nvme_up(&hal, &log, nvme, nv_id));
    let b = pin!(ahci_up(&hal, &log, ahci, port, ah_id));
    let c = pin!(third_up(&hal, &log, dev3));
    let (mut a, mut b, mut c) = (Task::new(a), Task::new(b), Task::new(c));

    // The round-robin loop. `&`, not `&&`: every task is polled every pass.
    let t0 = hal.now();
    let mut passes = 0u32;
    let mut idle = 0u32;
    let mut work = Fnv::new();
    loop {
        log.pass.set(passes);
        let before = log.len.get();
        let done = a.poll() & b.poll() & c.poll();
        // A pass to itself: no driver progressed, and at least one is still
        // mid-bring-up (waiting on its hardware).
        if log.len.get() == before && !done {
            idle += 1;
        }
        // Unrelated boot work: a slice of a checksum.
        work.feed(passes);
        if done {
            break;
        }
        passes += 1;
        if hal.now() - t0 > BOUND {
            let (da, db, dc) = (a.is_done(), b.is_done(), c.is_done());
            fail!(
                "not done after {BOUND:?} ({passes} passes): {} {da}, {} {db}, {} {dc}",
                NAMES[0],
                NAMES[1],
                NAMES[2]
            );
        }
    }
    let total = hal.now() - t0;
    for (name, r) in [
        (NAMES[0], a.take()),
        (NAMES[1], b.take()),
        (NAMES[2], c.take()),
    ] {
        match r {
            Some(Ok(())) => {}
            Some(Err(f)) => fail!("{name}: {f}"),
            None => fail!("{name}: no result"),
        }
    }

    // What happened, in order.
    println!(
        "  {} passes in {total:?}, {idle} with no driver progress; checksum {:#018x}",
        passes + 1,
        work.0
    );
    for s in log.iter() {
        println!(
            "    pass {:>5}  +{:>9?}  {:<10} {}",
            s.pass,
            s.at - t0,
            NAMES[usize::from(s.dev)],
            s.what
        );
    }
    let mut order = crate::runner::ArrayString::<96>::new();
    for s in log.iter() {
        let _ = fmt::Write::write_str(&mut order, &NAMES[usize::from(s.dev)][..1]);
    }
    println!("  order: {order}");

    // Interleaved, not sequential. Three `block_on`s in a row would log
    // `nnnnn aaaaa vvvvv`: three disjoint runs. What the claim needs, and
    // nothing about which device is fast (QEMU's NVMe and virtio-blk can
    // finish inside their first poll, so their spans may not overlap
    // anything):
    // * every bring-up completed (checked above);
    // * some device's milestones are split by another device's, so the
    //   progress of at least two bring-ups interleaved;
    // * the loop had passes to itself while a bring-up was still waiting
    //   on its hardware.
    let mut span = [(0usize, 0usize, 0usize); 3]; // first, last, count
    for dev in [NVME, AHCI, THIRD] {
        let mut mine = log
            .iter()
            .enumerate()
            .filter(|(_, s)| s.dev == dev)
            .map(|(i, _)| i);
        let Some(first) = mine.next() else {
            fail!("{} recorded nothing", NAMES[usize::from(dev)]);
        };
        let (last, count) = mine.fold((first, 1), |(_, n), i| (i, n + 1));
        span[usize::from(dev)] = (first, last, count);
    }
    // Device `d` with another device's milestone inside its span, and that
    // other device.
    let interleaved = span
        .iter()
        .enumerate()
        .find_map(|(dev, &(first, last, _))| {
            log.iter()
                .enumerate()
                .find(|&(at, step)| first < at && at < last && usize::from(step.dev) != dev)
                .map(|(_, step)| (dev, usize::from(step.dev)))
        });
    let split = span
        .iter()
        .filter(|&&(first, last, count)| last - first + 1 > count)
        .count();
    let Some((outer, inner)) = interleaved else {
        fail!("no bring-up interleaved with another's: the run was effectively sequential");
    };
    println!(
        "  {split} of 3 bring-ups interleaved with another's milestones ({} around {})",
        NAMES[outer], NAMES[inner]
    );
    ensure!(
        idle > 0,
        "the loop never got a pass in while a bring-up waited"
    );
    Ok(())
}

/// FNV-1a over the pass numbers: work the loop does that has nothing to do
/// with any of the three devices.
struct Fnv(u64);

impl Fnv {
    const fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }
    fn feed(&mut self, v: u32) {
        for b in v.to_le_bytes() {
            self.0 = (self.0 ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    }
}
