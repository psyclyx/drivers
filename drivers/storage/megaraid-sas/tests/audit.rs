//! `probe` audits over the driver's own bring-up and I/O, a surprise
//! removal at every register access of bring-up, and the control
//! futures' `Send`-ness and sizes.
//!
//! * Fences and syncs: bring-up, a block written and read back the way a
//!   block layer does it, a cache flush and shutdown; `probe::audit::fences`
//!   and `probe::audit::sync` must find nothing against
//!   [`megaraid_sas::regs::MEGASAS`].
//! * Removal: the register BAR wrapped in `probe::Faulty` with
//!   `Removal::after(k)` for every `k` up to the access count of a clean
//!   bring-up; every run ends `Gone` (or `Ok` having lost no reads)
//!   within bounded virtual time, without a panic.

mod common;

use core::time::Duration;

use common::*;
use hw::{DmaBuffer, Kind, Segment};
use megaraid_sas::ctrl::Controller;
use megaraid_sas::io::{IoQueue, Request, Target, frame_pool_bytes};
use megaraid_sas::regs::MEGASAS;
use megaraid_sas::wire::dcmd::{LD_LIST_SIZE, MR_DCMD_CTRL_SHUTDOWN};
use megaraid_sas_model::{MegasasModel, ModelConfig};
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode};
use scsi::Command;
use sim::{DMA_BASE, Sim};

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!(
        "{}",
        decode::with(MEGASAS).span(t, from.saturating_sub(4), to)
    );
}

fn scenario(m: ModelConfig) -> Vec<Stamped> {
    let (sim, mut ctrl) = world(m);
    let mut up = bring_up(&sim, &mut ctrl, 8);
    let data = pattern(4096, 11);
    let src = filled(&sim, &data);
    let c = run(
        &sim,
        &mut up.q,
        Target::Logical(0),
        Command::write10(3, 8, false, 512),
        &[Segment::new(src.bus_addr(), 4096)],
    );
    assert!(c.outcome.is_good());
    let dst = sim.alloc(4096, 4096);
    let c = run(
        &sim,
        &mut up.q,
        Target::Logical(0),
        Command::read10(3, 8, false, 512),
        &[
            Segment::new(dst.bus_addr(), 2048),
            Segment::new(dst.bus_addr().offset(2048), 2048),
        ],
    );
    assert!(c.outcome.is_good());
    assert!(contents(&dst, 4096) == data);
    // A CHECK CONDITION's sense, read as the mid-layer would.
    let c = run(
        &sim,
        &mut up.q,
        Target::Logical(0),
        Command::read10(1 << 20, 1, false, 512),
        &[Segment::new(dst.bus_addr(), 512)],
    );
    let mut sense = [0u8; 96];
    up.q.sense(c.tag, &mut sense);
    sim.run(ctrl.flush_cache(&sim)).unwrap();
    sim.run(ctrl.shutdown(&sim, MR_DCMD_CTRL_SHUTDOWN)).unwrap();
    sim.records()
}

fn audit_clean(m: ModelConfig) {
    let t = scenario(m);
    let unfenced: Vec<_> = audit::fences(&t, MEGASAS).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "megaraid-sas: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(&t, MEGASAS).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(
        unsynced,
        [],
        "megaraid-sas: DMA accesses without cache maintenance"
    );
}

#[test]
fn bring_up_io_and_shutdown_are_fenced_and_synced() {
    audit_clean(ModelConfig::default());
}

#[test]
fn qemu_mode_is_fenced_and_synced() {
    audit_clean(ModelConfig {
        qemu: true,
        ..ModelConfig::default()
    });
}

#[test]
fn adapter_reset_is_fenced_and_synced() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let mut up = bring_up(&sim, &mut ctrl, 8);
    let src = filled(&sim, &pattern(512, 2));
    sim.with_device(|m, cx| m.inject(cx, megaraid_sas_model::Inject::Hang));
    up.q.submit(
        &sim,
        &Request {
            target: Target::Logical(0),
            lun: 0,
            command: Command::write10(0, 1, false, 512),
            data: &[Segment::new(src.bus_addr(), 512)],
        },
    )
    .unwrap();
    sim.run(ctrl.recover(&sim, &mut up.q, |_| {})).unwrap();
    let t = sim.records();
    assert_eq!(audit::fences(&t, MEGASAS).count(), 0);
    assert_eq!(audit::sync(&t, MEGASAS).count(), 0);
}

/// Every bound a bring-up waits on (180 s at most, a fault check every
/// 5 s) is below this; a run that outlives it is a hang.
const HANG: Duration = Duration::from_secs(600);

fn removed_after(k: u64) -> (Result<(), megaraid_sas::Error>, u64, u64) {
    let sim = Sim::new(MegasasModel::new(ModelConfig::default()), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let r = sim.run_within(HANG, async {
        let mut ctrl = Controller::new(&regs, sim.alloc(256, 256), config())?;
        ctrl.make_ready(&sim).await?;
        let geo = ctrl.geometry();
        let mut q = IoQueue::new(
            &regs,
            sim.alloc(frame_pool_bytes(4), 256),
            sim.alloc(geo.reply_queue_bytes(), 64),
            &geo,
            4,
        )?;
        ctrl.init_firmware(&sim, q.reset()).await?;
        let mut buf = sim.alloc(LD_LIST_SIZE.max(8192), 4096);
        ctrl.ctrl_info(&sim, &mut buf).await?;
        ctrl.start(&sim)?;
        ctrl.pd_list(&sim, &mut buf).await?;
        ctrl.ld_list(&sim, &mut buf).await?;
        let data = sim.alloc(512, 512);
        q.submit(
            &sim,
            &Request {
                target: Target::Logical(0),
                lun: 0,
                command: Command::read10(0, 1, false, 512),
                data: &[Segment::new(data.bus_addr(), 512)],
            },
        )?;
        Ok(())
    });
    let r = r.unwrap_or_else(|| {
        panic!("megaraid-sas: bring-up with the device gone after {k} accesses hung")
    });
    (r, removal.accesses(), removal.lost_reads())
}

#[test]
fn surprise_removal_during_bring_up_is_gone() {
    let (r, clean, lost) = removed_after(u64::MAX);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(clean > 10, "bring-up made {clean} accesses");
    for k in 0..clean {
        let (r, _, lost) = removed_after(k);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "megaraid-sas: gone after {k} of {clean} accesses: {e:?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "megaraid-sas: gone after {k} of {clean} accesses, {lost} reads of all ones, and Ok"
            ),
        }
    }
}

/// The control futures are `Send` over a `Sync` register block, and their
/// sizes are what an embedder pinning them needs (the README records them).
#[test]
fn control_futures_are_send() {
    use hw::dma::HostDma;
    use hw::testing::{ZeroMmio, assert_send};
    use hw::{BusAddr, NopHal};
    use megaraid_sas::io::Geometry;
    use megaraid_sas::quirks::{Chip, ChipInfo};
    use megaraid_sas::wire::SgeFormat;
    type D = HostDma<Vec<u8>>;
    let hal = NopHal::new();
    let buf = |n: usize| HostDma::new(vec![0u8; n], BusAddr(0x10_0000));
    let mut ctrl: Controller<megaraid_sas::Mfi<ZeroMmio, D>> =
        Controller::new(ZeroMmio, buf(256), config()).unwrap();
    let geo = Geometry {
        fw_cmds: 16,
        max_sge: 80,
        sge: SgeFormat::Skinny,
        chip: ChipInfo::of(Chip::Gen2).unwrap(),
    };
    let mut q: IoQueue<ZeroMmio, D> = IoQueue::new(
        ZeroMmio,
        buf(frame_pool_bytes(4)),
        buf(geo.reply_queue_bytes()),
        &geo,
        4,
    )
    .unwrap();
    let mut b = buf(LD_LIST_SIZE.max(8192));
    let rq = q.reset();
    {
        let f = ctrl.make_ready(&hal);
        assert_send(&f);
        eprintln!("make_ready: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let f = ctrl.init_firmware(&hal, rq);
        assert_send(&f);
        eprintln!("init_firmware: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let f = ctrl.ctrl_info(&hal, &mut b);
        assert_send(&f);
        eprintln!("ctrl_info: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let f = ctrl.ld_list(&hal, &mut b);
        assert_send(&f);
        eprintln!("ld_list: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let f = ctrl.adapter_reset(&hal, &mut q);
        assert_send(&f);
        eprintln!("adapter_reset: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let f = ctrl.recover(&hal, &mut q, |_| {});
        assert_send(&f);
        eprintln!("recover: {} bytes", core::mem::size_of_val(&f));
    }
}

// ---------------------------------------------------------------------------
// Fusion
// ---------------------------------------------------------------------------

use megaraid_sas::FusionGeometry;
use megaraid_sas::fusion::{FusionQueue, FusionQueues, QueueShape};
use megaraid_sas::quirks::AdapterType;
use megaraid_sas::transport::{FUSION_CONTROL_BYTES, SMID_HEAD_BYTES};
use megaraid_sas_model::{FusionModel, Inject};

fn assert_clean(t: &[Stamped], what: &str) {
    let unfenced: Vec<_> = audit::fences(t, MEGASAS).collect();
    for u in &unfenced {
        show(t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "megaraid-sas {what}: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(t, MEGASAS).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(t, u, from, to);
    }
    assert_eq!(
        unsynced,
        [],
        "megaraid-sas {what}: DMA accesses without cache maintenance"
    );
}

#[test]
fn fusion_bring_up_io_and_reset_are_fenced_and_synced() {
    for a in [AdapterType::Invader, AdapterType::Aero] {
        let m = ModelConfig::fusion(FusionModel::new(a));
        let (sim, mut ctrl) = fusion_world(m, fusion_fast(a));
        let mut up = fusion_bring_up(&sim, &mut ctrl, 2, 8);
        let data = pattern(16 * 512, 3);
        let src = filled(&sim, &data);
        let segs: Vec<_> = (0..16)
            .map(|i| Segment::new(src.bus_addr().offset(i * 512), 512))
            .collect();
        let c = frun(
            &sim,
            &mut up.qs[1],
            Target::Logical(0),
            Command::write10(8, 16, false, 512),
            &segs,
        );
        assert!(c.outcome.is_good());
        let dst = sim.alloc(16 * 512, 4096);
        let c = frun(
            &sim,
            &mut up.qs[0],
            Target::Logical(0),
            Command::read10(8, 16, false, 512),
            &[Segment::new(dst.bus_addr(), 16 * 512)],
        );
        assert!(c.outcome.is_good());
        assert!(contents(&dst, 16 * 512) == data);
        let c = frun(
            &sim,
            &mut up.qs[0],
            Target::Logical(0),
            Command::read10(1 << 20, 1, false, 512),
            &[Segment::new(dst.bus_addr(), 512)],
        );
        let mut sense = [0u8; 96];
        up.qs[0].sense(c.tag, &mut sense);
        sim.run(ctrl.flush_cache(&sim)).unwrap();
        // An online controller reset with a command outstanding.
        sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
        up.qs[0]
            .submit(
                &sim,
                &Request {
                    target: Target::Logical(0),
                    lun: 0,
                    command: Command::write10(0, 1, false, 512),
                    data: &[Segment::new(src.bus_addr(), 512)],
                },
            )
            .unwrap();
        let mut qs = FusionQueues::new(&mut up.qs, true);
        sim.run(ctrl.recover(&sim, &mut qs, |_| {})).unwrap();
        sim.run(ctrl.shutdown(&sim, MR_DCMD_CTRL_SHUTDOWN)).unwrap();
        assert_clean(&sim.records(), &format!("{a:?}"));
    }
}

fn fusion_removed_after(k: u64) -> (Result<(), megaraid_sas::Error>, u64, u64) {
    let a = AdapterType::Ventura;
    let sim = Sim::new(
        MegasasModel::new(ModelConfig::fusion(FusionModel::new(a))),
        DMA_BASE,
    );
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let r = sim.run_within(HANG, async {
        let control = sim.alloc(FUSION_CONTROL_BYTES, 4096);
        let head = sim.alloc(SMID_HEAD_BYTES, 256);
        let mut ctrl = Controller::fusion(&regs, head, control, fusion_config(a))?;
        ctrl.make_ready(&sim).await?;
        let geo = ctrl.geometry().expect("READY");
        let frames = sim.alloc(FusionGeometry::frames_bytes(4), 256);
        let reply = sim.alloc(geo.reply_queue_bytes(), 16);
        let sgl = sim.alloc(FusionGeometry::sgl_bytes(4), 64);
        let shape = QueueShape {
            msix: 0,
            slots: 4,
            timeout_s: 90,
        };
        let mut qs = [FusionQueue::new(&regs, frames, sgl, reply, &geo, shape)?];
        let mut all = FusionQueues::new(&mut qs, true);
        ctrl.init_firmware(&sim, all.reset()).await?;
        all.set_atomic(ctrl.atomic_descriptors());
        let mut buf = sim.alloc(LD_LIST_SIZE.max(8192), 4096);
        ctrl.ctrl_info(&sim, &mut buf).await?;
        ctrl.start(&sim)?;
        ctrl.pd_list(&sim, &mut buf).await?;
        ctrl.ld_list(&sim, &mut buf).await?;
        let data = sim.alloc(512, 512);
        qs[0].submit(
            &sim,
            &Request {
                target: Target::Logical(0),
                lun: 0,
                command: Command::read10(0, 1, false, 512),
                data: &[Segment::new(data.bus_addr(), 512)],
            },
        )?;
        Ok(())
    });
    let r = r.unwrap_or_else(|| {
        panic!("megaraid-sas fusion: bring-up with the device gone after {k} accesses hung")
    });
    (r, removal.accesses(), removal.lost_reads())
}

#[test]
fn fusion_surprise_removal_during_bring_up_is_gone() {
    let (r, clean, lost) = fusion_removed_after(u64::MAX);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(clean > 10, "bring-up made {clean} accesses");
    for k in 0..clean {
        let (r, _, lost) = fusion_removed_after(k);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "megaraid-sas fusion: gone after {k} of {clean} accesses: {e:?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "megaraid-sas fusion: gone after {k} of {clean} accesses, {lost} reads of all ones, and Ok"
            ),
        }
    }
}

/// The Fusion control futures are `Send`; their sizes go in the README.
#[test]
fn fusion_control_futures_are_send() {
    use hw::dma::HostDma;
    use hw::testing::{ZeroMmio, assert_send};
    use hw::{BusAddr, NopHal};
    use megaraid_sas::regs::{FwStatus, ScratchPad1};
    type D = HostDma<Vec<u8>>;
    let hal = NopHal::new();
    let buf = |n: usize, at: u64| HostDma::new(vec![0u8; n], BusAddr(at));
    let mut ctrl: Controller<megaraid_sas::Fusion<ZeroMmio, D>> = Controller::fusion(
        ZeroMmio,
        buf(SMID_HEAD_BYTES, 0x10_0000),
        buf(FUSION_CONTROL_BYTES, 0x20_0000),
        fusion_config(AdapterType::Aero),
    )
    .unwrap();
    let geo = FusionGeometry::compute(
        megaraid_sas::quirks::FusionInfo::of(AdapterType::Aero).unwrap(),
        FwStatus(0xB000_0000 | 1 << 26 | 0x3f0),
        ScratchPad1(0),
        0,
        BusAddr(0x10_0000),
    );
    let shape = QueueShape {
        msix: 0,
        slots: 4,
        timeout_s: 90,
    };
    let mut qs = [FusionQueue::new(
        ZeroMmio,
        buf(FusionGeometry::frames_bytes(4), geo.frames_at(2).0),
        buf(FusionGeometry::sgl_bytes(4), 0x30_0000),
        buf(geo.reply_queue_bytes(), 0x40_0000),
        &geo,
        shape,
    )
    .unwrap()];
    let mut all = FusionQueues::new(&mut qs, true);
    let mut b = buf(LD_LIST_SIZE.max(8192), 0x50_0000);
    let init = all.reset();
    {
        let f = ctrl.make_ready(&hal);
        assert_send(&f);
        eprintln!("fusion make_ready: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let f = ctrl.init_firmware(&hal, init);
        assert_send(&f);
        eprintln!("fusion init_firmware: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let f = ctrl.ctrl_info(&hal, &mut b);
        assert_send(&f);
        eprintln!("fusion ctrl_info: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let f = ctrl.adapter_reset(&hal, &mut all);
        assert_send(&f);
        eprintln!("fusion adapter_reset: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let f = ctrl.recover(&hal, &mut all, |_| {});
        assert_send(&f);
        eprintln!("fusion recover: {} bytes", core::mem::size_of_val(&f));
    }
}
