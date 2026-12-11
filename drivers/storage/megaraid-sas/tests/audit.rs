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
    let mut ctrl: Controller<ZeroMmio, D> = Controller::new(ZeroMmio, buf(256), config()).unwrap();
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
