//! `probe` audits over the driver's own bring-up and I/O, a surprise
//! removal at every register access of bring-up, and the control
//! futures' `Send`-ness and sizes.
//!
//! * Fences and syncs: bring-up, discovery, I/O on both paths (a write
//!   and a read back the way a block layer does it, a chained list, a
//!   CHECK CONDITION's sense), events, a LUN reset and the shutdown;
//!   `probe::audit::fences` and `probe::audit::sync` must find nothing
//!   against [`smartpqi::regs::PQI`].
//! * Removal: BAR 0 wrapped in `probe::Faulty` with `Removal::after(k)`
//!   for every `k` up to the access count of a clean bring-up; every run
//!   ends `Gone` (or `Ok` having lost no reads) within bounded virtual
//!   time, without a panic.

mod common;

use core::time::Duration;

use common::*;
use hw::{DmaBuffer, Kind, Segment};
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode};
use scsi::Command;
use sim::{DMA_BASE, Sim};
use smartpqi::ctrl::{CONTROLLER_MEMORY, Controller, FlushEvent};
use smartpqi::io::{CONTROL_IDS, IoQueue, Nexus, Request};
use smartpqi::regs::PQI;
use smartpqi::wire::iu::PQI_EVENT_TYPE_HOTPLUG;
use smartpqi_model::{Inject, ModelConfig, PqiModel};

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(PQI).span(t, from.saturating_sub(4), to));
}

fn scenario(m: ModelConfig) -> Vec<Stamped> {
    let (sim, mut ctrl) = world_with(m, fast());
    let mut up = bring_up(&sim, &mut ctrl);
    let devs = discover(&sim, &mut ctrl, &mut up);
    sim.run(ctrl.identify_controller(&sim, &up.errs, &mut up.buf))
        .unwrap();
    sim.run(ctrl.set_diag_rescan(&sim, &up.errs, &mut up.buf))
        .unwrap();
    for d in [devs[0], devs[1]] {
        let data = pattern(4096, 5);
        let src = filled(&sim, &data);
        let c = io(
            &sim,
            &mut up,
            &d,
            Command::write10(3, 8, false, 512),
            &[Segment::new(src.bus_addr(), 4096)],
        );
        assert!(c.outcome.is_good());
        let dst = sim.alloc(4096, 4096);
        let segs: Vec<_> = (0..8)
            .map(|i| Segment::new(dst.bus_addr().offset(i * 512), 512))
            .collect();
        let c = io(&sim, &mut up, &d, Command::read10(3, 8, false, 512), &segs);
        assert!(c.outcome.is_good());
        assert!(contents(&dst, 4096) == data);
        // A list long enough to chain.
        let segs: Vec<_> = (0..80)
            .map(|i| Segment::new(dst.bus_addr().offset(i % 8 * 512), 512))
            .collect();
        let c = io(&sim, &mut up, &d, Command::read10(0, 80, false, 512), &segs);
        assert!(c.outcome.is_good());
        let _ = contents(&dst, 4096);
        // A CHECK CONDITION's sense, read as the mid-layer would.
        let c = io(
            &sim,
            &mut up,
            &d,
            Command::read10(1 << 30, 1, false, 512),
            &[Segment::new(dst.bus_addr(), 512)],
        );
        let mut sense = [0u8; 96];
        up.errs
            .sense(c.error.unwrap(), c.outcome.sense_len, &mut sense);
    }
    sim.with_device(|m, cx| {
        m.inject(
            cx,
            Inject::Event {
                event_type: PQI_EVENT_TYPE_HOTPLUG,
                event_id: 1,
            },
        );
    });
    ctrl.poll_events(&sim).unwrap();
    sim.run(ctrl.acknowledge_events(&sim)).unwrap();
    sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
    up.q.submit(
        &sim,
        &Request::to(&devs[0], 0, 0, Command::test_unit_ready(), &[]),
    )
    .unwrap();
    let n = Nexus {
        addr: devs[0].addr,
        lun: 0,
        physical: false,
    };
    sim.run(ctrl.reset_lun(&sim, &up.errs, &mut up.q, n, |_| {}))
        .unwrap();
    sim.run(ctrl.shutdown(&sim, &up.errs, &mut up.buf, FlushEvent::Shutdown))
        .unwrap();
    sim.records()
}

fn audit_clean(m: ModelConfig) {
    let t = scenario(m);
    let unfenced: Vec<_> = audit::fences(&t, PQI).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "smartpqi: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(&t, PQI).collect();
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
        "smartpqi: DMA accesses without cache maintenance"
    );
}

#[test]
fn bring_up_io_recovery_and_shutdown_are_fenced_and_synced() {
    audit_clean(ModelConfig::default());
}

#[test]
fn raid_path_only_is_fenced_and_synced() {
    audit_clean(ModelConfig {
        aio: false,
        ..ModelConfig::default()
    });
}

#[test]
fn revert_from_pqi_mode_is_fenced() {
    let (sim, mut ctrl) = world_with(
        ModelConfig {
            left_in_pqi: true,
            ..ModelConfig::default()
        },
        fast(),
    );
    let _ = bring_up(&sim, &mut ctrl);
    let t = sim.records();
    assert_eq!(audit::fences(&t, PQI).count(), 0);
    assert_eq!(audit::sync(&t, PQI).count(), 0);
}

/// Every bound a bring-up waits on under [`fast`] is far below this; a run
/// that outlives it is a hang.
const HANG: Duration = Duration::from_secs(60);

fn removed_after(k: u64) -> (Result<(), smartpqi::Error>, u64, u64) {
    let sim = Sim::new(PqiModel::new(ModelConfig::default()), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let r = sim.run_within(HANG, async {
        let mut ctrl = Controller::new(&regs, sim.alloc(CONTROLLER_MEMORY, 4096), fast())?;
        ctrl.handoff(&sim).await?;
        let errs = errors(&sim);
        ctrl.enter_pqi_mode(&sim, &errs).await?;
        let mut buf = sim.alloc(8192, 4096);
        ctrl.report_device_capability(&sim, &mut buf).await?;
        ctrl.create_control_queues(&sim).await?;
        ctrl.process_config_table(&sim).await?;
        let geo = ctrl.geometry();
        let mem = sim.alloc(geo.layout(SLOTS, CHAIN).bytes(), 4096);
        let mut q = IoQueue::new(&regs, mem, &geo, SLOTS, CHAIN, 0, CONTROL_IDS)?;
        ctrl.create_queue_group(&sim, &mut q).await?;
        ctrl.start(&sim, 0).await?;
        ctrl.enable_events(&sim, &errs, &mut buf).await?;
        ctrl.report_luns(&sim, &errs, &mut buf, false).await?;
        let data = sim.alloc(512, 512);
        let dev = smartpqi::wire::bmic::Device::from_entry(smartpqi::wire::bmic::LunEntry {
            addr: smartpqi_model::volume_addr(0),
            kind: smartpqi::wire::bmic::DeviceKind::Logical { volume_id: [0; 16] },
        })
        .unwrap();
        q.submit(
            &sim,
            &Request::to(
                &dev,
                0,
                0,
                Command::read10(0, 1, false, 512),
                &[Segment::new(data.bus_addr(), 512)],
            ),
        )?;
        ctrl.heartbeat(&sim, q.progress())?;
        Ok(())
    });
    let r = r.unwrap_or_else(|| {
        panic!("smartpqi: bring-up with the device gone after {k} accesses hung")
    });
    (r, removal.accesses(), removal.lost_reads())
}

#[test]
fn surprise_removal_during_bring_up_is_gone() {
    let (r, clean, lost) = removed_after(u64::MAX);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(clean > 50, "bring-up made {clean} accesses");
    for k in 0..clean {
        let (r, _, lost) = removed_after(k);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "smartpqi: gone after {k} of {clean} accesses: {e:?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "smartpqi: gone after {k} of {clean} accesses, {lost} reads of all ones, and Ok"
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
    use smartpqi::io::{ErrorBuffer, Geometry};
    use smartpqi::wire::ERROR_ELEMENT_BYTES;
    type D = HostDma<Vec<u8>>;
    let hal = NopHal::new();
    let buf = |n: usize| HostDma::new(vec![0u8; n], BusAddr(0x10_0000));
    let mut ctrl: Controller<ZeroMmio, D> =
        Controller::new(ZeroMmio, buf(CONTROLLER_MEMORY), config()).unwrap();
    let errs = ErrorBuffer::new(buf(64 * ERROR_ELEMENT_BYTES), 64).unwrap();
    let geo = Geometry {
        iq_elements: 10,
        oq_elements: 19,
        max_sg_per_iu: 68,
        multi_lun: false,
    };
    let mut q: IoQueue<ZeroMmio, D> = IoQueue::new(
        ZeroMmio,
        buf(geo.layout(8, 16).bytes()),
        &geo,
        8,
        16,
        0,
        CONTROL_IDS,
    )
    .unwrap();
    let mut b = buf(8192);
    let n = Nexus {
        addr: smartpqi::wire::bmic::LunAddr::CONTROLLER,
        lun: 0,
        physical: false,
    };
    macro_rules! size {
        ($name:literal, $f:expr) => {{
            let f = $f;
            assert_send(&f);
            eprintln!("{}: {} bytes", $name, core::mem::size_of_val(&f));
        }};
    }
    size!("handoff", ctrl.handoff(&hal));
    size!("enter_pqi_mode", ctrl.enter_pqi_mode(&hal, &errs));
    size!(
        "report_device_capability",
        ctrl.report_device_capability(&hal, &mut b)
    );
    size!("create_control_queues", ctrl.create_control_queues(&hal));
    size!("create_queue_group", ctrl.create_queue_group(&hal, &mut q));
    size!("process_config_table", ctrl.process_config_table(&hal));
    size!("start", ctrl.start(&hal, 0));
    size!("enable_events", ctrl.enable_events(&hal, &errs, &mut b));
    size!("report_luns", ctrl.report_luns(&hal, &errs, &mut b, true));
    size!("acknowledge_events", ctrl.acknowledge_events(&hal));
    size!("reset_lun", ctrl.reset_lun(&hal, &errs, &mut q, n, |_| {}));
    size!(
        "shutdown",
        ctrl.shutdown(&hal, &errs, &mut b, FlushEvent::Shutdown)
    );
    size!("revert_to_sis", ctrl.revert_to_sis(&hal));
}
