//! `probe` audits over the driver's own bring-up and I/O, a surprise
//! removal at every register access of bring-up, and the control
//! futures' `Send`-ness and sizes.
//!
//! * Fences and syncs: bring-up (handshake, IOC Init, events, config
//!   pages, port enable, device pages), chained writes and reads the way a
//!   block layer does them, a CHECK CONDITION's sense, hot-plug with event
//!   acks, and a host reset from the recovery ladder;
//!   `probe::audit::fences` and `probe::audit::sync` must find nothing
//!   against [`mpt3sas::regs::MPI2`].
//! * Removal: the register BAR wrapped in `probe::Faulty` with
//!   `Removal::after(k)` for every `k` up to the access count of a clean
//!   bring-up; every run ends `Gone` (or `Ok` having lost no reads)
//!   within bounded virtual time, without a panic.

mod common;

use core::time::Duration;

use common::*;
use hw::{DmaBuffer, Kind, Segment};
use mpt3sas::ctrl::{Controller, Stuck};
use mpt3sas::io::{MessageUnit, Request};
use mpt3sas::regs::MPI2;
use mpt3sas::wire::event::DeviceChange;
use mpt3sas_model::{DeviceConfig, Inject, ModelConfig, Mpt3sasModel};
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode};
use scsi::Command;
use sim::{DMA_BASE, Sim};

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(MPI2).span(t, from.saturating_sub(4), to));
}

fn assert_clean(t: &[Stamped]) {
    let unfenced: Vec<_> = audit::fences(t, MPI2).collect();
    for u in &unfenced {
        show(t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "mpt3sas: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(t, MPI2).collect();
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
        "mpt3sas: DMA accesses without cache maintenance"
    );
}

#[allow(clippy::large_types_passed_by_value)] // the shape `world_with` takes
fn scenario(m: ModelConfig, cfg: mpt3sas::Config) -> Vec<Stamped> {
    let (sim, mut ctrl) = world_with(m, cfg);
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let n = 9;
    let data = pattern(n * 512, 7);
    let src = filled(&sim, &data);
    let c = run(
        &sim,
        &mut up.mu,
        9,
        Command::write10(3, n as u16, false, 512),
        &split(&src, n, 512),
    );
    assert!(c.outcome.is_good());
    let dst = sim.alloc(n * 512, 4096);
    let c = run(
        &sim,
        &mut up.mu,
        9,
        Command::read10(3, n as u16, false, 512),
        &split(&dst, n, 512),
    );
    assert!(c.outcome.is_good());
    assert!(contents(&dst, n * 512) == data);
    let c = run(
        &sim,
        &mut up.mu,
        10,
        Command::read10(1 << 30, 1, false, 512),
        &[Segment::new(dst.bus_addr(), 512)],
    );
    let mut sense = [0u8; 96];
    up.mu.sense(c.smid, &mut sense);
    sim.with_device(|m, cx| m.add_device(cx, DeviceConfig::ssp(12, 5)));
    let _ = reap(&sim, &mut up.mu);
    sim.records()
}

#[test]
fn bring_up_io_and_events_are_fenced_and_synced() {
    assert_clean(&scenario(ModelConfig::default(), config()));
}

#[test]
fn sas2_is_fenced_and_synced() {
    let m = ModelConfig {
        version: mpt3sas::MpiVersion::Mpi2,
        facts: ModelConfig::facts_for(mpt3sas::MpiVersion::Mpi2),
        ..ModelConfig::default()
    };
    let cfg = mpt3sas::Config::for_pci(hw::PciKey::new(SAS2008)).unwrap();
    assert_clean(&scenario(m, cfg));
}

#[test]
fn recovery_to_a_host_reset_is_fenced_and_synced() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    sim.with_device(|m, cx| {
        m.inject(cx, Inject::Hang);
        m.inject(cx, Inject::TaskMgmtFails);
    });
    let smid = up
        .mu
        .submit(
            &sim,
            &Request {
                dev_handle: 9,
                lun: 0,
                command: Command::test_unit_ready(),
                data: &[],
                queue: 0,
            },
        )
        .unwrap();
    let step = sim
        .run(ctrl.recover(
            &sim,
            &mut up.mu,
            Stuck {
                smid,
                dev_handle: 9,
                lun: 0,
            },
            |_| {},
        ))
        .unwrap();
    assert_eq!(step, mpt3sas::Escalation::HostReset);
    assert_clean(&sim.records());
}

/// Every bound a bring-up waits on (300 s at most) is below this; a run
/// that outlives it is a hang.
const HANG: Duration = Duration::from_secs(2000);

fn removed_after(k: u64) -> (Result<(), mpt3sas::Error>, u64, u64) {
    let sim = Sim::new(Mpt3sasModel::new(ModelConfig::default()), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let r = sim.run_within(HANG, async {
        let mut ctrl = Controller::new(&regs, config())?;
        ctrl.make_ready(&sim).await?;
        ctrl.ioc_facts(&sim).await?;
        let geo = ctrl.geometry(CHOICE)?;
        let mut mu = MessageUnit::new(
            &regs,
            sim.alloc(geo.requests_bytes(), 64),
            sim.alloc(geo.replies_bytes(), 64),
            &geo,
        )?;
        ctrl.init(&sim, &mut mu, EPOCH_MS).await?;
        let mut events = Vec::new();
        ctrl.event_notification(&sim, &mut mu, |c| events.push(c))
            .await?;
        let mut page = sim.alloc(4096, 4096);
        ctrl.ioc_page8(&sim, &mut mu, &mut page, |c| events.push(c))
            .await?;
        ctrl.port_enable(&sim, &mut mu, |c| events.push(c)).await?;
        let mut handles = Vec::new();
        for c in &events {
            if let mpt3sas::Completion::Event(e) = c
                && let Some(t) = e.topology()
            {
                for ch in t.changes() {
                    if let DeviceChange::Added { handle, .. } = ch {
                        handles.push(handle);
                    }
                }
            }
        }
        for h in handles {
            ctrl.sas_device_page0(&sim, &mut mu, h, &mut page, |_| {})
                .await?;
        }
        let data = sim.alloc(512, 512);
        mu.submit(
            &sim,
            &Request {
                dev_handle: 9,
                lun: 0,
                command: Command::read10(0, 1, false, 512),
                data: &[Segment::new(data.bus_addr(), 512)],
                queue: 0,
            },
        )?;
        Ok(())
    });
    let r = r.unwrap_or_else(|| {
        panic!("mpt3sas: bring-up with the device gone after {k} accesses hung")
    });
    (r, removal.accesses(), removal.lost_reads())
}

#[test]
fn surprise_removal_during_bring_up_is_gone() {
    let (r, clean, lost) = removed_after(u64::MAX);
    r.expect("clean bring-up");
    eprintln!("bring-up: {clean} register accesses");
    assert_eq!(lost, 0);
    assert!(clean > 50, "bring-up made {clean} accesses");
    for k in 0..clean {
        let (r, _, lost) = removed_after(k);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "mpt3sas: gone after {k} of {clean} accesses: {e:?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "mpt3sas: gone after {k} of {clean} accesses, {lost} reads of all ones, and Ok"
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
    use mpt3sas::wire::ioc::IocFacts;
    type D = HostDma<Vec<u8>>;
    let hal = NopHal::new();
    let buf = |n: usize| HostDma::new(vec![0u8; n], BusAddr(0x10_0000));
    let mut ctrl: Controller<ZeroMmio> = Controller::new(ZeroMmio, config()).unwrap();
    let facts = mpt3sas_model::ModelConfig::facts_for(mpt3sas::MpiVersion::Mpi25);
    let _: IocFacts = facts;
    let geo = mpt3sas::Geometry::new(&facts, &config().board, CHOICE).unwrap();
    let mut mu: MessageUnit<ZeroMmio, D> = MessageUnit::new(
        ZeroMmio,
        buf(geo.requests_bytes()),
        buf(geo.replies_bytes()),
        &geo,
    )
    .unwrap();
    let mut page = buf(4096);
    let stuck = Stuck {
        smid: 1,
        dev_handle: 9,
        lun: 0,
    };
    macro_rules! size {
        ($name:literal, $f:expr) => {{
            let f = $f;
            assert_send(&f);
            eprintln!("{}: {} bytes", $name, core::mem::size_of_val(&f));
        }};
    }
    size!("make_ready", ctrl.make_ready(&hal));
    size!("ioc_facts", ctrl.ioc_facts(&hal));
    size!("init", ctrl.init(&hal, &mut mu, 0));
    size!(
        "event_notification",
        ctrl.event_notification(&hal, &mut mu, |_| {})
    );
    size!(
        "sas_device_page0",
        ctrl.sas_device_page0(&hal, &mut mu, 9, &mut page, |_| {})
    );
    size!("port_enable", ctrl.port_enable(&hal, &mut mu, |_| {}));
    size!("recover", ctrl.recover(&hal, &mut mu, stuck, |_| {}));
    size!("hard_reset", ctrl.hard_reset(&hal, &mut mu, |_| {}));
}
