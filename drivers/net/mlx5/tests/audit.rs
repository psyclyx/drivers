//! `probe` audits over bring-up, one queue pair's traffic, a page
//! request and teardown; a surprise removal at every register access of
//! bring-up; and the control futures' `Send`-ness and sizes.
//!
//! * Fences and syncs: `probe::audit::fences` and `probe::audit::sync`
//!   must find nothing against [`mlx5::regs::MLX5`].
//! * Removal: BAR0 wrapped in `probe::Faulty` with `Removal::after(k)`
//!   for every `k` up to the access count of a clean bring-up; every run
//!   ends `Gone`, or `Ok` having lost no reads, within a bounded virtual
//!   time and without a panic.

mod common;

use core::time::Duration;

use common::*;
use hw::Kind;
use mlx5::cmdq::{MIN_BLOCKS_PER_SLOT, mailbox_bytes};
use mlx5::ctrl::Controller;
use mlx5::eq::Eq;
use mlx5::regs::MLX5;
use mlx5::rx::RxQueue;
use mlx5::steering::TtcDests;
use mlx5::tx::{TxFlags, TxQueue};
use mlx5_model::{Mlx5Model, ModelConfig};
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, DmaBuffer, Sim};

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(MLX5).span(t, from.saturating_sub(6), to));
}

fn scenario() -> Vec<Stamped> {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl);
    eth.fill_rx(&sim);
    let data = frame(128, 5);
    let (_b, seg) = tx_buf(&sim, &data);
    eth.tx
        .transmit(&sim, &[seg], TxFlags { csum: true })
        .unwrap();
    sim.tick();
    eth.eq.drain(&sim, |_| {});
    eth.tx.note_event();
    while eth.tx.reap(&sim).is_some() {}
    eth.tx.rearm(&sim);
    assert!(sim.with_device(|m, cx| m.inject_frame(cx, &data)));
    eth.eq.drain(&sim, |_| {});
    eth.rx.note_event();
    let r = eth.rx.receive(&sim).unwrap().unwrap();
    let b = &eth.bufs[usize::from(r.slot)];
    b.sync_for_cpu(0, r.len as usize);
    let mut got = vec![0u8; r.len as usize];
    b.read_bytes(0, &mut got);
    assert_eq!(got, data);
    eth.fill_rx(&sim);
    eth.rx.rearm(&sim);
    // an LSO send: the inlined header is part of the WQE the fences cover
    let (_p, pseg) = tx_buf(&sim, &frame(3000, 6));
    eth.tx.post_lso(&data[..54], &[pseg], 1000).unwrap();
    eth.tx.ring(&sim);
    sim.tick();
    eth.eq.drain(&sim, |_| {});
    eth.tx.note_event();
    while eth.tx.reap(&sim).is_some() {}
    eth.tx.rearm(&sim);
    // a run-time page request and its return
    sim.with_device(|m, cx| m.request_pages(cx, 3));
    ctrl.service(&sim);
    sim.run(ctrl.settle_pages(&sim)).unwrap();
    sim.with_device(|m, cx| m.request_pages(cx, -3));
    ctrl.service(&sim);
    sim.run(ctrl.settle_pages(&sim)).unwrap();
    eth.close(&sim, &mut ctrl);
    sim.run(ctrl.teardown(&sim)).unwrap();
    sim.records()
}

#[test]
fn bring_up_traffic_and_teardown_are_fenced() {
    let t = scenario();
    let unfenced: Vec<_> = audit::fences(&t, MLX5).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "mlx5: register writes not ordered after DMA writes"
    );
}

#[test]
fn bring_up_traffic_and_teardown_are_synced() {
    let t = scenario();
    let unsynced: Vec<_> = audit::sync(&t, MLX5).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(unsynced, [], "mlx5: DMA accesses without cache maintenance");
}

/// Every bound a bring-up waits on is far below this.
const HANG: Duration = Duration::from_secs(600);

fn removed_after(k: u64) -> (Result<(), mlx5::Error>, u64, u64) {
    let sim = Sim::new(Mlx5Model::new(ModelConfig::default()), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let r = sim.run_within(HANG, async {
        let page = sim.alloc(4096, 4096);
        let mbox = sim.alloc(mailbox_bytes(MIN_BLOCKS_PER_SLOT), 1024);
        let mut ctrl = Controller::new(&regs, page, mbox, pool(&sim, POOL_PAGES), config())?;
        ctrl.enable(&sim).await?;
        ctrl.open(&sim).await?;
        ctrl.alloc_uar(&sim).await?;
        ctrl.attach_async_eq(Eq::new(
            sim.alloc(Eq::<M, D>::bytes(LOG_ASYNC_EQ), 4096),
            ctrl.mmio_handle(),
            LOG_ASYNC_EQ,
        )?);
        ctrl.start_async_events(&sim, 0).await?;
        let mut eq = Eq::new(sim.alloc(Eq::<M, D>::bytes(6), 4096), ctrl.mmio_handle(), 6)?;
        let eqn = ctrl.create_eq(&sim, &mut eq, 1).await?;
        let res = ctrl.create_eth_resources(&sim).await?;
        let mut tx = TxQueue::new(
            sim.alloc(TxQueue::<M, D>::sq_bytes(LOG_Q), 4096),
            sim.alloc(TxQueue::<M, D>::cq_bytes(LOG_Q), 4096),
            ctrl.mmio_handle(),
            LOG_Q,
        )?;
        ctrl.create_tx_queue(&sim, &mut tx, &res, eqn).await?;
        let mut rx = RxQueue::new(
            sim.alloc(RxQueue::<M, D>::rq_bytes(LOG_Q), 4096),
            sim.alloc(RxQueue::<M, D>::cq_bytes(LOG_Q), 4096),
            ctrl.mmio_handle(),
            LOG_Q,
        )?;
        ctrl.create_rx_queue(&sim, &mut rx, &res, eqn).await?;
        let tir = ctrl.create_tir(&sim, &rx, &res).await?;
        ctrl.create_rx_steering(&sim, mac(), &TtcDests::direct(tir))
            .await?;
        ctrl.start_port(&sim, MTU).await?;
        // A first send proves the pair; its doorbell is the last access.
        let (_b, seg) = tx_buf(&sim, &frame(60, 1));
        tx.transmit(&sim, &[seg], TxFlags::default())
            .expect("empty ring");
        Ok(())
    });
    let r =
        r.unwrap_or_else(|| panic!("mlx5: bring-up with the device gone after {k} accesses hung"));
    (r, removal.accesses(), removal.lost_reads())
}

#[test]
fn surprise_removal_during_bring_up_is_gone() {
    let (r, clean, lost) = removed_after(u64::MAX);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(clean > 30, "bring-up made {clean} accesses");
    for k in 0..clean {
        let (r, _, lost) = removed_after(k);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "mlx5: gone after {k} of {clean} accesses: {e:?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "mlx5: gone after {k} of {clean} accesses, {lost} reads of all ones, and Ok"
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
    use mlx5::ctrl::EthResources;
    use mlx5::health::Sensor;
    use mlx5_model::RegionPool;
    type HD = HostDma<Vec<u8>>;
    let hal = NopHal::new();
    let buf = |n: usize| HostDma::new(vec![0u8; n], BusAddr(0x10_0000));
    let mut ctrl: Controller<ZeroMmio, HD, RegionPool> = Controller::new(
        ZeroMmio,
        buf(4096),
        buf(mailbox_bytes(MIN_BLOCKS_PER_SLOT)),
        RegionPool::new(BusAddr(0x100_0000), 16),
        config(),
    )
    .unwrap();
    let mut eq: Eq<ZeroMmio, HD> = Eq::new(buf(4096), ZeroMmio, 6).unwrap();
    let mut tx: TxQueue<ZeroMmio, HD> = TxQueue::new(buf(8192), buf(8192), ZeroMmio, 4).unwrap();
    let mut rx: RxQueue<ZeroMmio, HD> = RxQueue::new(buf(8192), buf(8192), ZeroMmio, 4).unwrap();
    let res = EthResources {
        pd: 1,
        td: 2,
        mkey: 0x300,
        tisn: 4,
    };
    macro_rules! check {
        ($name:literal, $f:expr) => {{
            let f = $f;
            assert_send(&f);
            eprintln!("{}: {} bytes", $name, core::mem::size_of_val(&f));
        }};
    }
    check!("enable", ctrl.enable(&hal));
    check!("open", ctrl.open(&hal));
    check!("alloc_uar", ctrl.alloc_uar(&hal));
    check!("start_async_events", ctrl.start_async_events(&hal, 0));
    check!("create_eq", ctrl.create_eq(&hal, &mut eq, 1));
    check!("create_eth_resources", ctrl.create_eth_resources(&hal));
    check!(
        "create_tx_queue",
        ctrl.create_tx_queue(&hal, &mut tx, &res, 1)
    );
    check!(
        "create_rx_queue",
        ctrl.create_rx_queue(&hal, &mut rx, &res, 1)
    );
    check!("create_tir", ctrl.create_tir(&hal, &rx, &res));
    check!("create_rqt", ctrl.create_rqt(&hal, &[1, 2], 3));
    check!(
        "create_rss_tirs",
        ctrl.create_rss_tirs(&hal, &res, 5, &eth::rss::MS_KEY)
    );
    let dests = mlx5::steering::TtcDests::direct(6);
    let mac = eth::addr::MacAddr([2, 0, 0, 0, 0, 1]);
    check!(
        "create_rx_steering",
        ctrl.create_rx_steering(&hal, mac, &dests)
    );
    check!("start_port", ctrl.start_port(&hal, 1500));
    check!("exec", ctrl.exec(&hal, &mlx5::wire::commands::AllocPd));
    check!("settle_pages", ctrl.settle_pages(&hal));
    check!("teardown", ctrl.teardown(&hal));
    check!("recover", ctrl.recover(&hal, Sensor::FwSyndRfr));
}
