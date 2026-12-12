//! `probe` audits over bring-up, a queue pair's traffic (with jumbo
//! frames and NQ notifications) and teardown, on every generation; a
//! surprise removal at every register access of bring-up; and the
//! control futures' `Send`-ness and sizes.
//!
//! * Fences and syncs: `probe::audit::fences` and `probe::audit::sync`
//!   must find nothing against BAR0's map plus BAR1's at its model offset.
//! * Removal: both BARs behind one `probe::Faulty` with
//!   `Removal::after(k)` for every `k` up to the access count of a clean
//!   bring-up; every run ends `Gone`, or `Ok` having lost no reads, within
//!   a bounded virtual time and without a panic.

mod common;

use core::time::Duration;

use bnxt::ctrl::{Controller, Resources, RingCfg};
use bnxt::hwrm::DMA_BYTES;
use bnxt::regs::{BNXT, BNXT_DB};
use bnxt::wire::cmd::rx_mask;
use bnxt::{Notice, Nq, RxQueue, TxFlags, TxQueue};
use bnxt_model::{BAR1, BnxtModel, ModelConfig};
use common::*;
use hw::regmap::RegInfo;
use hw::{DmaBuffer, Kind, Mmio, Window};
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, Sim};

/// BAR0's map and BAR1's at the model's offset.
fn map() -> &'static [RegInfo] {
    let mut v: Vec<RegInfo> = BNXT.to_vec();
    v.extend(BNXT_DB.iter().map(|r| RegInfo {
        offset: r.offset + BAR1,
        ..*r
    }));
    Vec::leak(v)
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!(
        "{}",
        decode::with(map()).span(t, from.saturating_sub(6), to)
    );
}

fn scenario(chip_num: u16) -> Vec<Stamped> {
    let (sim, mut ctrl) = world(ModelConfig {
        loopback: true,
        ..chip(chip_num)
    });
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl, true);
    let mac = ctrl.detected().mac().octets();
    for (i, len) in [64usize, 1500, 6000].into_iter().enumerate() {
        let data = frame(mac, len, i as u8);
        let (_b, seg) = tx_buf(&sim, &data);
        eth.tx.transmit(&sim, &[seg], TxFlags::default()).unwrap();
        sim.tick();
        if let Some(nq) = eth.nq.as_mut() {
            while let Some(n) = nq.poll(&sim) {
                assert!(matches!(n, Notice::Cq { .. }));
            }
            nq.arm(&sim);
        }
        eth.tx.reap(&sim).unwrap().unwrap();
        eth.tx.rearm(&sim);
        let r = eth.rx.receive(&sim).unwrap().unwrap();
        let mut got = read_back(&eth.bufs[usize::from(r.slot)], usize::from(r.len));
        while let Some(a) = eth.rx.take_agg(&sim) {
            let a = a.unwrap();
            got.extend(read_back(
                &eth.agg_bufs[usize::from(a.slot)],
                usize::from(a.len),
            ));
        }
        assert_eq!(got, data);
        eth.refill(&sim);
        eth.rx.rearm(&sim);
    }
    sim.run(ctrl.update_link(&sim)).unwrap();
    eth.close(&sim, &mut ctrl);
    sim.run(ctrl.close(&sim)).unwrap();
    sim.records()
}

#[test]
fn bring_up_traffic_and_teardown_are_fenced() {
    for chip_num in [P3, P4, P5, P7] {
        let t = scenario(chip_num);
        let unfenced: Vec<_> = audit::fences(&t, map()).collect();
        for u in &unfenced {
            show(&t, u, u.dma, u.write);
        }
        assert_eq!(
            unfenced,
            [],
            "bnxt {chip_num:#x}: register writes not ordered after DMA writes"
        );
    }
}

#[test]
fn bring_up_traffic_and_teardown_are_synced() {
    for chip_num in [P3, P4, P5, P7] {
        let t = scenario(chip_num);
        let unsynced: Vec<_> = audit::sync(&t, map()).collect();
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
            "bnxt {chip_num:#x}: DMA accesses without cache maintenance"
        );
    }
}

/// Every bound a bring-up waits on is far below this.
const HANG: Duration = Duration::from_secs(600);

fn removed_after(k: u64) -> (Result<(), bnxt::Error>, u64, u64) {
    let sim = Sim::new(BnxtModel::new(ModelConfig::default()), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let r = sim.run_within(HANG, async {
        let b1 = || Window::new(&regs, BAR1);
        let mut ctrl = Controller::new(&regs, sim.alloc(DMA_BYTES, 4096), config())?;
        ctrl.set_context_memory(sim.alloc(CTX_BYTES, 4096))?;
        ctrl.enable(&sim).await?;
        ctrl.reserve(
            &sim,
            Resources {
                tx: 1,
                rx: 1,
                cp: 2,
                nq: 2,
                stat: 1,
                vnic: 1,
                rss_ctx: 1,
                grp: 0,
            },
        )
        .await?;
        let mut ev = Nq::new(sim.alloc(Nq::<B1, D>::bytes(6), 4096), b1(), 6)?;
        ctrl.alloc_nq(&sim, &mut ev, 0).await?;
        ctrl.set_async_event_ring(&sim, &ev).await?;
        let mut nq = Nq::new(sim.alloc(Nq::<B1, D>::bytes(6), 4096), b1(), 6)?;
        let nqid = ctrl.alloc_nq(&sim, &mut nq, 1).await?;
        let stats = sim.alloc(512, 64);
        let stat = ctrl.alloc_stat_ctx(&sim, stats.bus_addr(), 512).await?;
        let rc = |logical_id, handle| RingCfg {
            logical_id,
            agg_logical_id: 3,
            nq: Some(nqid),
            handle,
            stat_ctx: stat,
        };
        let mut tx = TxQueue::new(
            sim.alloc(TxQueue::<B1, D>::ring_bytes(LOG_Q), 4096),
            sim.alloc(TxQueue::<B1, D>::cq_bytes(LOG_Q), 4096),
            b1(),
            LOG_Q,
            LOG_Q,
        )?;
        ctrl.alloc_tx(&sim, &mut tx, rc(1, TX_HANDLE)).await?;
        let mut rx = RxQueue::new(
            sim.alloc(RxQueue::<B1, D>::ring_bytes(LOG_Q), 4096),
            sim.alloc(RxQueue::<B1, D>::cq_bytes(LOG_CQ), 4096),
            b1(),
            LOG_Q,
            LOG_CQ,
            BUF as u16,
        )?;
        let bufs: Vec<D> = (0..4).map(|_| sim.alloc(BUF, 64)).collect();
        for b in &bufs {
            rx.post(hw::Segment::new(b.bus_addr(), BUF as u32))
                .expect("free slot");
        }
        ctrl.alloc_rx(&sim, &mut rx, rc(2, RX_HANDLE)).await?;
        let vnic = ctrl.alloc_vnic(&sim, &rx).await?;
        let mac = ctrl.detected().mac();
        ctrl.add_l2_filter(&sim, vnic, mac).await?;
        ctrl.set_rx_mask(&sim, vnic, rx_mask::BCAST).await?;
        tx.rearm(&sim);
        rx.rearm(&sim);
        nq.arm(&sim);
        ev.arm(&sim);
        ctrl.update_link(&sim).await?;
        // A first send proves the pair; its doorbell is the last access.
        let (_b, seg) = tx_buf(&sim, &frame(mac.octets(), 60, 1));
        tx.transmit(&sim, &[seg], TxFlags::default())
            .expect("empty ring");
        Ok(())
    });
    let r =
        r.unwrap_or_else(|| panic!("bnxt: bring-up with the device gone after {k} accesses hung"));
    (r, removal.accesses(), removal.lost_reads())
}

#[test]
fn surprise_removal_during_bring_up_is_gone() {
    let (r, clean, lost) = removed_after(u64::MAX);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(clean > 100, "bring-up made {clean} accesses");
    eprintln!("bnxt: removal at each of {clean} register accesses");
    for k in 0..clean {
        let (r, _, lost) = removed_after(k);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "bnxt: gone after {k} of {clean} accesses: {e:?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "bnxt: gone after {k} of {clean} accesses, {lost} reads of all ones, and Ok"
            ),
        }
    }
}

/// The control futures are `Send` over `Sync` register blocks, and their
/// sizes are what an embedder pinning them needs (the README records them).
#[test]
fn control_futures_are_send() {
    use bnxt::ctrl::Vnic;
    use bnxt::wire::cmd::FuncQcfg;
    use hw::dma::HostDma;
    use hw::testing::{ZeroMmio, assert_send};
    use hw::{BusAddr, NopHal};
    type HD = HostDma<Vec<u8>>;
    let hal = NopHal::new();
    let buf = |n: usize| HostDma::new(vec![0u8; n], BusAddr(0x10_0000));
    let mut ctrl: Controller<ZeroMmio, HD> =
        Controller::new(ZeroMmio, buf(DMA_BYTES), config()).unwrap();
    let mut nq: Nq<ZeroMmio, HD> = Nq::new(buf(4096), ZeroMmio, 6).unwrap();
    let mut tx: TxQueue<ZeroMmio, HD> = TxQueue::new(buf(4096), buf(4096), ZeroMmio, 4, 4).unwrap();
    let mut rx: RxQueue<ZeroMmio, HD> =
        RxQueue::new(buf(4096), buf(4096), ZeroMmio, 4, 6, 2048).unwrap();
    let rc = RingCfg {
        logical_id: 1,
        agg_logical_id: 2,
        nq: Some(1),
        handle: 0,
        stat_ctx: 0,
    };
    let vnic = Vnic { id: 1 };
    macro_rules! check {
        ($name:literal, $f:expr) => {{
            let f = $f;
            assert_send(&f);
            eprintln!("{}: {} bytes", $name, core::mem::size_of_val(&f));
        }};
    }
    check!("exec", ctrl.exec(&hal, &FuncQcfg));
    check!("enable", ctrl.enable(&hal));
    check!("reserve", ctrl.reserve(&hal, Resources::default()));
    check!("alloc_nq", ctrl.alloc_nq(&hal, &mut nq, 0));
    check!("alloc_tx", ctrl.alloc_tx(&hal, &mut tx, rc));
    check!("alloc_rx", ctrl.alloc_rx(&hal, &mut rx, rc));
    check!("alloc_vnic", ctrl.alloc_vnic(&hal, &rx));
    check!(
        "add_l2_filter",
        ctrl.add_l2_filter(&hal, vnic, eth::MacAddr::BROADCAST)
    );
    check!("update_link", ctrl.update_link(&hal));
    check!("free_rx", ctrl.free_rx(&hal, &mut rx));
    check!("close", ctrl.close(&hal));
    check!(
        "recover",
        ctrl.recover(&hal, true, Duration::ZERO, Duration::ZERO)
    );
    let _ = ZeroMmio.read32(0);
}
