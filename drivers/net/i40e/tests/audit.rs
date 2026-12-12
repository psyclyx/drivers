//! `probe`'s auditors over the i40e bring-up and data path, and the
//! surprise-removal sweep.
//!
//! * Fences: every register write that follows a CPU write to DMA memory
//!   (an Admin Queue descriptor or indirect buffer → `PF_ATQT`, a
//!   re-posted ARQ descriptor → `PF_ARQT`, zeroed HMC backing pages → the
//!   segment descriptor, a queue context → `QTX_CTL`/`QRX_TAIL`, LAN
//!   descriptors → the tails) is ordered by a `Fence::DmaWrite`.
//! * Syncs: every byte handed to the device is synced for it; every
//!   byte firmware or the device wrote is synced for the CPU before it is
//!   read.
//! * Removal: BAR0 wrapped in `probe::Faulty` with `Removal::after(k)`
//!   for every `k` up to the access count of a clean bring-up (reset,
//!   Admin Queue, capabilities, address, HMC, switch, rings, up, the
//!   service task to link), under `Sim::run_within`: it ends in
//!   `Kind::Gone`, or `Ok` having lost no read, never a panic or a hang.

mod common;

use core::time::Duration;

use common::*;
use hw::error::Kind;
use i40e::ctrl::{Controller, LinkChange};
use i40e::regs::I40E;
use i40e::rx::{Rx, RxQueue};
use i40e::tx::{TxQueue, ring_bytes};
use i40e_model::{I40eModel, ModelConfig};
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode, metrics::Counters};
use sim::{DMA_BASE, DmaBuffer, Sim};

/// Bring-up to a live link, a frame each way, a service run, down,
/// shutdown.
fn scenario(cfg: ModelConfig) -> Vec<Stamped> {
    let (sim, mut ctrl, mut tx, mut rx, bufs) = live(cfg);
    let f = test_frame(300);
    let (_buf, h) = transmit(&sim, &mut tx, &f);
    assert_eq!(
        sim.with_device(|m, _| m.take_transmitted())
            .map(|t| t.bytes),
        Some(f)
    );
    assert!(tx.reclaim(&sim, &h));
    let g = test_frame(200);
    let posted = posted_addrs(&bufs);
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &g) else {
        panic!("no frame");
    };
    assert_eq!(frame_bytes(&bufs, &posted, &fr), g);
    assert!(rx.post(posted[fr.slot.0 as usize]));
    rx.ring_doorbell(&sim);
    sim.run(ctrl.validate_nvm_checksum(&sim)).expect("checksum");
    // A filter change and a promiscuous-mode change through the staged
    // send buffer and direct commands.
    let mut f = [i40e::Filter::new(
        i40e::MacAddr([0x02, 0, 0, 0, 0, 7]),
        Some(5),
    )];
    sim.run(ctrl.sync_filters(
        &sim,
        &mut f,
        i40e::RxMode {
            promisc: true,
            allmulti: true,
        },
    ))
    .expect("filters");
    f[0].remove();
    sim.run(ctrl.sync_filters(&sim, &mut f, i40e::RxMode::default()))
        .expect("filters");
    sim.run(ctrl.service(&sim)).expect("service");
    sim.run(ctrl.down(&sim));
    sim.run(ctrl.shutdown(&sim));
    sim.records()
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(I40E).span(t, from.saturating_sub(2), to));
}

fn fenced(cfg: ModelConfig) {
    let t = scenario(cfg);
    let c: Counters = Counters::of(&t);
    assert!(c.fences > 0 && c.dma_writes > 0 && c.syncs_for_device > 0 && c.syncs_for_cpu > 0);
    let unfenced: Vec<_> = audit::fences(&t, I40E).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "i40e: register writes not ordered after DMA writes"
    );
}

fn synced(cfg: ModelConfig) {
    let t = scenario(cfg);
    let unsynced: Vec<_> = audit::sync(&t, I40E).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(unsynced, [], "i40e: DMA accesses without cache maintenance");
}

#[test]
fn xl710_is_fenced_and_synced() {
    fenced(ModelConfig::default());
    synced(ModelConfig::default());
}

#[test]
fn x722_is_fenced_and_synced() {
    fenced(ModelConfig::x722());
    synced(ModelConfig::x722());
}

/// Every bound a bring-up waits on is far below this.
const HANG: Duration = Duration::from_secs(600);

type G<'a> = Controller<&'a Faulty<sim::SimMmio<I40eModel>, &'a Removal>, sim::SimDma<I40eModel>>;

/// The bring-up with the device gone after `k` register accesses.
/// Returns the outcome, the accesses made and the reads lost.
fn removed_after(cfg: &ModelConfig, k: u64) -> (Result<(), i40e::Error>, u64, u64) {
    let sim = Sim::new(I40eModel::new(cfg.clone()), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let config = config(cfg);
    let mem = aq_memory(&sim, &config);
    let r = sim.run_within(HANG, async {
        let mut ctrl: G<'_> = Controller::new(&regs, mem, config)?;
        ctrl.reset(&sim).await?;
        ctrl.init_adminq(&sim).await?;
        ctrl.discover(&sim).await?;
        let mac = ctrl.read_mac_addr(&sim).await?;
        assert_eq!(
            mac, MAC,
            "a successful read is the real address (gone after {k})"
        );
        let l = ctrl.hmc_layout()?;
        ctrl.init_hmc(&sim, sim.alloc(l.fpm_size as usize, 4096))?;
        ctrl.setup_switch(&sim).await?;
        let mut f = i40e::default_filters(i40e::MacAddr(mac));
        ctrl.sync_filters(&sim, &mut f, i40e::RxMode::default())
            .await?;
        let tx =
            TxQueue::new(sim.alloc(ring_bytes(RING), 4096), &regs, 0, RING, 4096).expect("tx ring");
        let mut rx = RxQueue::new(
            sim.alloc(RING as usize * 16, 4096),
            &regs,
            0,
            RING,
            4096,
            ctrl.config().rx_options(),
        )
        .expect("rx ring");
        ctrl.configure_tx_ring(&sim, &tx)?;
        ctrl.configure_rx_ring(&sim, &rx)?;
        let bufs: Vec<_> = (0..8).map(|_| sim.alloc(BUF, 128)).collect();
        rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
        rx.ring_doorbell(&sim);
        ctrl.up(&sim).await?;
        if ctrl.link().up() {
            return Ok(());
        }
        let irq = ctrl.irq_handle();
        for _ in 0..100 {
            sim.sleep(hw::time::ms(5)).await;
            ctrl.on_irq(irq.take_irq());
            let (rep, _) = ctrl.service(&sim).await?;
            irq.rearm();
            match rep.link {
                Some(LinkChange::Up(_)) => return Ok(()),
                Some(LinkChange::Down) => panic!("k={k}: link down during bring-up"),
                None => {}
            }
        }
        panic!("k={k}: the service task never reported the link or the device gone")
    });
    let r =
        r.unwrap_or_else(|| panic!("i40e: bring-up with the device gone after {k} accesses hung"));
    (r, removal.accesses(), removal.lost_reads())
}

fn check(cfg: &ModelConfig, k: u64, clean: u64) {
    let (r, _, lost) = removed_after(cfg, k);
    match r {
        Err(e) => assert_eq!(
            e.kind(),
            Kind::Gone,
            "i40e: gone after {k} of {clean}: {e:?}"
        ),
        Ok(()) => assert_eq!(
            lost, 0,
            "i40e: gone after {k} of {clean}, {lost} reads of all ones, and Ok"
        ),
    }
}

fn clean(cfg: &ModelConfig) -> u64 {
    let (r, n, lost) = removed_after(cfg, u64::MAX);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    n
}

#[test]
fn surprise_removal_at_every_access_of_xl710_bring_up_is_gone() {
    let cfg = ModelConfig::default();
    let n = clean(&cfg);
    eprintln!("xl710 bring-up: {n} register accesses");
    for k in 0..n {
        check(&cfg, k, n);
    }
}

#[test]
fn surprise_removal_at_every_access_of_x722_bring_up_is_gone() {
    let cfg = ModelConfig::x722();
    let n = clean(&cfg);
    eprintln!("x722 bring-up: {n} register accesses");
    for k in 0..n {
        check(&cfg, k, n);
    }
}
