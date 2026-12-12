//! `probe`'s audits over the host, and a surprise removal at every
//! register access of bring-up and a channel exchange.
//!
//! * Fences and syncs: power up through an FBC load, both IPCR channels
//!   started, receive buffers queued, a message out and its echo back;
//!   both auditors must find nothing against the MHI map. Doorbells sit
//!   at run-time offsets the map does not name, so they count as ordered.
//! * Removal: the register region is wrapped in `probe::Faulty` with a
//!   shared `Removal::after(k)` for every `k` up to the clean run's access
//!   count; each run, under `Sim::run_within`, ends `Gone`, or `Ok` having
//!   lost no read.

mod common;

use core::cell::RefCell;
use core::time::Duration;

use common::*;
use hw::regmap::Width;
use hw::{DmaBuffer, Kind, Mmio, Segment};
use mhi::host::Host;
use mhi::regs::MHI;
use mhi::{Channel, TreFlags};
use mhi_model::MhiModel;
use probe::fault::{Faulty, Plan, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, Sim};

type Out = (mhi::Ee, Vec<u8>);

async fn scenario<M: Mmio>(sim: &S, host: &mut Host<M, Dma, 2>, fw: &mut Fw) -> mhi::Result<Out> {
    host.prepare(&sim)?;
    let ee = host.power_up(sim, &mut fw.image()).await?;
    let mut ul = Channel::new(sim.alloc(128, 128), &CHANNELS[0])?;
    let mut dl = Channel::new(sim.alloc(128, 128), &CHANNELS[1])?;
    host.start_channel(sim, &mut ul).await?;
    host.start_channel(sim, &mut dl).await?;
    let rx = sim.alloc(64, 64);
    host.queue(sim, &mut dl, Segment::new(rx.bus_addr(), 64), TreFlags::EOT)?;
    let mut tx = sim.alloc(64, 64);
    tx.write_bytes(0, b"hello, firmware");
    tx.sync_for_device(0, 15);
    host.queue(sim, &mut ul, Segment::new(tx.bus_addr(), 15), TreFlags::EOT)?;
    sim.sleep(hw::time::ms(1)).await;
    let mut got = 0;
    while let Some(t) = host.poll_data(sim, 1)? {
        let ch = if u32::from(t.chan) == 20 {
            &mut ul
        } else {
            &mut dl
        };
        host.complete(sim, ch, &t, |x| {
            if t.chan == 21 {
                got = x.len as usize;
            }
        })?;
    }
    rx.sync_for_cpu(0, got);
    let mut back = vec![0; got];
    rx.read_bytes(0, &mut back);
    host.reset_channel(sim, &mut ul).await?;
    host.power_down(sim, true).await?;
    Ok((ee, back))
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(MHI).span(t, from.saturating_sub(4), to));
}

#[test]
fn bring_up_and_an_exchange_pass_the_fence_and_sync_audits() {
    let sim = Sim::new(MhiModel::new(model_config()), DMA_BASE);
    let (ctx, cmd, ers) = buffers(&sim, &CONTROLLER);
    let mut host = Host::new(sim.mmio(), ctx, cmd, ers, config()).unwrap();
    let mut fw = Fw::load(&sim);
    let (_, back) = sim.run(scenario(&sim, &mut host, &mut fw)).unwrap();
    assert_eq!(back, b"hello, firmware");
    let t = sim.records();
    let unfenced: Vec<_> = audit::fences(&t, MHI).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "mhi: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(&t, MHI).collect();
    for u in &unsynced {
        eprintln!("{u:?}");
    }
    assert_eq!(unsynced, [], "mhi: DMA accesses without cache maintenance");
}

struct LostReads<'a> {
    removal: &'a Removal,
    at: RefCell<Vec<usize>>,
}

impl Plan for LostReads<'_> {
    fn read(&self, _: u64, offset: usize, _: Width, device: impl FnOnce() -> u64) -> u64 {
        if self.removal.is_gone() {
            self.at.borrow_mut().push(offset);
        }
        device()
    }
}

const HANG: Duration = Duration::from_secs(60);

fn removed_after(k: u64) -> (mhi::Result<Out>, u64, Vec<usize>) {
    let sim = Sim::new(MhiModel::new(model_config()), DMA_BASE);
    let removal = Removal::after(k);
    let lost = LostReads {
        removal: &removal,
        at: RefCell::new(Vec::new()),
    };
    let regs = Faulty::new(sim.mmio(), (&lost, &removal));
    let (ctx, cmd, ers) = buffers(&sim, &CONTROLLER);
    let mut host = Host::new(&regs, ctx, cmd, ers, config()).unwrap();
    let mut fw = Fw::load(&sim);
    let r = sim
        .run_within(HANG, scenario(&sim, &mut host, &mut fw))
        .unwrap_or_else(|| panic!("mhi: gone after {k} accesses hung"));
    let at = lost.at.take();
    (r, removal.accesses(), at)
}

/// Findings it pinned: none.
#[test]
fn surprise_removal_at_every_access_is_gone() {
    let (clean, n, lost) = removed_after(u64::MAX);
    let clean = clean.expect("clean run");
    assert_eq!(lost, []);
    assert!(n > 50, "the scenario made {n} accesses");
    eprintln!("mhi: the clean scenario makes {n} register accesses");
    let mut finished = 0;
    for k in 0..=n {
        let (r, _, lost) = removed_after(k);
        match r {
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "gone after {k} of {n}: {e:?}"),
            Ok(v) => {
                assert_eq!(lost, [], "gone after {k} of {n}: Ok having read all ones");
                assert_eq!(v, clean, "gone after {k}: Ok, differently");
                finished += 1;
            }
        }
    }
    eprintln!("mhi: {finished} removals went unnoticed (writes only)");
}
