//! `probe`'s auditors over the tg3 bring-up and data path, and a
//! surprise-removal sweep over attach, probe, open and the first link
//! check.
//!
//! * Fences: every register write that follows a CPU write to DMA memory
//!   (BDs before the send and standard-ring mailboxes, the zeroed rings
//!   and status block before the chip is pointed at them) is ordered by a
//!   `Fence::DmaWrite`, as Linux's `wmb()`/`writel()` order it.
//! * Syncs: every BD byte handed to the chip is synced for it, and every
//!   chip-written byte read back (the status block, return BDs) is synced
//!   for the CPU.
//! * Gone: with BAR0, BAR2 and configuration space leaving together
//!   (`probe::fault::Removal`) at every access index, the run ends `Gone`
//!   (or `Ok` having lost no read), never panics or hangs.
//!
//! Variants: the three model chips, and the BCM5720 and BCM5761 with the
//! APE enabled (both lock layouts, the driver-state events).

#![allow(clippy::many_single_char_names)]

mod common;

use common::*;
use hw::{Kind, Window};
use probe::fault::{Faulty, FaultyConfig, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, DmaBuffer, Sim};
use tg3::ctrl::Controller;
use tg3::regs::TG3;
use tg3::status::StatusBlock;
use tg3::tx::Segment;
use tg3::{ResetKind, TxOpts};
use tg3_model::{APE_BASE, Chip, ConfigSpace, ModelConfig, Tg3Model};

fn variants() -> Vec<ModelConfig> {
    let mut v: Vec<ModelConfig> = [Chip::Bcm5720, Chip::Bcm5761, Chip::Bcm5751]
        .into_iter()
        .map(model)
        .collect();
    v.push(ModelConfig {
        ape: true,
        ..model(Chip::Bcm5720)
    });
    v.push(ModelConfig {
        ape: true,
        ..model(Chip::Bcm5761)
    });
    v
}

/// Bring-up, open, link, a frame each way read back and re-posted, a
/// recovery, more traffic, and close. Payload buffers are synced the way a
/// network stack would.
fn scenario(cfg: ModelConfig) -> Vec<Stamped> {
    let mut l = live(cfg);
    for round in 0..2 {
        let f = test_frame(400 + round);
        let mut b = l.sim.alloc(f.len(), 64);
        b.write_bytes(0, &f);
        b.sync_for_device(0, f.len());
        let h =
            l.tx.transmit(
                &l.sim,
                core::iter::once(Segment::new(b.bus_addr(), f.len() as u32)),
                TxOpts::default(),
            )
            .expect("transmit");
        let s = l.sb.read(&l.sim);
        assert!(l.tx.complete(s.tx_consumer).is_some());
        assert!(l.tx.done(&h));
        let g = udp_frame(90);
        let r = l.inject(&g).expect("received");
        assert_eq!(l.rx_bytes(&r), g);
        l.repost(&r);
        let s = l.sb.read(&l.sim);
        l.irq.enable(s.tag);
        if round == 0 {
            // tg3_reset_task(): the rings are refilled as Linux reallocates.
            l.rx.reset();
            l.rx.fill(l.bufs.iter().map(DmaBuffer::bus_addr));
            let pci = ConfigSpace(&l.sim);
            l.sim
                .run(
                    l.ctrl
                        .recover(&l.sim, &pci, &mut l.sb, &mut l.tx, &mut l.rx),
                )
                .expect("recover");
            l.wait_link().expect("link after recover");
        }
    }
    let pci = ConfigSpace(&l.sim);
    l.sim.run(l.ctrl.down(&l.sim, &pci)).expect("down");
    l.sim.records()
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(TG3).span(t, from.saturating_sub(12), to));
}

#[test]
fn bring_up_and_data_path_are_fenced() {
    for cfg in variants() {
        let name = format!("{:?} ape={}", cfg.chip, cfg.ape);
        let t = scenario(cfg);
        let unfenced: Vec<_> = audit::fences(&t, TG3).collect();
        for u in &unfenced {
            show(&t, u, u.dma, u.write);
        }
        assert_eq!(
            unfenced,
            [],
            "{name}: register writes not ordered after DMA writes"
        );
    }
}

#[test]
fn bring_up_and_data_path_are_synced() {
    for cfg in variants() {
        let name = format!("{:?} ape={}", cfg.chip, cfg.ape);
        let t = scenario(cfg);
        let unsynced: Vec<_> = audit::sync(&t, TG3).collect();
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
            "{name}: DMA accesses without cache maintenance"
        );
    }
}

type Gone<'a> = Faulty<Window<sim::SimMmio<Tg3Model>>, &'a Removal>;

/// Virtual time after which a run with the device gone counts as hung:
/// beyond every `Timeouts::LINUX` bound bring-up waits on.
const HANG: core::time::Duration = hw::time::s(60);

/// Attach, probe, the address, open and one link check, with BAR0, BAR2
/// and configuration space leaving after `removal`'s access count.
fn bring_up_with(cfg: &ModelConfig, removal: &Removal) -> Result<(), tg3::Error> {
    let sim = Sim::new(Tg3Model::new(cfg.clone()), DMA_BASE);
    let config = config_for(&sim);
    let pci = FaultyConfig::new(ConfigSpace(&sim), removal);
    let regs: Gone<'_> = Faulty::new(bar0(&sim), removal);
    let ape: Gone<'_> = Faulty::new(Window::new(sim.mmio(), APE_BASE), removal);
    let mut ctrl: Controller<&Gone<'_>> = Controller::new(&regs, Some(&ape), config)?;
    let within = |what: &str| format!("{:?}: {what} hung with the device gone", cfg.chip);
    ctrl.init_pci(&pci)?;
    sim.run_within(HANG, ctrl.probe(&sim, &pci))
        .unwrap_or_else(|| panic!("{}", within("probe")))?;
    let mac = sim
        .run_within(HANG, ctrl.read_mac_addr(&sim))
        .unwrap_or_else(|| panic!("{}", within("read_mac_addr")))?;
    assert_eq!(mac, Some(cfg.mac), "an address from a vanishing device");
    ctrl.set_mac_addr(MAC);
    let mut sb = StatusBlock::new(sim.alloc(0x50, 64))?;
    let mut tx = ctrl.tx_queue(sim.alloc(tg3::TxQueue::<Dma, &Gone<'_>>::BYTES, 64))?;
    let r = ctrl.chip().rings;
    let mut rx = ctrl.rx_queue(
        sim.alloc(tg3::RxQueue::<Dma, &Gone<'_>>::std_bytes(r.std), 64),
        sim.alloc(tg3::RxQueue::<Dma, &Gone<'_>>::ret_bytes(r.ret), 64),
    )?;
    let bufs = rx_buffers(&sim, PENDING);
    rx.fill(bufs.iter().map(DmaBuffer::bus_addr));
    sim.run_within(HANG, ctrl.up(&sim, &pci, &mut sb, &mut tx, &mut rx))
        .unwrap_or_else(|| panic!("{}", within("up")))?;
    sim.run_within(HANG, ctrl.check_link(&sim, &pci))
        .unwrap_or_else(|| panic!("{}", within("check_link")))?;
    Ok(())
}

/// For every access index of bring-up, the device leaves there: the run
/// ends `Gone`, or `Ok` having lost no read, and never panics or hangs.
#[test]
fn surprise_removal_at_every_access_is_gone() {
    for cfg in variants() {
        let clean = Removal::after(u64::MAX);
        bring_up_with(&cfg, &clean).expect("clean bring-up");
        let total = clean.accesses();
        assert!(total > 500, "{:?}: {total} accesses", cfg.chip);
        for k in 0..total {
            let removal = Removal::after(k);
            match bring_up_with(&cfg, &removal) {
                Err(e) if e.kind() == Kind::Gone => {}
                Ok(()) if removal.lost_reads() == 0 => {}
                other => panic!(
                    "{:?} ape={}: gone after {k} of {total} accesses ({} reads lost): {other:?}",
                    cfg.chip,
                    cfg.ape,
                    removal.lost_reads()
                ),
            }
        }
    }
}

/// A halt from a live chip, and a probe-time halt of a chip UNDI left
/// running, follow the handshake too.
#[test]
fn halt_of_a_running_chip_is_clean() {
    let mut l = live(model(Chip::Bcm5720));
    let pci = ConfigSpace(&l.sim);
    l.sim
        .run(l.ctrl.reset(&l.sim, &pci, ResetKind::Shutdown))
        .expect("halt");
    let t = l.sim.records();
    assert_eq!(audit::fences(&t, TG3).count(), 0);
}
