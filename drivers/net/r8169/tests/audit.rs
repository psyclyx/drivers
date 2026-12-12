//! `probe`'s auditors over the r8169 bring-up and data path, and a
//! surprise-removal sweep over attach and bring-up.
//!
//! * Fences: every register write that follows a CPU write to DMA memory
//!   (descriptor publish → `TxPoll`, ring zeroing → `TxDescStartAddr`) is
//!   ordered by a `Fence::DmaWrite`, as Linux's `writel()`/`wmb()` order it.
//! * Syncs: every descriptor byte handed to the device is synced for it,
//!   and every device-written byte read back is synced for the CPU.
//! * Gone: with the register block vanishing (`probe::fault::Removal`) at
//!   every access index of attach, bring-up and open, the run ends `Gone`
//!   (or `Ok` having lost no read), never panics or hangs (`Sim::run_within`).
//!   Both run on the four model chips and on RTL8127A with RSS (four Rx
//!   rings, the RSS write-back, `recover` from the address shadow).

mod common;

use common::*;
use hw::Kind;
use probe::fault::{Faulty, GoneAfter, Removal};
use probe::{Stamped, audit, decode};
use r8169::ctrl::{Config, Controller};
use r8169::regs::R8169;
use r8169::rx::RxQueue;
use r8169::tx::TxQueue;
use r8169::wire::TxOpts;
use r8169_model::{Chip, R8169Model};
use sim::{DMA_BASE, DmaBuffer, Sim};

const CHIPS: [Chip; 4] = [
    Chip::Rtl8168h,
    Chip::Rtl8125b,
    Chip::Rtl8169sc,
    Chip::Rtl8127a,
];

/// What a sweep or audit runs: one chip on one Rx ring, or RTL8127A with
/// RSS (32 vectors, four Rx rings, the RSS descriptor layout).
#[derive(Debug, Clone, Copy)]
enum Variant {
    One(Chip),
    Rss,
}

fn variants() -> impl Iterator<Item = Variant> {
    CHIPS.into_iter().map(Variant::One).chain([Variant::Rss])
}

fn trace(v: Variant) -> Vec<Stamped> {
    match v {
        Variant::One(chip) => scenario(chip),
        Variant::Rss => rss_scenario(),
    }
}

/// RTL8127A with four RSS rings: frames to every ring read back (synced
/// for the CPU) and re-posted, a transmit reclaimed, `recover` (which
/// re-posts every ring from the address shadow), and frames again.
fn rss_scenario() -> Vec<Stamped> {
    let mut l = live_rss(32, 4);
    let irq = l.ctrl.irq_handle();
    let round = |l: &mut Rss, base: u16| {
        for i in 0..16u16 {
            let (sport, dport) = (base + i, 443);
            let f = ip_frame(6, sport, dport, i as u8);
            let (_, ring) = expected(sport, dport, 4);
            l.inject(&f);
            assert_eq!(
                irq.take_vector(ring as u32),
                Some(r8169::VectorRole::Rx(ring as u32))
            );
            let r = l.rx[ring].receive(&l.sim).expect("received");
            let addr = l.rx[ring].addr_at(r.slot);
            let b = l.bufs[ring]
                .iter()
                .find(|b| b.bus_addr() == addr)
                .expect("buffer");
            b.sync_for_cpu(0, f.len());
            let mut got = vec![0u8; f.len()];
            b.read_bytes(0, &mut got);
            assert_eq!(got, f);
            l.rx[ring].post(&l.sim, r.slot, addr);
            irq.enable_vector(ring as u32);
        }
    };
    round(&mut l, 1000);
    let f = test_frame(300);
    let mut buf = l.sim.alloc(f.len(), 64);
    buf.write_bytes(0, &f);
    buf.sync_for_device(0, f.len());
    let seg = r8169::tx::Segment::new(buf.bus_addr(), f.len() as u32);
    let h =
        l.tx.transmit(&l.sim, core::iter::once(seg), TxOpts::default())
            .expect("transmit");
    l.sim.tick();
    assert!(l.tx.reclaim(&l.sim, &h));
    l.sim
        .run(
            l.ctrl
                .recover(&l.sim, &l.pci, None, &mut l.tx, &mut l.rx[..]),
        )
        .expect("recover");
    round(&mut l, 5000);
    l.sim.records()
}

/// Bring-up, open, link, one transmitted frame reclaimed, one received
/// frame read back and its buffer re-posted. The payload buffers are
/// synced the way a network stack would (`dma_map_single`).
fn scenario(chip: Chip) -> Vec<Stamped> {
    let mut l = live(model(chip));
    let f = test_frame(600);
    let mut buf = l.sim.alloc(f.len(), 64);
    buf.write_bytes(0, &f);
    buf.sync_for_device(0, f.len());
    let seg = r8169::tx::Segment::new(buf.bus_addr(), f.len() as u32);
    let h =
        l.tx.transmit(&l.sim, core::iter::once(seg), TxOpts::default())
            .expect("transmit");
    l.sim.tick();
    let sent = l
        .sim
        .with_device(|m, _| m.take_transmitted())
        .expect("sent");
    assert_eq!(sent.bytes, f);
    assert!(l.tx.reclaim(&l.sim, &h));

    let r = l.inject(&f).expect("received");
    let len = match r.verdict {
        r8169::RxVerdict::Deliver { len, .. } => usize::from(len),
        other => panic!("not delivered: {other:?}"),
    };
    let addr = l.rx.addr_at(r.slot);
    let rb = l
        .bufs
        .iter()
        .find(|b| b.bus_addr() == addr)
        .expect("buffer");
    rb.sync_for_cpu(0, len);
    let mut got = vec![0u8; len];
    rb.read_bytes(0, &mut got);
    assert_eq!(&got[..f.len()], &f[..]);
    l.repost(&r);
    l.sim.records()
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!(
        "{}",
        decode::with(R8169).span(t, from.saturating_sub(12), to)
    );
}

#[test]
fn bring_up_and_data_path_are_fenced() {
    for chip in variants() {
        let t = trace(chip);
        let unfenced: Vec<_> = audit::fences(&t, R8169).collect();
        for u in &unfenced {
            show(&t, u, u.dma, u.write);
        }
        assert_eq!(
            unfenced,
            [],
            "{chip:?}: register writes not ordered after DMA writes"
        );
    }
}

#[test]
fn bring_up_and_data_path_are_synced() {
    for chip in variants() {
        let t = trace(chip);
        let unsynced: Vec<_> = audit::sync(&t, R8169).collect();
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
            "{chip:?}: DMA accesses without cache maintenance"
        );
    }
}

type Gone<'a> = Faulty<sim::SimMmio<R8169Model>, &'a Removal>;

/// Virtual time after which a run with the device gone counts as hung:
/// far beyond any `Timeouts::LINUX` bound bring-up waits on.
const HANG: core::time::Duration = hw::time::s(60);

/// Attach, reset, MAC address, rings (every RSS ring), open and one link
/// check with the device leaving the bus after `removal`'s access count.
fn bring_up_with(v: Variant, removal: &Removal) -> Result<(), r8169::Error> {
    let (chip, pci, config) = match v {
        Variant::One(chip) => {
            let pci = pci_for(chip);
            let c = Config::for_pci(hw::PciKey::read_from(&pci)).expect("in table");
            (chip, pci, c)
        }
        Variant::Rss => {
            let (pci, c) = config(32, 4);
            (Chip::Rtl8127a, pci, c)
        }
    };
    let sim = Sim::new(R8169Model::new(model(chip)), DMA_BASE);
    let regs = Faulty::new(sim.mmio(), removal);
    let mut ctrl: Controller<&Gone<'_>> = Controller::new(&regs, config)?;
    let within = |what: &str| format!("{v:?}: {what} hung with the device gone");
    sim.run_within(HANG, ctrl.reset(&sim))
        .unwrap_or_else(|| panic!("{}", within("reset")))?;
    let mac = sim
        .run_within(HANG, ctrl.read_mac_addr(&sim))
        .unwrap_or_else(|| panic!("{}", within("read_mac_addr")))?;
    // A device that left part-way through the read is `Gone`, never a
    // missing or a wrong address.
    assert_eq!(
        mac,
        Some(MAC),
        "{v:?}: address read from a vanishing device"
    );
    sim.run_within(HANG, ctrl.set_mac_addr(&sim, MAC))
        .unwrap_or_else(|| panic!("{}", within("set_mac_addr")))?;
    let bytes = Controller::<&Gone<'_>>::ring_bytes(RING);
    let mut tx = TxQueue::new(sim.alloc(bytes, 256), ctrl.mmio_handle(), RING, ctrl.chip())?;
    let rx_bytes = Controller::<&Gone<'_>>::rx_ring_bytes(RING);
    let mut rx = Vec::new();
    let mut bufs = Vec::new();
    for _ in 0..ctrl.rx_rings() {
        let mut q = RxQueue::new(sim.alloc(rx_bytes, 256), RING, ctrl.rx_options())?;
        let b = rx_buffers(&sim, RING as usize);
        q.fill(&sim, b.iter().map(DmaBuffer::bus_addr));
        rx.push(q);
        bufs.push(b);
    }
    sim.run_within(HANG, ctrl.up(&sim, &pci, None, &mut tx, &mut rx[..]))
        .unwrap_or_else(|| panic!("{}", within("up")))?;
    sim.tick();
    sim.run_within(HANG, ctrl.check_link(&sim))
        .unwrap_or_else(|| panic!("{}", within("check_link")))?;
    Ok(())
}

/// For every access index of bring-up, the device leaves there: the run
/// ends `Gone`, or `Ok` having lost no read (the remaining accesses were
/// writes), and never panics or hangs.
#[test]
fn surprise_removal_at_every_access_is_gone() {
    for chip in variants() {
        let clean = Removal::after(u64::MAX);
        bring_up_with(chip, &clean).expect("clean bring-up");
        let total = clean.accesses();
        assert!(total > 50, "{chip:?}: {total} accesses");
        for k in 0..total {
            let removal = Removal::after(k);
            match bring_up_with(chip, &removal) {
                Err(e) if e.kind() == Kind::Gone => {}
                Ok(()) if removal.lost_reads() == 0 => {}
                other => panic!(
                    "{chip:?}: gone after {k} of {total} accesses ({} reads lost): {other:?}",
                    removal.lost_reads()
                ),
            }
        }
    }
}

/// Regression: the address is read a byte at a time (`MAC0..5`, or two ERI
/// words). A device that left after the first four bytes used to yield
/// `00:e0:4c:68:ff:ff`, a valid unicast address, as `Ok(Some(..))`.
#[test]
fn mac_address_from_a_device_leaving_mid_read_is_gone() {
    for chip in CHIPS {
        let sim = Sim::new(R8169Model::new(model(chip)), DMA_BASE);
        let pci = pci_for(chip);
        let config = Config::for_pci(hw::PciKey::read_from(&pci)).expect("in table");
        // Count the accesses up to the address read on a live device.
        let live = Faulty::new(sim.mmio(), GoneAfter { accesses: u64::MAX });
        let mut ctrl = Controller::new(&live, config).expect("attach");
        sim.run(ctrl.reset(&sim)).expect("reset");
        let before = live.accesses();
        assert_eq!(sim.run(ctrl.read_mac_addr(&sim)), Ok(Some(MAC)));
        let during = live.accesses() - before;
        for cut in 1..during {
            let sim = Sim::new(R8169Model::new(model(chip)), DMA_BASE);
            let regs = Faulty::new(
                sim.mmio(),
                GoneAfter {
                    accesses: before + cut,
                },
            );
            let mut ctrl = Controller::new(&regs, config).expect("attach");
            sim.run(ctrl.reset(&sim)).expect("reset");
            assert_eq!(
                sim.run(ctrl.read_mac_addr(&sim)).map_err(|e| e.kind()),
                Err(Kind::Gone),
                "{chip:?}: gone {cut} accesses into the address read"
            );
        }
    }
}
