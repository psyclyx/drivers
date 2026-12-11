//! `probe`'s auditors over the r8169 bring-up and data path, and a
//! surprise-removal sweep over attach and bring-up.
//!
//! * Fences: every register write that follows a CPU write to DMA memory
//!   (descriptor publish → `TxPoll`, ring zeroing → `TxDescStartAddr`) is
//!   ordered by a `Fence::DmaWrite`, as Linux's `writel()`/`wmb()` order it.
//! * Syncs: every descriptor byte handed to the device is synced for it,
//!   and every device-written byte read back is synced for the CPU.
//! * Gone: with the register block vanishing after `k` accesses, for every
//!   `k` attach + bring-up + open returns an error whose kind is `Gone`.

mod common;

use common::*;
use hw::Kind;
use probe::fault::{Faulty, GoneAfter};
use probe::{Stamped, audit, decode};
use r8169::ctrl::{Config, Controller};
use r8169::regs::R8169;
use r8169::rx::RxQueue;
use r8169::tx::TxQueue;
use r8169::wire::TxOpts;
use r8169_model::{Chip, R8169Model};
use sim::{DMA_BASE, DmaBuffer, Sim};

const CHIPS: [Chip; 3] = [Chip::Rtl8168h, Chip::Rtl8125b, Chip::Rtl8169sc];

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
    for chip in CHIPS {
        let t = scenario(chip);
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
    for chip in CHIPS {
        let t = scenario(chip);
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

type Gone<'a> = &'a Faulty<sim::SimMmio<R8169Model>, GoneAfter>;

/// Attach, reset, MAC address, rings, open and one link check over a
/// register block that vanishes after `k` accesses. `Ok(accesses)` when
/// everything finished before the device left.
fn bring_up_gone_after(chip: Chip, k: u64) -> Result<u64, r8169::Error> {
    let sim = Sim::new(R8169Model::new(model(chip)), DMA_BASE);
    let pci = pci_for(chip);
    let config = Config::for_pci(hw::PciKey::read_from(&pci)).expect("in table");
    let regs = Faulty::new(sim.mmio(), GoneAfter { accesses: k });
    let r: &Faulty<_, _> = &regs;
    let mut ctrl: Controller<Gone<'_>> = Controller::new(r, config)?;
    sim.run(ctrl.reset(&sim))?;
    let mac = sim.run(ctrl.read_mac_addr(&sim))?;
    // A device that left part-way through the read is `Gone`, never a
    // missing or a wrong address.
    assert_eq!(
        mac,
        Some(MAC),
        "k={k}: address read from a vanishing device"
    );
    let mac = MAC;
    sim.run(ctrl.set_mac_addr(&sim, mac))?;
    let bytes = Controller::<Gone<'_>>::ring_bytes(RING);
    let mut tx = TxQueue::new(sim.alloc(bytes, 256), ctrl.mmio_handle(), RING, ctrl.chip())?;
    let mut rx = RxQueue::new(sim.alloc(bytes, 256), RING, ctrl.rx_options())?;
    let bufs = rx_buffers(&sim, RING as usize);
    rx.fill(&sim, bufs.iter().map(DmaBuffer::bus_addr));
    sim.run(ctrl.up(&sim, &pci, None, &mut tx, &mut rx))?;
    sim.tick();
    sim.run(ctrl.check_link(&sim))?;
    Ok(regs.accesses())
}

#[test]
fn surprise_removal_at_every_access_is_gone() {
    for chip in CHIPS {
        let total = bring_up_gone_after(chip, u64::MAX).expect("clean bring-up");
        assert!(total > 50, "{chip:?}: {total} accesses");
        for k in 0..total {
            match bring_up_gone_after(chip, k) {
                Err(e) if e.kind() == Kind::Gone => {}
                other => panic!("{chip:?}: gone after {k} of {total} accesses: {other:?}"),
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
