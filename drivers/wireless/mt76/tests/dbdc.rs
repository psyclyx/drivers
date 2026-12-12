//! Band 1 of the MT7915 family (DBDC) against the model: its transmit
//! ring and receive rings programmed and its receive interrupts unmasked
//! as `mt7915_dma_init()`/`mt7915_dma_start()` do, on one PCIe function and
//! with the second function's engine copies; traffic and transmit-free
//! events on band 1; band 1 kept up through SER and a full restart; and the
//! set-ups that must not carry band 1 traffic.
#![allow(clippy::many_single_char_names)]

mod common;

use core::time::Duration;

use common::*;
use hw::{DmaBuffer, Mmio, Segment, Window};
use mt76::chip::{MT7915, MT7916};
use mt76::ctrl::State;
use mt76::queue::{Band1, RxRing, TxRing};
use mt76::regs::ap;
use mt76::wire::mcu::{Rxd, pkt_type};
use mt76::{Error, Inbound, Invalid};
use mt76_model::{HIF2_BAR, ModelConfig};
use probe::query;

/// Band 1's rings and its receive buffers (slot `i` gets buffer `i`).
struct B1 {
    rings: Band1<M, D>,
    bufs: D,
}

/// Band 1's rings at the controller's `band1_layout()`.
fn band1(w: &World) -> B1 {
    let l = w.ctrl.band1_layout().expect("a DBDC chip");
    B1 {
        rings: Band1 {
            tx: TxRing::new(
                w.sim.alloc(TX_COUNT as usize * 16, 16),
                w.sim.mmio(),
                l.tx.regs(),
                TX_COUNT,
            )
            .unwrap(),
            rx: RxRing::new(
                w.sim.alloc(RX_COUNT as usize * 16, 16),
                w.sim.mmio(),
                l.rx.regs(),
                RX_COUNT,
            )
            .unwrap(),
        },
        bufs: w.sim.alloc(RX_COUNT as usize * RX_BUF as usize, 16),
    }
}

fn start_with_band1(w: &mut World, b: &mut B1) {
    let fw = mt76::ctrl::Firmware::with_wa(&w.fw.0, &w.fw.1, &w.wa);
    w.sim
        .run(
            w.ctrl
                .start(&w.sim, &mut w.tx, &mut w.rx, Some(&mut b.rings), &fw),
        )
        .expect("start with band 1");
    w.post_rx();
    post(w, b);
}

fn post(w: &World, b: &mut B1) {
    loop {
        let slot = b.rings.rx.state().tail;
        let seg = Segment::new(b.bufs.bus_addr_at(slot as usize * RX_BUF as usize), RX_BUF);
        if b.rings.rx.post(seg).unwrap().is_none() {
            break;
        }
    }
    b.rings.rx.kick(&w.sim);
}

/// A frame out on band 1; its echo back on band 1's receive ring.
fn band1_echo(w: &World, b: &mut B1, byte: u8, len: usize) -> Option<Vec<u8>> {
    let (_bufs, segs) = w.frame(&[&vec![byte; len]]);
    b.rings.tx.push(&segs).unwrap();
    b.rings.tx.kick(&w.sim);
    w.sim.advance(Duration::from_micros(200));
    let f = b.rings.rx.take(&w.sim)?;
    let off = f.slot.0 as usize * RX_BUF as usize;
    let n = f.done.len as usize;
    b.bufs.sync_for_cpu(off, n);
    let mut v = vec![0u8; n];
    b.bufs.read_bytes(off, &mut v);
    Some(v)
}

/// The WA's transmit-free notifications read so far.
fn tx_free(w: &mut World) -> usize {
    let mut n = 0;
    while let Some(ib) = w.ctrl.poll_mcu(&w.sim) {
        if let Inbound::Packet(ev) = ib {
            let rxd = Rxd::decode(ev).unwrap();
            assert_eq!(rxd.pkt_type, pkt_type::TXRX_NOTIFY);
            n += 1;
        }
    }
    n
}

fn rejected(w: &World) -> Vec<&'static str> {
    w.sim.with_device(|m, _| m.log().rejected.clone())
}

fn last_write(w: &World, offset: usize) -> Option<u64> {
    query::writes(&w.sim.trace(), offset).last().map(|a| a.1)
}

#[test]
fn mt7915_band1_is_programmed_unmasked_and_carries_traffic() {
    let mut w = world(ModelConfig::mt7915());
    let mut b = band1(&w);
    start_with_band1(&mut w, &mut b);
    assert_eq!(w.ctrl.state(), State::Running);
    assert!(w.ctrl.detected().band1);
    assert_eq!(rejected(&w), [] as [&str; 0]);
    let l = MT7915.layout.band1.unwrap();
    // mt7915_dma_init(): MT_TXQ_BAND1 on WFDMA1 ring 19, MT_RXQ_BAND1 on
    // WFDMA0 ring 1, MT_RXQ_BAND1_WA on WFDMA1 ring 2, each programmed.
    for r in [l.tx, l.rx, l.rx_wa] {
        assert!(last_write(&w, r.regs().desc_base.offset).is_some(), "{r:?}");
    }
    assert_eq!(
        last_write(&w, l.tx.regs().ring_size.offset),
        Some(u64::from(TX_COUNT))
    );
    // mt7915_dma_start(): MT_INT_BAND1_RX_DONE among the sources.
    assert_eq!(
        last_write(&w, ap::MT7915_INT_MASK_CSR.offset),
        Some(u64::from(MT7915.irq.with_band1()))
    );
    let h = w.ctrl.irq_handle();
    let _ = h.take_irq();
    h.rearm();
    // A frame out on band 1 comes back on band 1 (not band 0); the WA
    // frees it on MT_RXQ_BAND1_WA.
    assert_eq!(band1_echo(&w, &mut b, 0x5a, 700), Some(vec![0x5a; 700]));
    assert!(w.rx.take(&w.sim).is_none());
    let irq = h.take_irq();
    let work = w.ctrl.on_irq(irq);
    assert!(work.rx_band1 && work.rx_events && !work.rx_data, "{work:?}");
    assert_eq!(tx_free(&mut w), 1);
    h.rearm();
    let log = w.sim.with_device(|m, _| m.log().clone());
    assert_eq!(log.band1_frames, [vec![0x5a; 700]]);
    assert_eq!(log.frames.len(), 0);
    // Band 0 still works beside it.
    let (_bb, segs) = w.frame(&[&[1u8; 100]]);
    w.tx.push(&segs).unwrap();
    w.tx.kick(&w.sim);
    w.sim.advance(Duration::from_micros(100));
    assert!(w.rx.take(&w.sim).is_some());
    assert!(b.rings.rx.take(&w.sim).is_none());
}

#[test]
fn mt7915_with_a_second_function_puts_band1_on_its_engine_copies() {
    let mut w = world(ModelConfig {
        second_function: true,
        ..ModelConfig::mt7915()
    });
    let hif2 = Window::new(w.sim.mmio(), HIF2_BAR);
    assert!(w.ctrl.pair_hif2(&hif2, 1).unwrap());
    let l = w.ctrl.band1_layout().unwrap();
    // `+ hif1_ofs` for both receive rings; the transmit ring stays.
    assert_eq!(
        (l.tx.base, l.rx.base, l.rx_wa.base),
        (0xd5430, 0xd8510, 0xd9520)
    );
    let mut b = band1(&w);
    start_with_band1(&mut w, &mut b);
    assert_eq!(rejected(&w), [] as [&str; 0]);
    // Both masks carry band 1.
    for reg in [ap::MT7915_INT_MASK_CSR, ap::MT7915_INT1_MASK_CSR] {
        assert_eq!(
            last_write(&w, reg.offset),
            Some(u64::from(MT7915.irq.with_band1())),
            "{reg:?}"
        );
    }
    // The prefetch rows went to both functions' copies.
    let t = w.sim.trace();
    assert!(query::count_writes(&t, 0xd5680 + 8) > 0 && query::count_writes(&t, 0xd9680 + 8) > 0);
    let h = w.ctrl.irq_handle();
    let _ = h.take_irq();
    h.rearm();
    assert_eq!(band1_echo(&w, &mut b, 0x77, 300), Some(vec![0x77; 300]));
    // Band 1's completions arrive in the second function's status.
    let sta1 = w
        .sim
        .mmio()
        .read(hw::Reg::<u32>::new(ap::MT7915_INT1_SOURCE_CSR.offset));
    assert_ne!(sta1 & (1 << 17), 0, "{sta1:#x}");
    let work = w.ctrl.on_irq(h.take_irq());
    assert!(work.rx_band1 && work.rx_events, "{work:?}");
    assert_eq!(tx_free(&mut w), 1);
}

#[test]
fn mt7916_band1_uses_rings_5_and_3() {
    let mut w = world(ModelConfig::mt7916());
    let mut b = band1(&w);
    start_with_band1(&mut w, &mut b);
    assert_eq!(rejected(&w), [] as [&str; 0]);
    let l = MT7916.layout.band1.unwrap();
    assert_eq!((l.rx.ring, l.rx_wa.ring), (5, 3));
    assert!(last_write(&w, l.rx.regs().desc_base.offset).is_some());
    assert_eq!(
        last_write(&w, ap::MT7916_INT_MASK_CSR.offset),
        Some(u64::from(MT7916.irq.with_band1()))
    );
    assert_eq!(band1_echo(&w, &mut b, 9, 64), Some(vec![9; 64]));
    assert_eq!(tx_free(&mut w), 1);
}

#[test]
fn band1_stays_up_through_ser_and_a_full_restart() {
    let mut w = world(ModelConfig::mt7915());
    let mut b = band1(&w);
    start_with_band1(&mut w, &mut b);
    let h = w.ctrl.irq_handle();
    w.sim.with_device(|m, _| m.ser_trigger());
    let irq = h.take_irq();
    // Once band 1 is up, a reset without its rings is refused.
    assert_eq!(
        w.sim
            .run(w.ctrl.ser(&w.sim, &mut w.tx, &mut w.rx, None, irq.mcu_cmd)),
        Err(Error::Invalid(Invalid::NoQueue))
    );
    w.sim
        .run(w.ctrl.ser(
            &w.sim,
            &mut w.tx,
            &mut w.rx,
            Some(&mut b.rings),
            irq.mcu_cmd,
        ))
        .unwrap();
    assert_eq!(w.ctrl.state(), State::Running);
    assert_eq!(rejected(&w), [] as [&str; 0]);
    // mt7915_dma_start() after the handshake: band 1 unmasked again.
    assert_eq!(
        last_write(&w, ap::MT7915_INT_MASK_CSR.offset),
        Some(u64::from(MT7915.irq.with_band1()))
    );
    post(&w, &mut b);
    assert_eq!(band1_echo(&w, &mut b, 3, 128), Some(vec![3; 128]));

    w.sim.with_device(|m, _| m.watchdog(false));
    let fw = mt76::ctrl::Firmware::with_wa(&w.fw.0, &w.fw.1, &w.wa);
    let (ctrl, tx, rx, sim) = (&mut w.ctrl, &mut w.tx, &mut w.rx, &w.sim);
    sim.run(ctrl.recover(sim, tx, rx, Some(&mut b.rings), &fw))
        .unwrap();
    assert!(w.ctrl.detected().band1);
    post(&w, &mut b);
    assert_eq!(band1_echo(&w, &mut b, 4, 128), Some(vec![4; 128]));
    // Stop takes band 1 down; a restart without it leaves it down.
    w.sim
        .run(
            w.ctrl
                .stop(&w.sim, &mut w.tx, &mut w.rx, Some(&mut b.rings)),
        )
        .unwrap();
    assert!(!w.ctrl.detected().band1);
    bring_up(&mut w);
    assert!(!w.ctrl.detected().band1);
    assert_eq!(
        last_write(&w, ap::MT7915_INT_MASK_CSR.offset),
        Some(u64::from(MT7915.irq.all()))
    );
}

#[test]
fn band1_traffic_does_not_flow_unless_band1_is_set_up() {
    // Brought up without band 1: its transmit ring is never programmed,
    // so the engine consumes nothing from it and nothing comes back.
    let mut w = world(ModelConfig::mt7915());
    let mut b = band1(&w);
    bring_up(&mut w);
    assert!(!w.ctrl.detected().band1);
    post(&w, &mut b);
    assert_eq!(band1_echo(&w, &mut b, 1, 64), None);
    assert!(w.sim.with_device(|m, _| m.log().band1_frames.is_empty()));

    // A single-band MT7915 (no MT_HW_BOUND bit 5) has no band 1 to bring
    // up: the driver refuses band 1 rings.
    let mut w = world(ModelConfig {
        hw_bound: 0,
        ..ModelConfig::mt7915()
    });
    let mut b = band1(&w);
    let fw = mt76::ctrl::Firmware::with_wa(&w.fw.0, &w.fw.1, &w.wa);
    let r = w.sim.run(
        w.ctrl
            .start(&w.sim, &mut w.tx, &mut w.rx, Some(&mut b.rings), &fw),
    );
    assert_eq!(r, Err(Error::Invalid(Invalid::NoQueue)));
    assert!(!w.ctrl.detected().dbdc);
    // And the chip drops a band 1 frame a driver queues anyway (its
    // transmit ring programmed by hand).
    let mut w = world(ModelConfig {
        hw_bound: 0,
        ..ModelConfig::mt7915()
    });
    bring_up(&mut w);
    let tx1 = MT7915.layout.band1.unwrap().tx.regs();
    let ring = w.sim.alloc(TX_COUNT as usize * 16, 16);
    let m = w.sim.mmio();
    m.write(tx1.desc_base, ring.bus_addr().0 as u32);
    m.write(tx1.ring_size, TX_COUNT);
    let mut forced = TxRing::new(ring, w.sim.mmio(), tx1, TX_COUNT).unwrap();
    let (_f, segs) = w.frame(&[&[1u8; 40]]);
    forced.push(&segs).unwrap();
    forced.kick(&w.sim);
    w.sim.advance(Duration::from_micros(100));
    assert_eq!(rejected(&w), ["band 1 frame on a single-band chip"]);

    // Rings built where a single function has them, with a second
    // function paired: refused (band 1's receive rings moved).
    let mut w = world(ModelConfig {
        second_function: true,
        ..ModelConfig::mt7915()
    });
    let mut b = band1(&w);
    let hif2 = Window::new(w.sim.mmio(), HIF2_BAR);
    assert!(w.ctrl.pair_hif2(&hif2, 1).unwrap());
    let r = w.sim.run(
        w.ctrl
            .start(&w.sim, &mut w.tx, &mut w.rx, Some(&mut b.rings), &fw),
    );
    assert_eq!(r, Err(Error::Invalid(Invalid::NoQueue)));

    // A driver that forgets `hif1_ofs` and programs band 1's receive ring
    // on the first function's WFDMA0 (as if single-function): the chip
    // routes band 1 to the second function's copy, so frames go out and
    // never come back where it looks.
    let mut w = world(ModelConfig {
        second_function: true,
        ..ModelConfig::mt7915()
    });
    let hif2 = Window::new(w.sim.mmio(), HIF2_BAR);
    assert!(w.ctrl.pair_hif2(&hif2, 1).unwrap());
    let mut good = band1(&w);
    start_with_band1(&mut w, &mut good);
    let wrong = MT7915.layout.band1.unwrap().rx.regs();
    let ring = w.sim.alloc(RX_COUNT as usize * 16, 16);
    let m = w.sim.mmio();
    m.write(wrong.desc_base, ring.bus_addr().0 as u32);
    m.write(wrong.ring_size, RX_COUNT);
    let mut stray = RxRing::new(ring, w.sim.mmio(), wrong, RX_COUNT).unwrap();
    let bufs = w.sim.alloc(RX_COUNT as usize * RX_BUF as usize, 16);
    let _ = stray.post(Segment::new(bufs.bus_addr(), RX_BUF)).unwrap();
    stray.kick(&w.sim);
    // Nothing ever arrives on the block the forgetful driver programmed.
    let (_f, segs) = w.frame(&[&[0xeeu8; 80]]);
    good.rings.tx.push(&segs).unwrap();
    good.rings.tx.kick(&w.sim);
    w.sim.advance(Duration::from_micros(200));
    assert!(stray.take(&w.sim).is_none());
    // ... it went to the second function's copy, where the right ring is.
    assert!(good.rings.rx.take(&w.sim).is_some());
    assert_eq!(rejected(&w), [] as [&str; 0]);
}
