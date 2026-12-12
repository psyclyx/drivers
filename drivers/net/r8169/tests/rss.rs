//! RTL8127A receive side scaling against the model: Linux's ring count
//! ladder, the registers `rtl_hw_start()` programs (`RSS_CTRL_8125`, the
//! key, the indirection table, `RDSAR_Q1..`, `Q_NUM_CTRL_8125`,
//! `RTL_DESC_TYPE_CTRL`, vector mapping), frames steered to the ring the
//! table names with the hash in the write-back, the per-vector interrupt
//! handlers, and `recover` re-posting the shadowed buffer addresses the
//! RSS write-back overwrote.

mod common;

use common::*;
use hw::Slot;
use hw::pci::PciKey;
use r8169::ctrl::{Config, Controller};
use r8169::regs::{self, IntrStatus};
use r8169::rss::{self, HashType, RxHash, VectorRole};
use r8169::rx::RxLayout;
use r8169::wire::TxOpts;
use r8169::{Error, Invalid, RxVerdict};
use r8169_model::Chip;
use sim::Width;

#[test]
fn ring_count_follows_linux() {
    let rings = |nvecs, queues| {
        let (_, c) = config(nvecs, queues);
        let (_, ctrl) = world_with(model(Chip::Rtl8127a), c);
        (ctrl.rx_rings(), ctrl.rx_options().layout)
    };
    assert_eq!(rings(32, 4), (4, RxLayout::Rss));
    assert_eq!(rings(30, 6), (4, RxLayout::Rss));
    assert_eq!(rings(32, 64), (8, RxLayout::Rss));
    assert_eq!(rings(32, 1), (1, RxLayout::Default));
    assert_eq!(rings(1, 8), (1, RxLayout::Default));
    // pci_alloc_irq_vectors(30, 32) gives 30..=32 or Linux falls back to 1.
    let (_, c) = config(20, 4);
    let sim = sim::Sim::new(
        r8169_model::R8169Model::new(model(Chip::Rtl8127a)),
        sim::DMA_BASE,
    );
    assert!(matches!(
        Controller::new(sim.mmio(), c).err(),
        Some(Error::Invalid(Invalid::IrqVectors(20)))
    ));
    let (_, c) = config(32, 0);
    assert!(matches!(
        Controller::new(sim.mmio(), c).err(),
        Some(Error::Invalid(Invalid::RssQueues(0)))
    ));
    // No RSS on the 8125B whatever the caller wants.
    let pci = pci_for(Chip::Rtl8125b);
    let mut c = Config::for_pci(PciKey::read_from(&pci)).unwrap();
    c.rss_queues = 8;
    let (_, ctrl) = world_with(model(Chip::Rtl8125b), c);
    assert_eq!(ctrl.rx_rings(), 1);
}

#[test]
fn bring_up_programs_rss_like_linux() {
    let l = live_rss(32, 4);
    let s = &l.sim;
    assert_eq!(l.ctrl.rx_rings(), 4);
    // rtl8169_set_rss_hash_opt(), rtl8169_store_reta(), rtl8169_store_rss_key()
    assert_eq!(reg32(s, regs::RSS_CTRL_8125.offset), rss::rss_ctrl(4).0);
    let reta = rss::reta_words(&rss::default_indir_table(4));
    for (i, w) in reta.iter().enumerate() {
        assert_eq!(reg32(s, regs::RSS_INDIRECTION_TBL_REG + 4 * i), *w);
    }
    for (i, w) in rss::key_words(&rss::DEFAULT_KEY).iter().enumerate() {
        assert_eq!(reg32(s, regs::RSS_KEY_REG + 4 * i), *w);
    }
    // rtl_set_rx_tx_desc_registers(): ring 0 at RxDescAddr, 1.. at RDSAR.
    let addr = |off| u64::from(reg32(s, off)) | (u64::from(reg32(s, off + 4)) << 32);
    assert_eq!(addr(regs::RX_DESC_ADDR_LOW.offset), l.rx[0].bus_addr().0);
    for (q, ring) in l.rx.iter().enumerate().skip(1) {
        assert_eq!(addr(rss::rdsar(q as u32)), ring.bus_addr().0, "ring {q}");
    }
    // rtl8125_set_rx_q_num(), RTL_DESC_TYPE_RSS, rtl8169_hw_enable_vec_mapping()
    let qnum = s.with_device(|m, _| m.reg(regs::Q_NUM_CTRL_8125.offset, Width::W16)) as u16;
    assert_eq!(qnum & regs::RTL_RX_Q_NUM_MASK, 2 << 2);
    let dt = s.with_device(|m, _| m.reg(regs::RTL_DESC_TYPE_CTRL.offset, Width::W8)) as u8;
    assert_eq!(dt & regs::RTL_DESC_TYPE_RSS, regs::RTL_DESC_TYPE_RSS);
    let cfg0 = s.with_device(|m, _| m.reg(regs::INT_CFG0_8125.offset, Width::W8)) as u8;
    assert!(regs::IntCfg0(cfg0).is_set(regs::IntCfg0::ENABLE));
    // rtl_set_irq_mask() through IMR_SET_VEC_MAP_REG.
    let mask = IntrStatus(0)
        .with(IntrStatus::LINK_CHG_8125, 1)
        .with(IntrStatus::TOK_Q0, 1)
        .0
        | 0xf;
    assert_eq!(l.ctrl.irq_mask().0, mask);
    assert_eq!(s.with_device(|m, _| m.imr()), mask);
}

#[test]
fn frames_land_on_the_ring_the_table_names() {
    let mut l = live_rss(32, 4);
    let irq = l.ctrl.irq_handle();
    let mut per_ring = [0u32; 4];
    for i in 0..64u16 {
        let (sport, dport) = (1024 + i * 7, 80 + i);
        let f = ip_frame(6, sport, dport, i as u8);
        let (hash, ring) = expected(sport, dport, 4);
        l.inject(&f);
        // The ring's vector, and only it.
        assert_eq!(l.sim.asserted_vectors(), [ring as u16]);
        assert_eq!(
            irq.take_vector(ring as u32),
            Some(VectorRole::Rx(ring as u32))
        );
        assert_eq!(l.sim.asserted_vectors(), Vec::<u16>::new());
        for (q, rx) in l.rx.iter_mut().enumerate() {
            if q != ring {
                assert_eq!(rx.receive(&l.sim), None, "frame {i} also on ring {q}");
            }
        }
        let r = l.rx[ring].receive(&l.sim).expect("on the table's ring");
        assert_eq!(
            r.rss_hash,
            Some(RxHash {
                value: hash,
                kind: HashType::L4
            })
        );
        let RxVerdict::Deliver { len, .. } = r.verdict else {
            panic!("{:?}", r.verdict)
        };
        assert_eq!(l.payload_of(ring, r.slot, f.len()), f);
        assert_eq!(usize::from(len), f.len());
        let addr = l.rx[ring].addr_at(r.slot);
        l.rx[ring].post(&l.sim, r.slot, addr);
        irq.enable_vector(ring as u32);
        per_ring[ring] += 1;
    }
    assert!(per_ring.iter().all(|&n| n > 0), "{per_ring:?}");
    // UDP hashes on the 4-tuple too (RSS_CTRL_UDP_IPV4_SUPP).
    let (hash, ring) = expected(5353, 53, 4);
    l.inject(&ip_frame(17, 5353, 53, 0));
    let r = l.rx[ring].receive(&l.sim).expect("udp");
    assert_eq!(
        r.rss_hash.map(|h| (h.value, h.kind)),
        Some((hash, HashType::L4))
    );
    // Not IP: unhashed, ring 0.
    l.inject(&test_frame(200));
    let r = l.rx[0].receive(&l.sim).expect("non-IP on ring 0");
    assert_eq!(r.rss_hash, None);
    assert_eq!(
        r.verdict,
        RxVerdict::Deliver {
            len: 200,
            checksum: r8169::wire::RxChecksum::None
        }
    );
}

#[test]
fn tx_and_link_have_their_own_vectors() {
    let mut l = live_rss(32, 2);
    let irq = l.ctrl.irq_handle();
    let (_b, h) = transmit(&l.sim, &mut l.tx, &test_frame(100), TxOpts::default());
    l.sim.tick();
    assert_eq!(l.sim.asserted_vectors(), [rss::TX_VECTOR as u16]);
    assert_eq!(irq.take_vector(rss::TX_VECTOR), Some(VectorRole::Tx));
    assert!(l.tx.reclaim(&l.sim, &h));
    irq.enable_vector(rss::TX_VECTOR);
    // A vector Linux requests no handler on: nothing written.
    let before = l.sim.records().len();
    assert_eq!(irq.take_vector(5), None);
    assert_eq!(l.sim.records().len(), before);
    // Link: acknowledged, never masked (rtl8169_interrupt_other()).
    let up = wait_link(&l.sim, &mut l.ctrl).expect("link");
    assert!(matches!(up, r8169::LinkEvent::Up { .. }), "{up:?}");
    assert_eq!(irq.take_vector(rss::LINK_VECTOR), Some(VectorRole::Link));
    l.sim.with_device(|m, _| m.set_link(false));
    l.sim.tick();
    assert_eq!(l.sim.asserted_vectors(), [rss::LINK_VECTOR as u16]);
    assert_eq!(irq.take_vector(rss::LINK_VECTOR), Some(VectorRole::Link));
    assert_eq!(l.sim.asserted_vectors(), Vec::<u16>::new());
    assert_ne!(
        l.sim.with_device(|m, _| m.imr()) & (1 << rss::LINK_VECTOR),
        0
    );
}

/// Regression for the address shadow: the RSS write-back overwrites each
/// used descriptor's address with `rss_info`/`rss_result`, so
/// `rtl_reset_work()` must re-post from `rx_buf_dma_addr[]`. After
/// `recover`, frames land in the caller's buffers again, on every ring.
#[test]
fn recover_reposts_the_shadowed_addresses() {
    let mut l = live_rss(32, 4);
    // Use (and so overwrite) descriptors on every ring, without reposting
    // some of them.
    for i in 0..32u16 {
        l.inject(&ip_frame(6, 2000 + i, 443, 0));
    }
    for (q, rx) in l.rx.iter_mut().enumerate() {
        while let Some(r) = rx.receive(&l.sim) {
            assert!(r.rss_hash.is_some(), "ring {q}");
        }
    }
    l.sim
        .run(
            l.ctrl
                .recover(&l.sim, &l.pci, None, &mut l.tx, &mut l.rx[..]),
        )
        .expect("recover");
    for q in 0..4 {
        assert_eq!(l.rx[q].cur(), Slot(0));
        assert_eq!(l.sim.with_device(|m, _| m.rx_index_of(q)), 0);
    }
    for i in 0..32u16 {
        let (sport, dport) = (3000 + i, 22);
        let f = ip_frame(6, sport, dport, 0x40 + i as u8);
        let (_, ring) = expected(sport, dport, 4);
        l.inject(&f);
        let r = l.rx[ring].receive(&l.sim).expect("after recover");
        assert_eq!(
            l.payload_of(ring, r.slot, f.len()),
            f,
            "frame {i}, ring {ring}"
        );
        let addr = l.rx[ring].addr_at(r.slot);
        l.rx[ring].post(&l.sim, r.slot, addr);
    }
}

#[test]
fn up_takes_exactly_the_configured_rings() {
    let (pci, c) = config(32, 4);
    let (sim, mut ctrl) = world_with(model(Chip::Rtl8127a), c);
    bring_up(&sim, &mut ctrl);
    let (mut tx, rx) = rings(&sim, &ctrl, RING);
    let mut one = [rx];
    let before = sim.records().len();
    let r = sim.run(ctrl.up(&sim, &pci, None, &mut tx, &mut one[..]));
    assert_eq!(
        r,
        Err(Error::Invalid(Invalid::RxRings { have: 1, need: 4 }))
    );
    assert_eq!(sim.records().len(), before, "nothing touched");
    // One vector: no RSS, the default layout, the 32-bit interrupt registers.
    let mut l = live_rss(1, 8);
    assert_eq!(l.rx.len(), 1);
    assert_eq!(reg32(&l.sim, regs::RSS_CTRL_8125.offset), 0);
    l.inject(&ip_frame(6, 1, 2, 0));
    let r = l.rx[0].receive(&l.sim).expect("default layout");
    assert_eq!(r.rss_hash, None);
    assert_eq!(l.sim.asserted_vectors(), [0]);
}
