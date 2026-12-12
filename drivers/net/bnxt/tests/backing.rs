//! The P5/P7 backing store against the model: what Linux's
//! `bnxt_alloc_ctx_mem()` sizes, the legacy QCAPS/CFG on Thor and the
//! per-type V2 exchange on Thor 2, the RoCE contexts, the firmware's
//! refusal to allocate rings without it, an arena that is missing or too
//! small, the legacy request length, failures, and the arena given back.
//! Plus property tests of the pure sizing against a literal transcription
//! of Linux's level logic.

mod common;

use bnxt::ctrl::{Config, FwCap, State};
use bnxt::ctx::{CtxKind, MAX_CTX_PAGES, MAX_CTX_TOTAL_PAGES, PlanInput, Shape, entries_for, plan};
use bnxt::wire::HwrmErr;
use bnxt::wire::bs::{CtxCaps, cfg_enables};
use bnxt::wire::hwrm::req_type as rt;
use bnxt::{Controller, Error, Fault, Invalid, Nq};
use bnxt_model::{BnxtModel, Fault as MFault, ModelConfig};
use common::*;
use hw::Kind;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

fn count(sim: &S, req: u16) -> usize {
    sim.with_device(|m: &mut BnxtModel, _| m.commands().iter().filter(|&&c| c == req).count())
}

#[test]
fn thor_sizes_and_configures_the_backing_store_before_any_ring() {
    let (sim, mut ctrl) = world(ModelConfig {
        loopback: true,
        ..chip(P5)
    });
    bring_up(&sim, &mut ctrl);
    let p = ctrl.detected().backing_store.expect("planned");
    // The model: 16 L2 QPs + 2 QP1, 16 SRQs, 32 CQs, 8 VNICs + 8 ring
    // tables, 32 statistics contexts, TQM 16-byte entries in [32, 1024]
    // by 8, one fast-path TQM ring per CoS queue (8).
    assert_eq!(p.get(CtxKind::Qp).entries, 18);
    assert_eq!(p.get(CtxKind::Srq).entries, 16);
    assert_eq!(p.get(CtxKind::Cq).entries, 32);
    assert_eq!(p.get(CtxKind::Vnic).entries, 16);
    assert_eq!(p.get(CtxKind::Stat).entries, 32);
    assert_eq!(p.get(CtxKind::Stqm).entries, 64);
    assert_eq!(p.get(CtxKind::Ftqm).entries, 32);
    assert_eq!(p.get(CtxKind::Ftqm).caps.instances(), 8);
    assert_eq!(p.get(CtxKind::Qp).shape.depth, 1);
    assert_eq!(p.get(CtxKind::Stqm).shape.depth, 2);
    assert!(!p.get(CtxKind::Mrav).used);
    assert_eq!(p.enables, cfg_enables::DFLT | (0x1ff << 5));
    sim.with_device(|m, _| {
        assert!(m.backing_store_configured());
        assert_eq!(m.backing_store_pages() as u64, p.pages);
        assert_eq!(m.bad_requests(), 0);
    });
    // Rings, statistics and VNICs come after, and traffic flows.
    let mut eth = open_eth(&sim, &mut ctrl, false);
    let mac = ctrl.detected().mac().octets();
    let data = frame(mac, 300, 9);
    let (_b, seg) = tx_buf(&sim, &data);
    eth.tx
        .transmit(&sim, &[seg], bnxt::TxFlags::default())
        .unwrap();
    sim.tick();
    let r = eth.rx.receive(&sim).unwrap().unwrap();
    assert_eq!(
        read_back(&eth.bufs[usize::from(r.slot)], usize::from(r.len)),
        data
    );
    assert_eq!(sim.with_device(|m, _| m.bad_requests()), 0);
}

#[test]
fn thor2_goes_per_type_and_instance_with_v2() {
    let (sim, mut ctrl) = world(ModelConfig {
        loopback: true,
        ..chip(P7)
    });
    bring_up(&sim, &mut ctrl);
    assert!(ctrl.detected().fw_cap.contains(FwCap::BACKING_STORE_V2));
    // Types 0..6 and the firmware trace type the driver does not configure.
    assert_eq!(count(&sim, rt::FUNC_BACKING_STORE_QCAPS_V2), 8);
    assert_eq!(count(&sim, rt::FUNC_BACKING_STORE_QCAPS), 0);
    // Six types, then eight fast-path TQM instances; the last says done.
    assert_eq!(count(&sim, rt::FUNC_BACKING_STORE_CFG_V2), 6 + 8);
    assert_eq!(count(&sim, rt::FUNC_BACKING_STORE_CFG), 0);
    let p = ctrl.detected().backing_store.unwrap();
    sim.with_device(|m, _| {
        assert!(m.backing_store_configured());
        assert_eq!(m.backing_store_cfgs(), 14);
        assert_eq!(m.backing_store_pages() as u64, p.pages);
        assert_eq!(m.bad_requests(), 0);
    });
    let eth = open_eth(&sim, &mut ctrl, true);
    eth.close(&sim, &mut ctrl);
    sim.run(ctrl.close(&sim)).unwrap();
    // Enabled again after close: configured again, accepted again.
    bring_up(&sim, &mut ctrl);
    assert_eq!(sim.with_device(|m, _| m.backing_store_cfgs()), 28);
    assert_eq!(sim.with_device(|m, _| m.bad_requests()), 0);
}

#[test]
fn roce_firmware_gets_its_contexts_unless_the_config_says_not() {
    for chip_num in [P5, P7] {
        let (sim, mut ctrl) = world(ModelConfig {
            roce: true,
            ..chip(chip_num)
        });
        bring_up(&sim, &mut ctrl);
        let p = ctrl.detected().backing_store.unwrap();
        // 128 - 16 - 2 = 110 extra QPs; two-level tables for QP, SRQ, CQ.
        assert_eq!(p.get(CtxKind::Qp).entries, 128);
        assert_eq!(p.get(CtxKind::Qp).shape.depth, 2);
        assert_eq!(p.get(CtxKind::Srq).shape.depth, 2);
        assert_eq!(p.get(CtxKind::Mrav).entries, 256);
        assert_eq!(p.get(CtxKind::Tim).entries, 64);
        assert!(p.enables & (cfg_enables::MRAV | cfg_enables::TIM) != 0);
        sim.with_device(|m, _| {
            assert!(m.backing_store_configured(), "{chip_num:#x}");
            assert_eq!(m.backing_store_pages() as u64, p.pages);
            assert_eq!(m.bad_requests(), 0);
        });
        let (sim, mut ctrl) = world_with(
            ModelConfig {
                roce: true,
                ..chip(chip_num)
            },
            Config {
                roce_contexts: false,
                ..config()
            },
        );
        bring_up(&sim, &mut ctrl);
        let p = ctrl.detected().backing_store.unwrap();
        assert_eq!(p.get(CtxKind::Qp).entries, 18);
        assert!(!p.get(CtxKind::Mrav).used);
        assert!(sim.with_device(|m, _| m.backing_store_configured()));
    }
}

#[test]
fn the_firmware_refuses_rings_without_a_backing_store() {
    // An interface older than 1.9.2: Linux (and the driver) skip the
    // backing store, and Thor has nowhere to put a ring's context.
    let (sim, mut ctrl) = world(ModelConfig {
        intf: (1, 9, 1),
        ..chip(P5)
    });
    bring_up(&sim, &mut ctrl);
    assert!(ctrl.detected().backing_store.is_none());
    assert_eq!(count(&sim, rt::FUNC_BACKING_STORE_QCAPS), 0);
    let mut ev = Nq::new(sim.alloc(Nq::<B1, D>::bytes(6), 4096), bar1(&sim), 6).unwrap();
    let e = sim.run(ctrl.alloc_nq(&sim, &mut ev, 0)).unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::Hwrm {
            req_type: rt::RING_ALLOC,
            code: HwrmErr::RESOURCE_ALLOC_ERROR
        })
    );
    let stats = sim.alloc(512, 64);
    let e = sim
        .run(ctrl.alloc_stat_ctx(&sim, hw::DmaBuffer::bus_addr(&stats), 512))
        .unwrap_err();
    assert_eq!(e.kind(), Kind::Device);
    assert_eq!(sim.with_device(|m, _| m.bad_requests()), 2);
}

#[test]
fn a_legacy_qcaps_the_firmware_fails_is_skipped_as_linux_does() {
    let (sim, mut ctrl) = world(chip(P5));
    sim.with_device(|m, _| {
        m.inject(MFault::Fail {
            req_type: rt::FUNC_BACKING_STORE_QCAPS,
            code: 0x2,
        });
    });
    bring_up(&sim, &mut ctrl);
    assert!(ctrl.detected().backing_store.is_none());
    assert_eq!(count(&sim, rt::FUNC_BACKING_STORE_CFG), 0);
    assert!(
        sim.events().iter().any(|e| e.contains("0x192")),
        "{:?}",
        sim.events()
    );
}

#[test]
fn chips_before_thor_send_no_backing_store() {
    for chip_num in [P3, P4] {
        let (sim, mut ctrl) = world(chip(chip_num));
        bring_up(&sim, &mut ctrl);
        assert!(ctrl.detected().backing_store.is_none());
        assert_eq!(count(&sim, rt::FUNC_BACKING_STORE_CFG), 0);
        assert_eq!(sim.with_device(|m, _| m.bad_requests()), 0);
    }
}

#[test]
fn a_missing_or_short_arena_fails_enable_and_a_bigger_one_succeeds() {
    let sim = Sim::new(BnxtModel::new(chip(P5)), DMA_BASE);
    let mut ctrl: Ctrl =
        Controller::new(sim.mmio(), sim.alloc(bnxt::hwrm::DMA_BYTES, 4096), config()).unwrap();
    let e = sim.run(ctrl.enable(&sim)).unwrap_err();
    assert_eq!(e, Error::Invalid(Invalid::NoContextMemory));
    assert_eq!(ctrl.state(), State::New);
    assert!(
        ctrl.set_context_memory(sim.alloc(8 * 4096, 4096))
            .unwrap()
            .is_none()
    );
    let e = sim.run(ctrl.enable(&sim)).unwrap_err();
    let need = ctrl.detected().backing_store.unwrap().bytes() as usize;
    assert_eq!(
        e,
        Error::Invalid(Invalid::BufferTooSmall {
            need,
            have: 8 * 4096
        })
    );
    // The plan says how much; give that.
    let old = ctrl.set_context_memory(sim.alloc(need, 4096)).unwrap();
    assert_eq!(old.map(|b| hw::DmaBuffer::len(&b)), Some(8 * 4096));
    bring_up(&sim, &mut ctrl);
    assert!(sim.with_device(|m, _| m.backing_store_configured()));
    assert!(matches!(
        ctrl.set_context_memory(sim.alloc(need, 4096)),
        Err(Error::Invalid(Invalid::NotReady { .. }))
    ));
    sim.run(ctrl.close(&sim)).unwrap();
    let (_, _, arena) = ctrl.into_parts();
    assert_eq!(arena.map(|b| hw::DmaBuffer::len(&b)), Some(need));
}

#[test]
fn a_misaligned_arena_is_refused() {
    let sim = Sim::new(BnxtModel::new(chip(P5)), DMA_BASE);
    let mut ctrl: Ctrl =
        Controller::new(sim.mmio(), sim.alloc(bnxt::hwrm::DMA_BYTES, 4096), config()).unwrap();
    let _pad = sim.alloc(64, 64);
    let odd = sim.alloc(16 * 4096, 64);
    if !hw::DmaBuffer::bus_addr(&odd).is_aligned(4096) {
        assert!(matches!(
            ctrl.set_context_memory(odd),
            Err(Error::Invalid(Invalid::BufferMisaligned { align: 4096 }))
        ));
    }
}

#[test]
fn a_short_extended_request_length_sends_the_legacy_cfg() {
    let (sim, mut ctrl) = world(ModelConfig {
        max_ext_req_len: 256,
        ..chip(P5)
    });
    bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.geometry().max_ext_req_len, 256);
    assert!(sim.with_device(|m, _| m.backing_store_configured()));
    // The short request through the window carries the 256-byte size.
    let t = sim.trace();
    let sized = sim::trace::writes(&t, 0x4)
        .into_iter()
        .filter(|(_, v)| *v >> 16 == 256)
        .count();
    assert!(sized >= 1);
    assert_eq!(sim.with_device(|m, _| m.bad_requests()), 0);
}

#[test]
fn a_failed_or_silent_cfg_fails_enable() {
    let (sim, mut ctrl) = world(chip(P5));
    sim.with_device(|m, _| {
        m.inject(MFault::Fail {
            req_type: rt::FUNC_BACKING_STORE_CFG,
            code: 0x4,
        });
    });
    let e = sim.run(ctrl.enable(&sim)).unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::Hwrm {
            req_type: rt::FUNC_BACKING_STORE_CFG,
            code: HwrmErr::RESOURCE_ALLOC_ERROR
        })
    );
    assert_eq!(ctrl.state(), State::New);
    let (sim, mut ctrl) = world_with(chip(P7), fast());
    sim.with_device(|m, _| {
        m.inject(MFault::Silent {
            req_type: rt::FUNC_BACKING_STORE_CFG_V2,
        });
    });
    let e = sim.run(ctrl.enable(&sim)).unwrap_err();
    assert_eq!(e.kind(), Kind::Timeout);
    // The channel recovers; the next enable configures it all.
    bring_up(&sim, &mut ctrl);
    assert!(sim.with_device(|m, _| m.backing_store_configured()));
}

#[test]
fn a_firmware_reset_forgets_the_backing_store_and_recovery_restores_it() {
    let (sim, mut ctrl) = world_with(chip(P7), fast());
    bring_up(&sim, &mut ctrl);
    sim.with_device(BnxtModel::reset_firmware);
    assert!(!sim.with_device(|m, _| m.backing_store_configured()));
    sim.run(ctrl.recover(
        &sim,
        true,
        core::time::Duration::ZERO,
        core::time::Duration::from_secs(5),
    ))
    .unwrap();
    bring_up(&sim, &mut ctrl);
    assert!(sim.with_device(|m, _| m.backing_store_configured()));
    let eth = open_eth(&sim, &mut ctrl, false);
    eth.close(&sim, &mut ctrl);
    assert_eq!(sim.with_device(|m, _| m.bad_requests()), 0);
}

// ---------------------------------------------------------------------
// Pure sizing against Linux's code, transcribed
// ---------------------------------------------------------------------

/// `bnxt_alloc_ctx_pg_tbls()` as written: (depth, nr_pages, tables).
fn linux_levels(mem_size: u64, depth: u8) -> Option<(u8, u32, u32)> {
    if mem_size == 0 {
        return None;
    }
    let nr_pages = mem_size.div_ceil(4096);
    if nr_pages > u64::from(MAX_CTX_TOTAL_PAGES) {
        return None;
    }
    let nr_pages = nr_pages as u32;
    if nr_pages > MAX_CTX_PAGES || depth > 1 {
        let nr_tbls = nr_pages.div_ceil(MAX_CTX_PAGES);
        Some((2, nr_pages, nr_tbls))
    } else {
        let mut d = 0;
        if nr_pages > 1 || depth != 0 {
            d = 1;
        }
        Some((d, nr_pages, 0))
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(512))]

    #[test]
    fn shapes_match_linux(mem in 0u64..(1u64 << 31), depth in 0u8..3) {
        let s = Shape::of(mem, depth);
        prop_assert_eq!(s.map(|s| (s.depth, s.data_pages, s.tables)), linux_levels(mem, depth));
        if let Some(s) = s {
            prop_assert!(u64::from(s.data_pages) * 4096 >= mem);
            prop_assert!(u64::from(s.top_entries()) <= u64::from(MAX_CTX_PAGES));
        }
    }

    #[test]
    fn entries_are_rounded_and_clamped(
        want in any::<u32>(), mult in 0u8..17, min in 0u32..4096, span in 0u32..65536,
    ) {
        let c = CtxCaps { entry_multiple: mult, min_entries: min, max_entries: min + span, entry_size: 16, ..CtxCaps::default() };
        let e = entries_for(&c, want);
        prop_assert!(e >= min && e <= min + span);
        if mult > 0 && e != min && e != min + span {
            prop_assert_eq!(e % u32::from(mult), 0);
            prop_assert!(e >= want);
        }
    }

    #[test]
    fn plans_fit_their_pages(
        l2 in 0u32..2048, qp1 in 0u32..64, qp_max in 0u32..100_000, es in 1u16..1024,
        fp in 1u32..9, rdma in any::<bool>(), lmt in any::<bool>(),
    ) {
        let base = CtxCaps { valid: true, entry_size: es, max_entries: qp_max.max(1), init_offset: 0xffff, ..CtxCaps::default() };
        let mut t = [base; 9];
        t[0].split = [l2, qp1, 0, 0];
        t[1].split = [l2, 0, 0, 0];
        t[2].split = [l2 * 2, 0, 0, 0];
        t[3].split = [l2 / 4, 0, 0, 0];
        t[5].entry_multiple = 8;
        t[5].min_entries = 32;
        t[6] = CtxCaps { instance_bmap: (1 << fp) - 1, ..t[5] };
        let p = plan(&t, PlanInput { rdma, sw_res_lmt: lmt }).unwrap();
        let mut pages = 0u64;
        for k in CtxKind::ALL {
            let pl = p.get(k);
            if !pl.used { continue; }
            prop_assert!(pl.entries <= pl.caps.max_entries);
            prop_assert!(u64::from(pl.shape.data_pages) * 4096 >= u64::from(pl.entries) * u64::from(es));
            prop_assert_eq!(p.first_page(k, 0), pages);
            pages += pl.pages();
        }
        prop_assert_eq!(pages, p.pages);
        prop_assert_eq!(p.get(CtxKind::Mrav).used, rdma);
        prop_assert_eq!(p.enables & cfg_enables::DFLT, cfg_enables::DFLT);
        prop_assert_eq!((p.enables >> 5) & 0x1ff, (1u32 << (fp + 1)) - 1);
    }
}
