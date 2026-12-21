//! Integrated CQHCI, SDCC, eMMC and optional ICE. Data goes through
//! memory fetches from the driver's descriptor rings.
#[path = "common/msm.rs"]
mod common;

use common::*;
use core::time::Duration;
use hw::{Bound, BusAddr, DmaBuffer, Window, time::us};
use probe::{
    audit,
    fault::{Faulty, Removal},
};
use qcom_ice as ice;
use sdhci::{
    Controller, Error, Fault, Invalid, Segment, Unsupported, Wait,
    card::{
        erase::{Method, Progress},
        mmc,
        partition::{Area, Transfer},
        pm::{Mode, Power, Resume},
    },
    cqhci::{Config, Flags, Layout, Queue, Request, State, regs as r},
    msm::{Action, LowSpeed, Resources},
    regs as hc,
    wire::Direction,
};
use sdhci_model::{
    CardConfig, MsmModel,
    cqhci::Fault as Failure,
    msm::{CQ, ICE},
};
use sim::{DMA_BASE, SimMmio};

type M = SimMmio<MsmModel>;
type Q<R> = Queue<M, D, R, Window<M>>;

fn config() -> Config {
    let mut cfg = Config::LINUX;
    cfg.per_tag = 8;
    let bound = Bound::new(us(100), us(10));
    cfg.timeouts.task = bound;
    cfg.timeouts.halt = bound;
    cfg.timeouts.clear = bound;
    cfg
}

fn new_queue(dma64: bool, crypto: bool, depth: u8, per_tag: u8) -> (S, Q<impl Resources>) {
    let mut card = CardConfig::hs400(512, true);
    card.mmc_cmdq_depth = depth;
    card.mmc_rpmb_mult = 1;
    card.mmc_boot_mult = 1;
    let mut model = card_model(card);
    model.ice = crypto.then(qcom_ice_model::ModelConfig::default);
    let mut cfg = emmc();
    cfg.dma32 = !dma64;
    let (sim, mut host) = world(model, cfg);
    let mut scratch = sim.alloc(512, 512);
    let card = sim.run(mmc::attach(&mut host, &sim, &mut scratch)).unwrap();
    assert_eq!(host.info().dma64, dma64);
    let layout = Layout::new(dma64, crypto, per_tag);
    let table = sim.alloc(layout.bytes(), 1024);
    let map = |base| Window::new(sim.mmio(), base);
    let ice = crypto.then(|| ice::Engine::new(map(ICE), ice::Config::LINUX));
    let queue = Queue::new(
        host,
        card,
        map(CQ),
        table,
        ice,
        Config {
            per_tag,
            ..config()
        },
    );
    (sim, queue)
}

fn ready(crypto: bool) -> (S, Q<impl Resources>) {
    let (sim, mut q) = new_queue(true, crypto, 32, 8);
    sim.run(q.start(&sim)).unwrap();
    (sim, q)
}

fn inject(s: &S, f: Failure) {
    s.with_device(|m, _| m.queue_mut().inject(f));
}
fn clear(s: &S) {
    s.with_device(|m, _| m.clear_faults());
}

fn roundtrip(dma64: bool, crypto: bool) {
    let (s, mut q) = new_queue(dma64, crypto, 32, 8);
    assert_eq!(q.state(), State::Disabled);
    s.run(q.start(&s)).unwrap();
    assert_eq!(q.state(), State::Running);
    assert_eq!(q.depth(), 31);
    let layout = q.layout();
    let mut writes = s.alloc(8192, 512);
    let data: Vec<u8> = (0..8192u32).map(|i| (i ^ (i >> 4)) as u8).collect();
    writes.write_bytes(0, &data);
    writes.sync_for_device(0, writes.len());
    let base = writes.bus_addr().0;
    let reads = s.alloc(8192, 512);
    let mut mask = 0;
    for (tag, block) in [(30, 0), (1, 8)] {
        let at = base + u64::from(block) * 512;
        let segments = [
            Segment::new(BusAddr(at), 512),
            Segment::new(BusAddr(at + 512), 3584),
        ];
        let mut req = Request::new(tag, block + 5, 8, Direction::Write, &segments);
        req.flags = Flags::BARRIER | Flags::PRIORITY;
        if crypto {
            req.crypto = Some(ice::Context {
                slot: 7,
                data_unit: 4096,
                dun: 0xabcd_ef89 + u64::from(block),
            });
        }
        q.issue(&s, &req).unwrap();
        assert_eq!(q.issue(&s, &req), Err(Invalid::Busy.into()));
        mask |= 1 << tag;
    }
    q.flush(&s).unwrap();
    assert_eq!(q.status(&s), Err(Invalid::Busy.into()));
    mask |= 1 << 31;
    assert_eq!(q.active(), mask);
    assert_eq!(s.run(q.halt(&s)), Err(Invalid::Busy.into()));
    assert_eq!(s.run(q.stop(&s)), Err(Invalid::Busy.into()));
    let irq = q.irq_handle();
    s.tick();
    let snapshot = irq.take_irq().unwrap();
    assert_eq!(snapshot.completed, mask);
    assert_eq!(snapshot.status, r::TCC);
    assert_eq!(snapshot.host, 1 << 14);
    let done = q.on_irq(&s, Ok(snapshot)).unwrap();
    assert_eq!(done.tags, mask);
    assert!(done.response.is_some());
    assert_eq!(q.poll(&s).unwrap().tags, 0);
    assert_eq!(q.active(), 0);
    let seg = [Segment::new(reads.bus_addr(), 8192)];
    let mut req = Request::new(30, 5, 16, Direction::Read, &seg);
    if crypto {
        req.crypto = Some(ice::Context {
            slot: 7,
            data_unit: 4096,
            dun: 0xabcd_ef89,
        });
    }
    q.issue(&s, &req).unwrap();
    q.status(&s).unwrap();
    let done = s.run(q.wait(&s)).unwrap();
    assert_eq!(done.tags, (1 << 31) | (1 << 30));
    assert_eq!(done.response.unwrap() & 0x1f00, 0x900);
    reads.sync_for_cpu(0, reads.len());
    let mut got = vec![0; reads.len()];
    reads.read_bytes(0, &mut got);
    assert_eq!(got, data);
    s.with_device(|m, _| {
        let c = m.queue();
        assert_eq!(c.slots(), if crypto { 16 } else { 0 });
        assert_eq!(c.word(r::VENDOR_CFG1), 3 << 13);
        assert_eq!(c.word(r::TDBR), 0);
        assert_eq!(c.word(r::TCN), 0);
        let tasks = c.tasks();
        assert_eq!(tasks.len(), 5);
        assert_eq!(tasks[0].control, 0x0008_602f);
        assert_eq!(tasks[0].argument, 5);
        assert_eq!(tasks[0].crypto, if crypto { 0x8007_abcd_ef89 } else { 0 });
        assert_eq!(tasks[2].control, 0x0186_402f);
        assert_eq!(tasks[2].argument, 0x0320_0101);
        assert_eq!(tasks[2].crypto, 0);
        assert_eq!(tasks[3].control, 0x0010_102f);
        assert_eq!(tasks[4].control, 0x014d_402f);
    });
    s.run(q.halt(&s)).unwrap();
    assert_eq!(q.state(), State::Halted);
    assert_eq!(q.status(&s), Err(Invalid::QueueState.into()));
    s.run(q.resume(&s)).unwrap();
    s.run(q.stop(&s)).unwrap();
    s.run(q.stop(&s)).unwrap();
    assert_eq!(q.state(), State::Disabled);
    let mut parts = q.into_parts().ok().unwrap();
    assert_eq!(parts.table.len(), layout.bytes());
    s.with_device(|m, _| {
        assert_eq!(m.queue().word(r::CFG) & r::ENABLE, 0);
        assert_eq!(m.host().card().unwrap().ext_csd()[15], 0);
        assert_eq!(m.queue().slots(), 0);
        if crypto {
            assert_eq!(m.actions().last().unwrap().1, Action::Ice(None));
            assert_eq!(m.ice().unwrap().mask(), u32::MAX);
        }
    });
    round_trip(&s, &mut parts.host, &parts.card);
    s.run(parts.host.remove_host(&s)).unwrap();
    let t = s.records();
    assert_eq!(audit::fences(&t, hc::SDHCI).collect::<Vec<_>>(), []);
    assert_eq!(audit::sync(&t, hc::SDHCI).collect::<Vec<_>>(), []);
}

#[test]
fn data_direct_irq_dma_and_legacy_restoration() {
    for dma64 in [false, true] {
        for crypto in [false, true] {
            roundtrip(dma64, crypto);
        }
    }
}

#[test]
fn all_ones_notification_can_retire_the_whole_list() {
    let (s, mut q) = ready(false);
    let buf = s.alloc(512, 512);
    let seg = [Segment::new(buf.bus_addr(), 512)];
    for tag in 0..31 {
        q.issue(
            &s,
            &Request::new(tag, u32::from(tag), 1, Direction::Read, &seg),
        )
        .unwrap();
    }
    q.status(&s).unwrap();
    assert_eq!(q.active(), u32::MAX);
    assert_eq!(s.run(q.wait(&s)).unwrap().tags, u32::MAX);
    assert_eq!(q.active(), 0);
    s.run(q.stop(&s)).unwrap();
}

#[test]
fn invalid_requests_never_publish_or_modify_active_tags() {
    let (s, mut q) = new_queue(false, false, 7, 1);
    s.run(q.start(&s)).unwrap();
    assert_eq!(q.depth(), 7);
    let buf = s.alloc(1024, 512);
    let split = [Segment::new(buf.bus_addr(), 512); 2];
    let mut req = Request::new(7, 1, 2, Direction::Read, &split);
    assert_eq!(q.issue(&s, &req), Err(Invalid::QueueTag(7).into()));
    req.tag = 6;
    req.flags = Flags::RELIABLE;
    assert_eq!(q.issue(&s, &req), Err(Invalid::QueueFlags.into()));
    req.flags = Flags::NONE;
    assert_eq!(
        q.issue(&s, &req),
        Err(Invalid::BufferTooSmall { need: 16, have: 8 }.into())
    );
    req.segments = &split[..1];
    assert!(matches!(
        q.issue(&s, &req),
        Err(Error::Invalid(Invalid::SegmentsMismatch { .. }))
    ));
    req.blocks = 1;
    req.lba = 512;
    assert_eq!(q.issue(&s, &req), Err(Invalid::Address.into()));
    req.lba = 0;
    let high = [Segment::new(BusAddr(0xffff_ff00), 512)];
    req.segments = &high;
    assert_eq!(q.issue(&s, &req), Err(Invalid::DmaRange.into()));
    req.crypto = Some(ice::Context {
        slot: 0,
        data_unit: 512,
        dun: 0,
    });
    assert_eq!(q.issue(&s, &req), Err(Unsupported::Crypto.into()));
    assert_eq!(q.active(), 0);
    s.with_device(|m, _| assert_eq!(m.queue().word(r::TDBR), 0));
    s.run(q.stop(&s)).unwrap();
}

#[test]
fn queue_requires_a_capable_card_and_private_table() {
    for depth in [0, 2, 3] {
        let (s, mut q) = new_queue(false, false, depth, 0);
        let result = s.run(q.start(&s));
        assert_eq!(
            result,
            if depth < 3 {
                Err(Unsupported::CommandQueue.into())
            } else {
                Err(Invalid::QueueCapacity.into())
            }
        );
        assert_eq!(q.state(), State::Disabled);
        let p = q.into_parts().ok().unwrap();
        let mut q = Queue::new(p.host, p.card, p.mmio, p.table, None, config());
        if depth == 3 {
            assert!(matches!(
                s.run(q.start(&s)),
                Err(Error::Invalid(Invalid::BufferTooSmall { .. }))
            ));
        }
    }
}

#[test]
fn inline_slots_units_dun_and_irq() {
    let (s, mut q) = ready(true);
    let profile = q.profile().unwrap();
    assert_eq!(profile.slots(), 16);
    assert_eq!(profile.binding(7, 4096).unwrap().size_mask, 8);
    let b = s.alloc(1024, 512);
    let seg = [Segment::new(b.bus_addr(), 1024)];
    let mut req = Request::new(0, 1, 2, Direction::Read, &seg);
    for (slot, data_unit, dun, why) in [
        (16, 512, 0, ice::Invalid::Slot(16)),
        (1, 4096, 0, ice::Invalid::Length(1024)),
        (1, 512, 0xffff_ffff, ice::Invalid::Dun),
    ] {
        req.crypto = Some(ice::Context {
            slot,
            data_unit,
            dun,
        });
        assert_eq!(q.issue(&s, &req), Err(Invalid::Ice(why).into()));
    }
    let irq = q.ice().unwrap().irq_handle();
    s.with_device(|m, _| m.ice_mut().unwrap().inject(qcom_ice_model::Fault::Irq(1)));
    assert_eq!(irq.take_irq().unwrap().0, 1);
    assert_eq!(irq.take_irq().unwrap().0, 0);
    s.run(q.stop(&s)).unwrap();
}

#[test]
fn partial_start_unwinds_card_and_secure_provider() {
    for fault in [Failure::Enable, Failure::Resume] {
        let (s, mut q) = new_queue(true, true, 32, 8);
        inject(&s, fault);
        match s.run(q.start(&s)) {
            Err(Error::Device(Fault::QueueConfig)) if fault == Failure::Enable => (),
            Err(Error::Timeout {
                waiting_for: Wait::QueueHalt { halted: false },
                ..
            }) if fault == Failure::Resume => (),
            result => panic!("unexpected {result:?}"),
        }
        assert_eq!(q.state(), State::Disabled);
        s.with_device(|m, _| {
            assert_eq!(m.host().card().unwrap().ext_csd()[15], 0);
            assert_eq!(m.queue().slots(), 0);
        });
        clear(&s);
        s.run(q.start(&s)).unwrap();
        s.run(q.stop(&s)).unwrap();
    }
}

#[test]
fn task_failures_freeze_until_recovery_discards_in_both_engines() {
    let (s, mut q) = ready(true);
    let b = s.alloc(1024, 512);
    let seg = [Segment::new(b.bus_addr(), 1024)];
    let mut req = Request::new(4, 1, 2, Direction::Read, &seg);
    req.crypto = Some(ice::Context {
        slot: 0,
        data_unit: 512,
        dun: 9,
    });
    for (fault, status, tag) in [
        (Failure::Response(4), r::RED, 4),
        (Failure::Response(31), r::RED, 31),
        (Failure::Crypto, r::GCE, 4),
        (Failure::Key, r::ICCE, 4),
        (Failure::Adma, r::RED, 4),
    ] {
        inject(&s, fault);
        q.issue(&s, &req).unwrap();
        q.status(&s).unwrap();
        s.tick();
        let irq = q.irq_handle().take_irq().unwrap();
        assert_eq!(irq.status & r::ERRORS, status);
        assert_eq!(irq.command_tag().or(irq.data_tag()), Some(tag));
        assert_eq!(irq.host & (1 << 25) != 0, fault == Failure::Adma);
        assert!(matches!(
            q.on_irq(&s, Ok(irq)),
            Err(Error::Device(Fault::Queue { .. }))
        ));
        assert_eq!(q.state(), State::Recovery);
        assert_eq!(q.status(&s), Err(Invalid::QueueState.into()));
        clear(&s);
        assert_eq!(s.run(q.recover(&s)).unwrap(), (1 << 31) | (1 << 4));
        assert_eq!(q.state(), State::Running);
        assert_eq!(q.active(), 0);
        q.issue(&s, &req).unwrap();
        assert_eq!(s.run(q.wait(&s)).unwrap().tags, 1 << 4);
    }
    s.with_device(|m, _| assert_eq!(m.host().card().unwrap().seen[48], 5));
    s.run(q.stop(&s)).unwrap();
}

#[test]
fn timed_out_tasks_and_failed_halts_keep_dma_owned() {
    let (s, mut q) = ready(false);
    inject(&s, Failure::Hold);
    q.status(&s).unwrap();
    assert!(matches!(
        s.run(q.wait(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::QueueTask {
                pending: 0x8000_0000
            },
            ..
        })
    ));
    inject(&s, Failure::Halt);
    assert!(matches!(
        s.run(q.recover(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::QueueHalt { halted: true },
            ..
        })
    ));
    assert_eq!(q.active(), 1 << 31);
    assert_eq!(s.run(q.stop(&s)), Err(Invalid::Busy.into()));
    let mut q = q.into_parts().err().unwrap();
    clear(&s);
    inject(&s, Failure::Clear);
    assert!(matches!(
        s.run(q.recover(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::QueueClear,
            ..
        })
    ));
    assert_eq!(q.active(), 1 << 31);
    clear(&s);
    assert_eq!(s.run(q.recover(&s)).unwrap(), 1 << 31);
    s.run(q.stop(&s)).unwrap();
}

#[test]
fn removal_revokes_slots_without_further_register_access() {
    let (s, mut q) = ready(true);
    q.status(&s).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(q.poll(&s), Err(Error::Gone));
    assert_eq!(q.state(), State::Gone);
    let mut q = q.into_parts().err().unwrap();
    s.run(q.stop(&s)).unwrap();
    assert!(q.into_parts().is_ok());
    s.with_device(|m, _| assert_eq!(m.queue().slots(), 0));
}

#[test]
fn stuck_queue_requires_a_new_attach_after_full_reset() {
    let (s, mut q) = ready(true);
    inject(&s, Failure::Hold);
    inject(&s, Failure::Halt);
    q.status(&s).unwrap();
    assert!(matches!(s.run(q.recover(&s)), Err(Error::Timeout { .. })));
    assert_eq!(s.run(q.reset_core(&s)).unwrap(), 1 << 31);
    assert_eq!(q.depth(), 0);
    assert_eq!(q.profile(), None);
    assert_eq!(q.card().sectors, 0);
    clear(&s);
    let mut p = q.into_parts().ok().unwrap();
    let mut scratch = s.alloc(512, 512);
    let card = s.run(mmc::attach(&mut p.host, &s, &mut scratch)).unwrap();
    round_trip(&s, &mut p.host, &card);
}

fn removed(k: u64) -> u64 {
    let mut model = card_model(CardConfig {
        mmc_boot_mult: 1,
        mmc_rpmb_mult: 1,
        ..CardConfig::hs400(32, true)
    });
    model.ice = Some(qcom_ice_model::ModelConfig::default());
    let s = S::new(MsmModel::new(model), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &removal);
    let result = s
        .run_within(Duration::from_secs(12), async {
            let mut host = Controller::new_msm(
                &regs,
                Some(s.alloc(512, 512)),
                MsmModel::provider(&s),
                emmc(),
            )?;
            host.add_host(&s).await?;
            let mut scratch = s.alloc(512, 512);
            let card = mmc::attach(&mut host, &s, &mut scratch).await?;
            let map = |off| Window::new(&regs, off);
            let engine = ice::Engine::new(map(ICE), ice::Config::LINUX);
            let table = s.alloc(Layout::new(true, true, 8).bytes(), 1024);
            let mut q = Queue::new(host, card, map(CQ), table, Some(engine), config());
            q.start(&s).await?;
            let seg = [Segment::new(scratch.bus_addr(), 512)];
            let mut req = Request::new(5, 1, 1, Direction::Read, &seg);
            req.crypto = Some(ice::Context {
                slot: 8,
                data_unit: 512,
                dun: 9,
            });
            q.issue(&s, &req)?;
            q.status(&s)?;
            q.wait(&s).await?;
            q.request_retune();
            q.retune_if_needed(&s, &mut scratch).await?;
            q.set_rate(&s, &mut scratch, 50_000_000, LowSpeed::Ddr52)
                .await?;
            q.erase(&s, Method::Discard, 4, 2, &mut Progress::default())
                .await?;
            let mut response = [rpmb::Frame::EMPTY];
            q.route_rpmb(
                &s,
                &mut scratch,
                &[rpmb::Frame::counter_request([0x31; 16])],
                &mut response,
            )
            .await?;
            q.transfer_partition(
                &s,
                &Transfer {
                    area: Area::Boot(1),
                    direction: Direction::Read,
                    lba: 1,
                    blocks: 1,
                    segments: &seg,
                },
            )
            .await?;
            q.halt(&s).await?;
            q.resume(&s).await?;
            inject(&s, Failure::Hold);
            q.issue(&s, &req)?;
            q.recover(&s).await?;
            q.stop(&s).await?;
            let mut p = q.into_parts().ok().unwrap();
            p.host.remove_host(&s).await
        })
        .unwrap_or_else(|| panic!("hung after access {k}"));
    match result {
        Ok(()) => assert_eq!(removal.lost_reads(), 0, "missed removal after {k}"),
        Err(Error::Gone) if k != u64::MAX => (),
        Err(e) => panic!("queue after {k} accesses: {e:?}"),
    }
    removal.accesses()
}

#[test]
fn surprise_removal_queue_and_ice() {
    let total = removed(u64::MAX);
    eprintln!("CQHCI and ICE, {total} accesses");
    assert!(total > 400);
    for k in 0..=total {
        removed(k);
    }
}

#[test]
fn queue_futures_are_send_and_bounded() {
    use core::mem::size_of_val;
    use hw::{
        NopHal,
        dma::HostDma,
        testing::{PresetMmio, ZeroMmio, assert_send},
    };
    use sdhci::card::{Card, CardKind};
    let preset = [
        (sdhci::msm::regs::MCI_VERSION.offset, 0x1000_006e),
        (hc::HOST_VERSION.offset & !3, u32::from(hc::SPEC_300) << 16),
        (hc::CAPABILITIES.offset, 0x1128_0000),
    ];
    let adma = HostDma::new(vec![0; 4096], BusAddr(0x1000));
    let host = Controller::new_msm(PresetMmio(&preset), Some(adma), |_| Ok(0), emmc()).unwrap();
    let table = HostDma::new(vec![0; 4096], BusAddr(0x2000));
    let ice = ice::Engine::new(ZeroMmio, ice::Config::LINUX);
    let mut q = Queue::new(
        host,
        Card::blank(CardKind::Mmc, 0),
        ZeroMmio,
        table,
        Some(ice),
        config(),
    );
    let h = NopHal::new();
    let mut tmp = HostDma::new(vec![0; 512], BusAddr(0x4000));
    let suspend = q.suspend_card(&h, &mut tmp, Mode::Sleep);
    assert_send(&suspend);
    let suspend_size = size_of_val(&suspend);
    drop(suspend);
    let resume = q.resume_card(&h, &mut tmp);
    assert_send(&resume);
    let resume_size = size_of_val(&resume);
    drop(resume);
    eprintln!("CQHCI card PM {suspend_size}, {resume_size}");
    assert!(suspend_size.max(resume_size) < 4096);
    let scale = q.set_rate(&h, &mut tmp, 50_000_000, LowSpeed::Ddr52);
    assert_send(&scale);
    let scale_size = size_of_val(&scale);
    drop(scale);
    let tune = q.retune_if_needed(&h, &mut tmp);
    assert_send(&tune);
    let tune_size = size_of_val(&tune);
    drop(tune);
    let mut p = Progress::default();
    let erase = q.erase(&h, Method::Trim, 1, 3, &mut p);
    assert_send(&erase);
    let erase_size = size_of_val(&erase);
    drop(erase);
    eprintln!("CQHCI maintenance sizes rate {scale_size}, retune {tune_size}, erase {erase_size}");
    assert!(scale_size.max(tune_size).max(erase_size) < 4096);
    let mut response = [rpmb::Frame::EMPTY];
    let request = [rpmb::Frame::counter_request([1; 16])];
    let rpmb = q.route_rpmb(&h, &mut tmp, &request, &mut response);
    assert_send(&rpmb);
    let rpmb_size = size_of_val(&rpmb);
    drop(rpmb);
    let t = Transfer {
        area: Area::Boot(0),
        direction: Direction::Read,
        lba: 0,
        blocks: 1,
        segments: &[],
    };
    let partition = q.transfer_partition(&h, &t);
    assert_send(&partition);
    let partition_size = size_of_val(&partition);
    drop(partition);
    eprintln!("CQHCI partition {partition_size}, RPMB {rpmb_size}");
    assert!(rpmb_size.max(partition_size) < 4096);
    let start = q.start(&h);
    assert_send(&start);
    let start_size = size_of_val(&start);
    drop(start);
    let recover = q.recover(&h);
    assert_send(&recover);
    let recovery_size = size_of_val(&recover);
    drop(recover);
    let wait = q.wait(&h);
    assert_send(&wait);
    let wait_size = size_of_val(&wait);
    eprintln!("CQHCI start {start_size}, recover {recovery_size}, wait {wait_size}");
    assert!(start_size.max(recovery_size).max(wait_size) < 16 * 1024);
}

#[test]
fn drained_maintenance_retains_ice_ownership_and_reenables_the_engine() {
    let (s, mut q) = ready(true);
    let mut scratch = s.alloc(512, 512);
    let original = q.profile().unwrap();
    let leases = |m: &MsmModel| {
        m.actions()
            .iter()
            .filter(|(_, op)| matches!(op, Action::Ice(_)))
            .count()
    };
    let initial = s.with_device(|m, _| leases(m));
    let mut progress = Progress::default();
    assert_eq!(
        s.run(q.erase(&s, Method::Trim, 500, 13, &mut progress))
            .unwrap_err(),
        Invalid::Address.into()
    );
    assert_eq!(q.state(), State::Running);
    q.status(&s).unwrap();
    q.request_retune();
    assert_eq!(
        s.run(q.retune_if_needed(&s, &mut scratch)),
        Err(Invalid::Busy.into())
    );
    assert_eq!(
        s.run(q.set_rate(&s, &mut scratch, 50_000_000, LowSpeed::Ddr52)),
        Err(Invalid::Busy.into())
    );
    assert_eq!(
        s.run(q.erase(&s, Method::Trim, 2, 4, &mut progress))
            .unwrap_err(),
        Invalid::Busy.into()
    );
    s.run(q.wait(&s)).unwrap();
    assert_eq!(s.run(q.retune_if_needed(&s, &mut scratch)), Ok(true));
    assert!(!q.retune_needed(s.now()));
    assert_eq!(
        s.run(q.set_rate(&s, &mut scratch, 50_000_000, LowSpeed::Ddr52)),
        Ok(50_000_000)
    );
    assert_eq!(q.card().timing, sdhci::Timing::MmcDdr52);
    s.run(q.erase(&s, Method::Trim, 2, 4, &mut progress))
        .unwrap();
    assert_eq!(progress.completed, 4);
    assert_eq!(
        s.run(q.set_rate(&s, &mut scratch, 200_000_000, LowSpeed::HighSpeed)),
        Ok(200_000_000)
    );
    assert!(q.card().enhanced_strobe);
    assert_eq!(q.profile(), Some(original));
    assert_eq!(q.state(), State::Running);
    let seg = [Segment::new(scratch.bus_addr(), 512)];
    let mut req = Request::new(5, 1, 1, Direction::Read, &seg);
    req.crypto = Some(ice::Context {
        slot: 3,
        data_unit: 512,
        dun: 1,
    });
    q.issue(&s, &req).unwrap();
    s.run(q.wait(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(leases(m), initial);
        assert_eq!(m.host().card().unwrap().ext_csd()[15], 1);
        assert_eq!(m.host().card().unwrap().erases().len(), 1);
        assert!(m.commands().iter().all(|cmd| cmd.valid));
    });
    s.run(q.stop(&s)).unwrap();
}
#[test]
fn crc_error_latches_tuning_across_task_recovery() {
    let (s, mut q) = ready(false);
    let mut scratch = s.alloc(512, 512);
    q.status(&s).unwrap();
    let mut snapshot = q.irq_handle().take_irq().unwrap();
    snapshot.host |= 1 << 21;
    assert!(q.on_irq(&s, Ok(snapshot)).is_err());
    assert!(q.retune_needed(s.now()));
    s.run(q.recover(&s)).unwrap();
    assert!(q.retune_needed(s.now()));
    assert_eq!(s.run(q.retune_if_needed(&s, &mut scratch)), Ok(true));
    assert!(!q.retune_needed(s.now()));
    let mut snapshot = q.irq_handle().take_irq().unwrap();
    snapshot.host |= 1 << 12;
    q.on_irq(&s, Ok(snapshot)).unwrap();
    assert!(q.retune_needed(s.now()));
}
#[test]
fn failed_maintenance_preserves_recovery_and_can_revoke() {
    let (s, mut q) = ready(true);
    let mut scratch = s.alloc(512, 512);
    s.with_device(|m, _| m.inject(sdhci_model::msm::Fault::Resource(Action::Rate(100_000_000))));
    assert_eq!(
        s.run(q.set_rate(&s, &mut scratch, 50_000_000, LowSpeed::Ddr52)),
        Err(Fault::Resource.into())
    );
    assert_eq!(q.state(), State::Recovery);
    assert!(q.profile().is_some());
    assert_eq!(q.status(&s), Err(Invalid::QueueState.into()));
    s.run(q.stop(&s)).unwrap();
    assert!(q.profile().is_none());
}

#[test]
fn rpmb_and_boot_reads_in_legacy_mode_return_to_queued_io() {
    let (s, mut q) = ready(true);
    let mut scratch = s.alloc(512, 512);
    let mut response = [rpmb::Frame::EMPTY];
    s.with_device(|m, _| {
        let target = m.host_mut().card_mut().unwrap();
        target
            .rpmb_mut()
            .unwrap()
            .set_provider(rpmb_model::fixture_tag);
        assert!(target.load_sector(1, 2, [0x4f; 512]));
    });
    let request = [rpmb::Frame::counter_request([23; 16])];
    let plan = s
        .run(q.route_rpmb(&s, &mut scratch, &request, &mut response))
        .unwrap();
    assert_eq!(
        plan.verify(&response, |f, t| rpmb_model::fixture_tag(f) == *t)
            .unwrap()
            .counter,
        Some(0)
    );
    assert_eq!(q.state(), State::Running);
    let seg = [Segment::new(scratch.bus_addr(), 512)];
    let t = Transfer {
        area: Area::Boot(0),
        direction: Direction::Read,
        lba: 2,
        blocks: 1,
        segments: &seg,
    };
    s.run(q.transfer_partition(&s, &t)).unwrap();
    scratch.sync_for_cpu(0, 512);
    let mut got = [0; 512];
    scratch.read_bytes(0, &mut got);
    assert_eq!(got, [0x4f; 512]);
    assert!(q.profile().is_some());
    q.status(&s).unwrap();
    s.run(q.wait(&s)).unwrap();
    s.with_device(|m, _| {
        let target = m.host().card().unwrap();
        assert_eq!(target.ext_csd()[179] & 7, 0);
        assert_eq!(target.ext_csd()[15], 1);
    });
    s.run(q.stop(&s)).unwrap();
    let trace = s.records();
    assert_eq!(audit::sync(&trace, hc::SDHCI).collect::<Vec<_>>(), []);
    assert_eq!(audit::fences(&trace, hc::SDHCI).collect::<Vec<_>>(), []);
}

#[test]
fn managed_ice_and_hwkm_retain_halt_and_discard_on_recovery() {
    use qcom_ice::keys::Update;
    let (s, mut q) = ready(true);
    let km = sim::Sim::new(
        qcom_hwkm_model::Model::new(qcom_hwkm_model::ModelConfig::default()),
        DMA_BASE,
    );
    let (mut master, mut keys) =
        qcom_hwkm_model::attach(&km, q.profile().unwrap(), qcom_hwkm::Config::HOLI);
    let install = || qcom_ice::keys::Update::Install {
        slot: 7,
        data_unit: 4096,
        key: qcom_hwkm::Wrapped::parse(&[0; 68]).unwrap(),
    };

    km.run(keys.start(&mut master, &km)).unwrap();
    q.invalidate_ice().unwrap();
    let context = ice::Context {
        slot: 7,
        data_unit: 4096,
        dun: 100,
    };
    let b = s.alloc(4096, 512);
    let segments = [Segment::new(b.bus_addr(), 4096)];
    let mut req = Request::new(3, 0, 8, Direction::Read, &segments);
    req.crypto = Some(context);
    let unbound = Invalid::Ice(ice::Invalid::Unbound(7));
    assert_eq!(q.issue(&s, &req), Err(unbound.into()));
    km.run(q.update_ice(&km, &mut keys, install())).unwrap();
    req.crypto = Some(ice::Context {
        data_unit: 512,
        ..context
    });
    assert_eq!(q.issue(&s, &req), Err(unbound.into()));
    req.crypto = Some(context);
    q.issue(&s, &req).unwrap();
    assert_eq!(
        km.run(q.update_ice(&km, &mut keys, Update::Evict(7))),
        Err(Invalid::Busy.into())
    );
    assert_eq!(s.run(q.wait(&s)).unwrap().tags, 1 << 3);
    s.run(q.halt(&s)).unwrap();
    s.run(q.resume(&s)).unwrap();
    q.issue(&s, &req).unwrap();
    assert_eq!(s.run(q.wait(&s)).unwrap().tags, 1 << 3);
    inject(&s, Failure::Hold);
    q.issue(&s, &req).unwrap();
    assert!(s.run(q.wait(&s)).is_err());
    clear(&s);
    assert_eq!(s.run(q.recover(&s)).unwrap(), 1 << 3);
    assert_eq!(q.issue(&s, &req), Err(unbound.into()));
    km.run(q.update_ice(&km, &mut keys, install())).unwrap();
    assert!(keys.live(7));
    km.run(q.update_ice(&km, &mut keys, Update::Evict(7)))
        .unwrap();
    assert!(!keys.live(7));
    assert_eq!(q.ice_pending(), None);
    assert_eq!(q.issue(&s, &req), Err(unbound.into()));
    km.run(keys.stop(&km)).unwrap();
    s.run(q.stop(&s)).unwrap();
    km.with_device(|d, _| assert_eq!(d.violations(), 0));
}

#[test]
fn power_transitions_drain_revoke_and_rebuild_the_queue() {
    let (s, mut q) = ready(true);
    let mut tmp = s.alloc(512, 512);
    let seg = [Segment::new(tmp.bus_addr(), 512)];
    let read = Request::new(3, 8, 1, Direction::Read, &seg);
    let profile = q.profile().unwrap();
    for mode in [Mode::Sleep, Mode::Cycle] {
        q.issue(&s, &read).unwrap();
        assert_eq!(
            s.run(q.suspend_card(&s, &mut tmp, mode)),
            Err(Invalid::Busy.into())
        );
        s.run(q.wait(&s)).unwrap();
        let mut short = s.alloc(511, 512);
        assert!(s.run(q.suspend_card(&s, &mut short, Mode::Sleep)).is_err());
        assert_eq!(q.state(), State::Running);
        s.run(q.suspend_card(&s, &mut tmp, mode)).unwrap();
        assert_eq!(q.state(), State::Disabled);
        assert!(q.profile().is_none());
        assert_eq!(
            q.card_power(),
            if mode == Mode::Sleep {
                Power::Sleeping
            } else {
                Power::Off
            }
        );
        assert_eq!(s.run(q.start(&s)), Err(Invalid::CardPower.into()));
        s.with_device(|m, _| {
            assert_eq!(m.host().card().unwrap().ext_csd()[15], 0);
            assert!(matches!(
                m.actions()
                    .iter()
                    .rev()
                    .find(|(_, op)| matches!(op, Action::Ice(_))),
                Some((_, Action::Ice(None)))
            ));
        });
        let woke = s.run(q.resume_card(&s, &mut tmp)).unwrap();
        assert_eq!(
            woke,
            if mode == Mode::Sleep {
                Resume::Retained
            } else {
                Resume::Identified
            }
        );
        assert_eq!(q.state(), State::Disabled);
        assert_eq!(q.card_power(), Power::Active);
        s.run(q.start(&s)).unwrap();
        assert_eq!(q.profile(), Some(profile));
        q.issue(&s, &read).unwrap();
        assert_eq!(s.run(q.wait(&s)).unwrap().tags, 1 << 3);
    }
    s.run(q.suspend_card(&s, &mut tmp, Mode::Shutdown)).unwrap();
    let mut parts = q.into_parts().ok().unwrap();
    s.run(parts.host.remove_host(&s)).unwrap();
    let records = s.records();
    assert_eq!(audit::fences(&records, hc::SDHCI).count(), 0);
    assert_eq!(audit::sync(&records, hc::SDHCI).count(), 0);
}
