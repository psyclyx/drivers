//! Stage-1 translation end to end over the model: attach, map, device
//! DMA, faults decoded from the event queue, unmap with invalidation,
//! detach back to bypass.

mod common;

use common::*;
use hw::DmaBuffer;
use smmu_v3::wire::cmd::{
    CMDQ_OP_CFGI_CD, CMDQ_OP_CFGI_STE, CMDQ_OP_PREFETCH_CFG, CMDQ_OP_TLBI_NH_ASID,
    CMDQ_OP_TLBI_NH_VA,
};
use smmu_v3::{EventId, Invalid, Perms, Ste};
use smmu_v3_model::{Abort, ModelConfig};

const IOVA: u64 = 0x4000_0000;

#[test]
fn a_device_reads_and_writes_through_a_domain() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let (_cdt, mut dom) = attach_s1(&mut w, SID, 1, 8);
    w.sim.tick(); // the prefetch was queued without a sync
    let ops: Vec<u8> = w
        .sim
        .with_device(|m, _| m.commands.iter().map(|c| c[0] as u8).collect());
    assert!(
        ops.contains(&CMDQ_OP_CFGI_CD)
            && ops.contains(&CMDQ_OP_CFGI_STE)
            && ops.contains(&CMDQ_OP_PREFETCH_CFG)
    );

    let mut buf = w.sim.alloc(3 * 4096, 4096);
    let pattern: Vec<u8> = (0..3 * 4096u32).map(|i| (i * 13 + 7) as u8).collect();
    buf.write_bytes(0, &pattern);
    buf.sync_for_device(0, pattern.len());
    dom.map(
        &w.sim,
        IOVA,
        buf.bus_addr().0,
        3 * 4096,
        Perms::READ | Perms::WRITE | Perms::CACHE,
    )
    .expect("map");
    assert_eq!(
        dom.iova_to_phys(IOVA + 0x1234).map(|(pa, _)| pa),
        Some(buf.bus_addr().0 + 0x1234)
    );

    // The device reads the pattern at the IOVA...
    let got = dev_read(&w.sim, SID, IOVA, pattern.len()).expect("translated read");
    assert_eq!(got, pattern);
    // ...and writes through it.
    dev_write(&w.sim, SID, IOVA + 4096 + 16, b"through the smmu").expect("translated write");
    buf.sync_for_cpu(0, 3 * 4096);
    let mut back = [0u8; 16];
    buf.read_bytes(4096 + 16, &mut back);
    assert_eq!(&back, b"through the smmu");

    // Other StreamIDs still bypass.
    let other = w.sim.alloc(8, 8);
    dev_write(&w.sim, SID + 1, other.bus_addr().0, &[9; 8]).expect("bypass");
    assert!(w.evtq.pop(&w.sim).unwrap().is_none());
}

#[test]
fn an_unmapped_access_faults_and_is_decoded() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let (_cdt, _dom) = attach_s1(&mut w, SID, 1, 8);
    assert_eq!(
        dev_write(&w.sim, SID, IOVA + 0x80, &[1, 2, 3]),
        Err(Abort::Event(0x10))
    );
    let irq = w.ctrl.irq_handle().take_irq();
    assert!(irq.events && !irq.gone);
    assert!(
        w.sim.with_device(|m, _| sim::Device::irq_asserted(m)),
        "EVTQ interrupt"
    );
    let e = w.evtq.pop(&w.sim).unwrap().expect("one event");
    assert_eq!(e.id, EventId::Translation);
    assert_eq!(
        (e.sid, e.iova, e.read, e.ssid),
        (SID, IOVA + 0x80, false, None)
    );
    assert!(
        format!("{e}").starts_with("event: F_TRANSLATION sid: 0x18"),
        "{e}"
    );
    assert!(w.evtq.pop(&w.sim).unwrap().is_none());
    assert!(!w.evtq.take_overflow());
    assert!(!w.ctrl.irq_handle().take_irq().events);
}

#[test]
fn read_only_and_privileged_mappings_enforce_permissions() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let (_cdt, mut dom) = attach_s1(&mut w, SID, 1, 8);
    let buf = w.sim.alloc(2 * 4096, 4096);
    dom.map(&w.sim, IOVA, buf.bus_addr().0, 4096, Perms::READ)
        .unwrap();
    dom.map(
        &w.sim,
        IOVA + 4096,
        buf.bus_addr().0 + 4096,
        4096,
        Perms::READ | Perms::WRITE | Perms::PRIV,
    )
    .unwrap();
    dev_read(&w.sim, SID, IOVA, 4).expect("readable");
    assert_eq!(dev_write(&w.sim, SID, IOVA, &[1]), Err(Abort::Event(0x13)));
    // Device traffic is unprivileged: a PRIV mapping refuses it.
    assert_eq!(
        dev_read(&w.sim, SID, IOVA + 4096, 4),
        Err(Abort::Event(0x13))
    );
    let e = w.evtq.pop(&w.sim).unwrap().unwrap();
    assert_eq!((e.id, e.read), (EventId::Permission, false));
    assert_eq!(
        dom.map(&w.sim, IOVA, 0, 4096, Perms::NOEXEC).unwrap_err(),
        Invalid::NoAccess.into()
    );
}

#[test]
fn unmap_needs_its_invalidation() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let (_cdt, mut dom) = attach_s1(&mut w, SID, 7, 8);
    let buf = w.sim.alloc(4 * 4096, 4096);
    dom.map(
        &w.sim,
        IOVA,
        buf.bus_addr().0,
        4 * 4096,
        Perms::READ | Perms::WRITE,
    )
    .unwrap();
    dev_read(&w.sim, SID, IOVA, 4 * 4096).expect("mapped");
    assert_eq!(w.sim.with_device(|m, _| m.cached_translations()), 4);

    let f = dom.unmap(IOVA + 4096, 2 * 4096).expect("unmap");
    assert_eq!(
        (f.request.iova, f.request.size, f.request.asid),
        (IOVA + 4096, 2 * 4096, 7)
    );
    assert!(f.request.leaf && f.request.uniform);
    // Without the invalidation the SMMU still translates from its TLB.
    dev_read(&w.sim, SID, IOVA + 4096, 4).expect("stale TLB entry still hits");
    w.sim
        .run(w.cmdq.invalidate(&w.sim, &f.request))
        .expect("tlbi");
    dom.flushed(f);
    let last: Vec<[u64; 2]> = w.sim.with_device(|m, _| m.commands.clone());
    let tlbi = last
        .iter()
        .rev()
        .find(|c| c[0] as u8 == CMDQ_OP_TLBI_NH_VA)
        .expect("TLBI_NH_VA");
    assert_eq!(tlbi[0] >> 48, 7, "ASID");
    assert_eq!(
        dev_read(&w.sim, SID, IOVA + 4096, 4),
        Err(Abort::Event(0x10))
    );
    assert_eq!(
        dev_read(&w.sim, SID, IOVA + 3 * 4096, 4).map(|v| v.len()),
        Ok(4)
    );
    assert_eq!(dev_read(&w.sim, SID, IOVA, 4).map(|v| v.len()), Ok(4));
}

#[test]
fn unlinking_a_table_flushes_walks_and_recycles_its_page() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let (_cdt, mut dom) = attach_s1(&mut w, SID, 2, 8);
    let spare0 = dom.spare_pages();
    // 4 KiB pages inside one 2 MiB region: L1, L2 and L3 tables.
    let buf = w.sim.alloc(2 * 4096, 4096);
    dom.map(
        &w.sim,
        IOVA,
        buf.bus_addr().0,
        2 * 4096,
        Perms::READ | Perms::WRITE,
    )
    .unwrap();
    assert_eq!(dom.spare_pages(), spare0 - 3);
    dev_read(&w.sim, SID, IOVA, 4).unwrap();
    // Unmapping the whole 2 MiB unlinks the level-3 table.
    let f = dom.unmap(IOVA, 1 << 21).expect("unmap block range");
    assert!(!f.request.leaf, "a table was unlinked: walk caches must go");
    assert_eq!(f.stale_pages(), 1);
    assert_eq!(dom.stale_pages(), 1);
    w.sim.run(w.cmdq.invalidate(&w.sim, &f.request)).unwrap();
    dom.flushed(f);
    assert_eq!((dom.stale_pages(), dom.spare_pages()), (0, spare0 - 2));
    assert_eq!(w.sim.with_device(|m, _| m.cached_walks()), 0);
    assert_eq!(dev_read(&w.sim, SID, IOVA, 4), Err(Abort::Event(0x10)));
    // The block can now be mapped as one 2 MiB leaf.
    let big = w.sim.alloc(1 << 21, 1 << 21);
    dom.map(&w.sim, IOVA, big.bus_addr().0, 1 << 21, Perms::READ)
        .unwrap();
    let (_, pte) = dom.iova_to_phys(IOVA + 0x1_2345).unwrap();
    assert!(pte.is_leaf(2));
    dev_read(&w.sim, SID, IOVA + 0x1_2345, 8).expect("block mapping");
    // Unmapping 4 KiB out of it would split the block.
    assert_eq!(
        dom.unmap(IOVA, 4096).unwrap_err(),
        Invalid::PartialBlock { iova: IOVA }.into()
    );
}

#[test]
fn map_refuses_overlaps_and_runs_out_of_pages_cleanly() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let (_cdt, mut dom) = attach_s1(&mut w, SID, 1, 2);
    let buf = w.sim.alloc(4096, 4096);
    // Three tables needed below the root, two spares: refused, untouched.
    assert_eq!(
        dom.map(&w.sim, IOVA, buf.bus_addr().0, 4096, Perms::READ)
            .unwrap_err(),
        Invalid::NoTablePages { need: 1 }.into()
    );
    assert_eq!(dom.spare_pages(), 2);
    assert!(dom.iova_to_phys(IOVA).is_none());
    assert!(dom.give(w.sim.alloc(4096, 4096)).is_ok());
    dom.map(&w.sim, IOVA, buf.bus_addr().0, 4096, Perms::READ)
        .unwrap();
    assert_eq!(
        dom.map(&w.sim, IOVA, buf.bus_addr().0, 4096, Perms::READ)
            .unwrap_err(),
        Invalid::Mapped { iova: IOVA }.into()
    );
    assert_eq!(
        dom.unmap(IOVA + 4096, 4096).unwrap_err(),
        Invalid::NotMapped { iova: IOVA + 4096 }.into()
    );
}

#[test]
fn detaching_back_to_bypass_and_retargeting_a_domain() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let (mut cdt, mut dom) = attach_s1(&mut w, SID, 1, 8);
    let a = w.sim.alloc(4096, 4096);
    let b = w.sim.alloc(4096, 4096);
    dom.map(
        &w.sim,
        IOVA,
        a.bus_addr().0,
        4096,
        Perms::READ | Perms::WRITE,
    )
    .unwrap();
    dev_write(&w.sim, SID, IOVA, &[0xaa]).unwrap();
    assert_eq!(a.read_u8(0), 0xaa);

    // Swap the CD for a second domain (a different ASID and root).
    let caps = *w.ctrl.caps();
    let mut dom2 = Dom::new(
        w.sim.alloc(4096, 4096),
        smmu_v3::DomainConfig::s1(&caps, 2).unwrap(),
    )
    .unwrap();
    for _ in 0..4 {
        assert!(dom2.give(w.sim.alloc(4096, 4096)).is_ok());
    }
    dom2.map(
        &w.sim,
        IOVA,
        b.bus_addr().0,
        4096,
        Perms::READ | Perms::WRITE,
    )
    .unwrap();
    let plan = cdt.plan_cd(0, &dom2.cd()).unwrap();
    // ASID and TTB0 both change: Linux breaks the entry (V = 0) first.
    assert!(plan.is_disruptive());
    w.sim
        .run(cdt.write_cd(&w.sim, &mut w.cmdq, &[SID], 0, &dom2.cd()))
        .unwrap();
    // The old ASID's TLB entries no longer apply: a new context.
    w.sim
        .run(
            w.cmdq
                .issue(&w.sim, [smmu_v3::Cmd::tlbi(CMDQ_OP_TLBI_NH_ASID, 1, 0)]),
        )
        .unwrap();
    dev_write(&w.sim, SID, IOVA, &[0xbb]).unwrap();
    assert_eq!((a.read_u8(0), b.read_u8(0)), (0xaa, 0xbb));

    // Back to bypass: the IOVA is a physical address again.
    let bypass = Ste::bypass(&caps.stream_opts());
    w.sim
        .run(w.st.write_ste(&w.sim, &mut w.cmdq, SID, &bypass))
        .unwrap();
    assert_eq!(w.st.ste(SID).unwrap(), bypass);
    dev_write(&w.sim, SID, a.bus_addr().0 + 1, &[0xcc]).expect("bypass");
    assert_eq!(a.read_u8(1), 0xcc);
}

#[test]
fn stream_table_needs_its_level_two_tables() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let caps = *w.ctrl.caps();
    let far = 0x0300;
    assert_eq!(
        w.sim
            .run(w.st.write_ste(&w.sim, &mut w.cmdq, far, &Ste::abort()))
            .unwrap_err(),
        Invalid::NoL2Table { sid: far }.into()
    );
    // No level-2 table: the SMMU sees an invalid L1 descriptor.
    assert_eq!(dev_read(&w.sim, far, 0, 4), Err(Abort::Event(0x02)));
    w.st.add_l2(&w.sim, 3, w.sim.alloc(16384, 16384), &Ste::abort())
        .unwrap();
    assert!(w.st.has_l2(3));
    assert_eq!(
        w.st.add_l2(&w.sim, 3, w.sim.alloc(16384, 16384), &Ste::abort())
            .unwrap_err(),
        Invalid::L2Exists { l1: 3 }.into()
    );
    let st = Ste::bypass(&caps.stream_opts());
    w.sim
        .run(w.st.write_ste(&w.sim, &mut w.cmdq, far, &st))
        .unwrap();
    let buf = w.sim.alloc(4, 4);
    dev_write(&w.sim, far, buf.bus_addr().0, &[1, 2, 3, 4]).expect("bypass after install");
}

#[test]
fn page0_only_smmu_uses_page0_queue_indices() {
    let m = ModelConfig {
        page0_only: true,
        ..ModelConfig::default()
    };
    let sim = sim::Sim::new(smmu_v3_model::SmmuModel::new(m), sim::DMA_BASE);
    let cfg = smmu_v3::Config::for_firmware(&smmu_v3::Firmware {
        properties: &["cavium,cn9900-broken-page1-regspace"],
        ..smmu_v3::Firmware::default()
    });
    let ctrl = smmu_v3::Controller::new(sim.mmio(), cfg).unwrap();
    assert_eq!(ctrl.caps().page1(), 0);
    let mut w = World {
        cmdq: smmu_v3::CmdQueue::new(
            sim.mmio(),
            sim.alloc(4096, 4096),
            ctrl.caps(),
            cfg.timeouts.sync,
        )
        .unwrap(),
        evtq: smmu_v3::EventQueue::new(sim.mmio(), sim.alloc(4096, 4096), ctrl.caps()).unwrap(),
        st: smmu_v3::StreamTable::linear(
            sim.alloc(256 * 64, 256 * 64),
            ctrl.caps(),
            8,
            &Ste::abort(),
        )
        .unwrap(),
        ctrl,
        sim,
    };
    bring_up(&mut w);
    assert_eq!(dev_read(&w.sim, 0x1ff, 0, 4), Err(Abort::Event(0x02)));
    assert_eq!(w.evtq.pop(&w.sim).unwrap().unwrap().sid, 0x1ff);
}
