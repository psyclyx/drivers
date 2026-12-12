//! `probe` audits over bring-up, attach, translated DMA, a fault, unmap
//! with invalidation, detach and disable; and a surprise removal at every
//! register access of bring-up and attach.
//!
//! * Fences and syncs: `probe::audit::fences` and `probe::audit::sync`
//!   must find nothing against [`smmu_v3::regs::SMMU`].
//! * Removal: the register block is wrapped in `probe::Faulty` with
//!   `Removal::after(k)` for every `k` up to the access count of a clean
//!   run. Every run must end in `Error::Gone` (or `Ok` having lost no
//!   reads), within a bounded virtual time, without a panic.

mod common;

use core::time::Duration;

use common::*;
use hw::{DmaBuffer, Kind};
use iommu::Prot;
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, Sim};
use smmu_v3::regs::SMMU;
use smmu_v3::wire::ste::S1Dss;
use smmu_v3::{CdTable, CmdQueue, Controller, Domain, DomainConfig, EventQueue, Ste, StreamTable};
use smmu_v3_model::{ModelConfig, SmmuModel};

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(SMMU).span(t, from.saturating_sub(4), to));
}

fn scenario() -> Vec<Stamped> {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let (_cdt, mut dom) = attach_s1(&mut w, SID, 1, 8);
    let mut buf = w.sim.alloc(2 * 4096, 4096);
    buf.write_bytes(0, &[0x5a; 64]);
    buf.sync_for_device(0, 64);
    dom.map(
        &w.sim,
        0x8000_0000,
        buf.bus_addr().0,
        2 * 4096,
        Prot::READ | Prot::WRITE,
    )
    .unwrap();
    assert_eq!(dev_read(&w.sim, SID, 0x8000_0000, 64).unwrap(), [0x5a; 64]);
    dev_write(&w.sim, SID, 0x8000_1000, &[1; 64]).unwrap();
    buf.sync_for_cpu(4096, 64);
    assert_eq!(buf.read_u8(4096), 1);
    assert!(dev_read(&w.sim, SID, 0x9000_0000, 4).is_err());
    assert!(w.evtq.pop(&w.sim).unwrap().is_some());
    assert!(!w.evtq.take_overflow());
    let f = dom.unmap(0x8000_0000, 2 * 4096).unwrap();
    w.sim.run(w.cmdq.invalidate(&w.sim, &f.request)).unwrap();
    dom.flushed(f);
    let caps = *w.ctrl.caps();
    w.sim
        .run(w.st.write_ste(&w.sim, &mut w.cmdq, SID, &Ste::bypass(&caps.stream_opts())))
        .unwrap();
    w.sim.run(w.ctrl.disable(&w.sim)).unwrap();
    w.sim.records()
}

#[test]
fn bring_up_translation_and_teardown_are_fenced() {
    let t = scenario();
    let unfenced: Vec<_> = audit::fences(&t, SMMU).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "smmu-v3: register writes not ordered after DMA writes"
    );
}

#[test]
fn bring_up_translation_and_teardown_are_synced() {
    let t = scenario();
    let unsynced: Vec<_> = audit::sync(&t, SMMU).collect();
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
        "smmu-v3: DMA accesses without cache maintenance"
    );
}

/// Far beyond every bound bring-up can wait on.
const HANG: Duration = Duration::from_secs(600);

/// Attach, enable, attach a StreamID to a domain and invalidate, with the
/// device gone after `k` register accesses.
fn removed_after(k: u64) -> (Result<(), smmu_v3::Error>, u64, u64) {
    let sim = Sim::new(SmmuModel::new(ModelConfig::default()), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let cfg = config();
    let r = sim.run_within(HANG, async {
        let mut ctrl = Controller::new(&regs, cfg)?;
        let caps = *ctrl.caps();
        let mut cmdq = CmdQueue::new(&regs, sim.alloc(4096, 4096), &caps, cfg.timeouts.sync)?;
        let mut evtq = EventQueue::new(&regs, sim.alloc(4096, 4096), &caps)?;
        let mut st: StreamTable<_, 1> =
            StreamTable::two_level(sim.alloc(2048, 2048), &caps, caps.sid_bits)?;
        st.add_l2(
            &sim,
            0,
            sim.alloc(16384, 16384),
            &Ste::bypass(&caps.stream_opts()),
        )?;
        ctrl.enable(&sim, &mut cmdq, &mut evtq, &st).await?;
        let mut dom: Domain<_, 4> =
            Domain::new(sim.alloc(4096, 4096), DomainConfig::s1(&caps, 1)?)?;
        let mut cdt = CdTable::new(sim.alloc(64, 64), 0)?;
        cdt.write_cd(&sim, &mut cmdq, &[SID], 0, &dom.cd()).await?;
        let ste = Ste::cdtable(cdt.ptr(), S1Dss::Ssid0, false, &caps.stream_opts());
        st.write_ste(&sim, &mut cmdq, SID, &ste).await?;
        let _ = dom.give(sim.alloc(4096, 4096));
        let f = dom.unmap(0, 4096);
        assert!(f.is_err(), "nothing mapped");
        let req = smmu_v3::Request {
            asid: 1,
            iova: 0,
            size: 4096,
            leaf_size: 4096,
            leaf: true,
            uniform: true,
        };
        cmdq.invalidate(&sim, &req).await?;
        evtq.pop(&sim)?;
        Ok(())
    });
    let r = r.unwrap_or_else(|| {
        panic!("smmu-v3: bring-up with the device gone after {k} accesses hung")
    });
    (r, removal.accesses(), removal.lost_reads())
}

#[test]
fn surprise_removal_during_bring_up_is_gone() {
    let (r, clean, lost) = removed_after(u64::MAX);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(clean > 30, "bring-up made {clean} accesses");
    eprintln!("smmu-v3: removal swept over {clean} accesses");
    for k in 0..clean {
        let (r, _, lost) = removed_after(k);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "smmu-v3: gone after {k} of {clean} accesses: {e:?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "smmu-v3: gone after {k} of {clean} accesses, {lost} reads lost, and Ok"
            ),
        }
    }
}
