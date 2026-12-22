//! `probe` audits over a whole life: bring-up, work on more groups than
//! slots, a growing heap, edits under load, a rest and a recovery. And the
//! GPU gone from the bus at every register access of a shorter one.

mod common;

use common::*;
use core::time::Duration;
use hw::DmaBuffer;
use hw::time::us;
use hw::{Kind, RegMap};
use mali_csf::sched::{Class, Groups};
use mali_csf::wire::image::Image;
use mali_csf::{Error, Escalation, Rails, regs};
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode};

/// Every register the driver knows. An offset missing here counts as one
/// that publishes memory.
fn map() -> RegMap {
    let all = [
        regs::GPU_CONTROL,
        regs::JOB_CONTROL,
        regs::MMU_CONTROL,
        regs::CSF_USER,
        regs::IPA_CONTROL,
    ];
    Box::leak(all.concat().into_boxed_slice())
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    let whole = decode::with(map());
    eprint!("{}", whole.span(t, from.saturating_sub(4), to));
}

fn life() -> (Vec<Stamped>, Vec<u64>) {
    let mut w = world_with(small(3, 2), &config()).up();
    let all: Vec<_> = [Class::Low, Class::Medium, Class::High, Class::Realtime]
        .map(|c| w.client(c))
        .into();
    w.heap(all[1], 4, 1, limits());
    for &c in &all {
        w.submit(c, 0, &store(SHARED, 1));
        w.submit(c, 1, &signal(SHARED + 64, 1));
    }
    w.submit(all[1], 0, &render(4));
    w.submit(all[2], 0, &wait_above(SHARED + 128, 0));
    w.until(us(500), |_| false).unwrap();
    // A page comes and goes.
    let d = zeroed(&w.sim, PAGE);
    let mut c = w.clients[all[0]].take().unwrap();
    w.map(&mut c.space, SPARE, &d, CACHED);
    let r = w.c.unmap(&w.sim, &mut c.space, SPARE, PAGE as u64);
    w.sim.run(r).unwrap();
    w.clients[all[0]] = Some(c);
    w.signal(all[2], 128, 1);
    w.drain();
    w.suspend().unwrap();
    assert_eq!(w.resume(Rails::Kept), Ok(Escalation::Done));
    w.submit(all[3], 0, &store(SHARED, 2));
    w.drain();
    w.c.give_up(&w.sim);
    assert_eq!(w.recover(), Ok(Escalation::Done));
    w.submit(all[3], 0, &store(SHARED, 3));
    w.submit(all[0], 0, &[asm::illegal()]);
    w.drain();
    assert_eq!(w.shared(all[3], 0), 3);
    for c in all {
        w.retire(c);
    }
    w.suspend().unwrap();
    w.clean();
    (w.sim.records(), w.tables)
}

#[test]
fn a_life_is_fenced() {
    let (t, _) = life();
    let found: Vec<_> = audit::fences(&t, map()).collect();
    for u in &found {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(found, [], "register writes not ordered after DMA writes");
}

#[test]
fn a_life_is_synced() {
    let (t, tables) = life();
    // The GPU only reads page tables, so the driver may believe its cache.
    let table = |u: &audit::Unsynced| {
        matches!(u, audit::Unsynced::Read { addr, .. }
            if tables.iter().any(|t| (*t..t + 16 * PAGE as u64).contains(addr)))
    };
    let found: Vec<_> = audit::sync(&t, map()).filter(|u| !table(u)).collect();
    for u in &found {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(found, [], "DMA accesses without cache maintenance");
}

/// Far above everything the short life below can wait for.
const HANG: Duration = Duration::from_secs(10);

/// Bring the GPU up, map a page, run the scheduler and all three interrupt
/// handlers, edit, rest and resume. The GPU goes after `k` accesses.
fn removed_after(k: u64) -> (Result<(), Error>, u64, u64) {
    let model = small(3, 2);
    let bytes = model.firmware.clone();
    let sim = mali_csf_model::sim(model);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let mut c: Ctrl<_> = controller(&sim, &regs, &bytes, &config(), &mut Vec::new());
    let (job, mmu, gpu) = (c.job_irq_handle(), c.mmu_irq_handle(), c.gpu_irq_handle());
    let mut groups = Groups::<Dma, Q, G>::new();
    let image = Image::parse(&bytes).unwrap();
    let r = sim.run_within(HANG, async {
        assert_eq!(c.start(&sim, &image).await?, Escalation::Done);
        let mut space = c
            .new_space::<_, 4>(sim.alloc(8 * PAGE, PAGE as u64))
            .map_err(|(e, _)| e)?;
        let d = zeroed(&sim, PAGE);
        c.map(&sim, &mut space, DATA, extent(&d), RW).await?;
        let group = mali_group(&sim, &mut c, &mut groups, &mut space).await?;
        c.kick(&sim, &mut groups, group, 0)?;
        c.tick(&sim, &mut groups, |_, _| None).await?;
        let mut seen = false;
        if let Some(irq) = job.take_irq() {
            seen |= c.on_job_irq(&sim, &mut groups, irq)?.tick;
        }
        if let Some(irq) = mmu.take_irq() {
            seen |= c.on_mmu_irq(&sim, &mut groups, &irq)?.tick;
        }
        if let Some(irq) = gpu.take_irq() {
            seen |= c.on_gpu_irq(&sim, &mut groups, &irq)?.tick;
        }
        if seen {
            c.tick(&sim, &mut groups, |_, _| None).await?;
        }
        c.unmap(&sim, &mut space, DATA, PAGE as u64).await?;
        c.suspend(&sim, &mut groups).await?;
        assert_eq!(c.resume(&sim, Rails::Kept).await?, Escalation::Done);
        c.tick(&sim, &mut groups, |_, _| None).await?;
        c.detach(&sim, &mut groups, group).await?;
        c.release_space(&sim, &groups, &mut space).await
    });
    let r = r.unwrap_or_else(|| panic!("the GPU gone after {k} accesses: hung"));
    // Whatever happened, the memory comes back once the rails are off.
    c.power_lost(&sim, &mut groups);
    assert!(c.into_buffers().is_ok());
    (r, removal.accesses(), removal.lost_reads())
}

/// A group with one queue whose ring holds a single store.
async fn mali_group<M: hw::Mmio + Clone>(
    sim: &S,
    c: &mut Ctrl<M>,
    groups: &mut Groups<Dma, Q, G>,
    space: &mut mali_csf::mmu::Space<Dma, 4>,
) -> Result<mali_csf::sched::Handle, Error> {
    use mali_csf::sched::{Endpoints, Group, Queue};
    let layout = *c.interface().unwrap();
    let mut ring = zeroed(sim, PAGE);
    let program = asm::bytes(&store(DATA, 9));
    ring.write_bytes(0, &program);
    ring.sync_for_device(0, program.len());
    c.map(sim, space, RING, extent(&ring), RO).await?;
    let mut group = Group::new(
        sim.alloc(layout.suspend_size as usize, PAGE as u64),
        Class::Medium,
        Endpoints::all(c.chip().unwrap()),
    );
    let mut queue =
        Queue::new(sim.alloc(2 * PAGE, PAGE as u64), RING, PAGE as u32, 0).map_err(|(e, _)| e)?;
    queue.publish(sim, program.len() as u64);
    group.set_queue(0, queue).map_err(drop).unwrap();
    let group = groups.insert(group).map_err(drop).unwrap();
    c.attach(sim, groups, group, space).await?;
    Ok(group)
}

#[test]
fn surprise_removal_is_gone() {
    let (r, clean, lost) = removed_after(u64::MAX);
    r.expect("clean");
    assert_eq!(lost, 0);
    assert!(clean > 200, "only {clean} accesses");
    for k in 0..clean {
        let (r, _, lost) = removed_after(k);
        match r {
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "after {k} of {clean}: {e:?}"),
            Ok(()) => assert_eq!(lost, 0, "after {k} of {clean}: {lost} lost reads, and Ok"),
        }
    }
}
