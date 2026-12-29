//! One test per hazard of the hardware. Each was seen to fail with its fix
//! taken out (listed in the README).

#![allow(clippy::many_single_char_names)] // Groups are a, b and c.

mod common;

use common::*;
use gpu::{Cause, Scope};
use hw::DmaBuffer;
use hw::time::{ms, us};
use mali_csf::heap::oom::Limits;
use mali_csf::iface;
use mali_csf::mmu::Attributes;
use mali_csf::regs;
use mali_csf::sched::{Class, Endpoints, Group, Phase, Queue, Report, Seen};
use mali_csf::{Config, Escalation, Fault, Rails, wire::timer::Source};
use probe::{DmaOp, Record, query};

fn job(address: u64, value: u32) -> asm::Job {
    asm::Job {
        address,
        value,
        micros: 5,
        fault: 0,
    }
}

/// Everything the driver writes for the GPU reaches memory, everything it
/// reads comes from there: the CPU's cache is in between.
#[test]
fn memory_is_not_coherent() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    for n in 0..40 {
        w.submit(a, 0, &store(SHARED + 4 * n, n as u32 + 1));
        w.submit(a, 1, &store(SHARED + 0x200 + 4 * n, n as u32 + 100));
        w.drain();
    }
    for n in 0..40 {
        assert_eq!(w.shared(a, 4 * n), n as u32 + 1);
        assert_eq!(w.shared(a, 0x200 + 4 * n), n as u32 + 100);
    }
    w.retire(a);
    w.clean();
}

/// `INSERT` and `EXTRACT_INIT` share a line that only this side writes; the
/// firmware's page is another. Neither loses a write while a queue moves on
/// and off slots with work arriving all the time.
#[test]
fn queue_pages_have_one_writer_per_line() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    let mut want = 0;
    for _ in 0..6 {
        for _ in 0..3 {
            want = w.submit(a, 0, &signal(SHARED + 64, 1));
        }
        w.step().unwrap();
        w.suspend().unwrap();
        assert_eq!(w.resume(Rails::Kept), Ok(Escalation::Done));
        let q = w.group(a).queue(0).unwrap();
        assert_eq!(q.insert(), want * 128);
    }
    w.drain();
    assert_eq!(w.shared(a, 64), want as u32);
    w.clean();
}

/// What a group had when it was suspended is in memory before L2 goes.
#[test]
fn saved_groups_survive_the_loss_of_l2() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    w.shade(a, 0, job(DATA, 5));
    w.submit(a, 0, &wait_above(SHARED + 64, 0));
    let last = w.submit(a, 0, &store(SHARED, 9));
    w.until(ms(1), |_| false).unwrap();
    w.suspend().unwrap();
    w.rails(false, false);
    w.rails(true, false);
    assert_eq!(w.resume(Rails::Lost), Ok(Escalation::Done));
    w.signal(a, 64, 1);
    w.drain();
    assert_eq!(w.result(a, 0, last), Some(true));
    assert_eq!((w.data(a, 0), w.shared(a, 0)), (5, 9));
    w.clean();
}

/// The same when the end was not planned: recovery saves whom it can.
#[test]
fn innocent_groups_survive_a_reset() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &wait_above(SHARED + 64, 0));
    let last = w.submit(a, 0, &store(SHARED, 9));
    w.until(us(500), |_| false).unwrap();
    w.c.give_up(&w.sim);
    assert_eq!(w.recover(), Ok(Escalation::Done));
    assert_eq!(w.at(a).reports, []);
    w.signal(a, 64, 1);
    w.drain();
    assert_eq!(w.result(a, 0, last), Some(true));
    w.clean();
}

/// Clear, then read. An event that arrives just before the clear must be
/// found by the read, because no interrupt will tell of it again.
#[test]
fn an_event_at_the_clear_is_not_lost() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &wait_above(SHARED + 64, 0));
    w.until(us(500), |_| false).unwrap();
    w.inject(Injection::EventAtIrqClear);
    // Two events on one line: the second is held back until the clear.
    w.inject(Injection::QueueFault {
        group: 0,
        queue: 1,
        kind: 0x4b,
    });
    w.submit(a, 1, &signal(SHARED + 128, 1));
    let found = |w: &World| {
        let c = w.clients[a].as_ref().unwrap();
        let fault = |r: &Report| matches!(r, Report::Fault { queue: 1, .. });
        c.reports.iter().any(fault)
    };
    // No tick will help.
    w.next = w.sim.now().saturating_add(ms(1000));
    assert_eq!(w.until(ms(2), found), Ok(true));
    w.clean();
}

/// `CSG_IRQ_ACK` says "seen" before the queues are looked at.
#[test]
fn events_are_acknowledged_before_the_queues_are_read() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &wait_above(SHARED + 64, 0));
    w.until(us(500), |_| false).unwrap();
    w.inject(Injection::QueueFault {
        group: 0,
        queue: 0,
        kind: 0x4b,
    });
    w.sim.advance(us(100));
    let irq = w.job.take_irq().unwrap();
    w.sim.clear_trace();
    let seen = w.c.on_job_irq(&w.sim, &mut w.g, irq).unwrap();
    assert!(!seen.memory);
    // The sections before the shared one take 0xe000 bytes of the donation.
    let ack = 0xe000 + 0x3000 + iface::CSG_IRQ_ACK.offset;
    let state = 0xe000 + 0xc000 + iface::CS_ACK.offset;
    let trace = w.sim.records();
    let dma = |want: DmaOp, at: usize| {
        query::find(
            &trace,
            |r| matches!(r, Record::Dma(d) if d.op == want && d.offset == at),
        )
    };
    let (written, read) = (dma(DmaOp::Write, ack), dma(DmaOp::Read, state));
    assert!(written.unwrap() < read.unwrap(), "{written:?} {read:?}");
    w.clean();
}

/// A lost interrupt costs time, until the next tick is due, never progress.
#[test]
fn deadlines_find_what_interrupts_missed() {
    let cfg = Config {
        ping: ms(50),
        ..config()
    };
    let mut w = world_with(model(), &cfg).up();
    let a = w.client(Class::Medium);
    w.inject(Injection::LoseInterrupts(Line::Job, 1000));
    w.interrupts = false;
    for _ in 0..5 {
        w.submit(a, 0, &store(SHARED, 3));
    }
    w.submit(a, 1, &wait_above(SHARED + 64, 0));
    w.signal(a, 64, 1);
    w.drain();
    w.clean();
}

/// Lock, edit, flush, wait, `FLUSH_PT`, over at least 32 KiB: nobody uses
/// an old translation, nothing of the old pages stays in a cache.
#[test]
fn pages_are_free_after_unmap() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    let va = SPARE;
    let mut c = w.clients[a].take().unwrap();
    // In the slot from here on.
    w.clients[a] = Some(c);
    w.submit(a, 0, &store(SHARED, 1));
    w.drain();
    for round in 0..6u32 {
        c = w.clients[a].take().unwrap();
        // One page, then a range that is not a power of two.
        let len = if round % 2 == 0 { PAGE } else { 11 * PAGE };
        let d = zeroed(&w.sim, len);
        w.map(&mut c.space, va, &d, CACHED);
        w.clients[a] = Some(c);
        let at = len - 4;
        w.shade(a, 0, job(va + at as u64, round + 1));
        w.submit(a, 0, &copy(va + at as u64, SHARED + 8));
        w.drain();
        assert_eq!(w.shared(a, 8), round + 1);
        c = w.clients[a].take().unwrap();
        w.sim
            .run(w.c.unmap(&w.sim, &mut c.space, va, len as u64))
            .unwrap();
        w.clients[a] = Some(c);
        w.freed(&d);
        d.sync_for_cpu(at, 4);
        assert_eq!(d.read_u32_le(at), round + 1);
    }
    w.retire(a);
    w.clean();
}

/// Cores change their power state while pages come and go.
#[test]
fn translations_wait_for_the_cores() {
    let cfg = Config {
        core_off: us(30),
        ..config()
    };
    let mut w = world_with(model(), &cfg).up();
    let a = w.client(Class::Medium);
    let d = zeroed(&w.sim, PAGE);
    for n in 0..60 {
        w.shade(a, 0, job(DATA, n));
        w.drain();
        // Somewhere in the power-off transition, sooner or later.
        w.sim.advance(us(u64::from(n) * 2));
        let mut c = w.clients[a].take().unwrap();
        w.map(&mut c.space, SPARE, &d, CACHED);
        w.sim
            .run(w.c.unmap(&w.sim, &mut c.space, SPARE, 4096))
            .unwrap();
        w.clients[a] = Some(c);
    }
    w.clean();
}

/// A job sees what the CPU wrote before it was submitted, although another
/// job had the old contents in the caches.
#[test]
fn jobs_see_the_cpus_latest_writes() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    for n in 1..8 {
        let d = &mut w.at(a).data;
        d.write_u32_le(256, n);
        d.sync_for_device(256, 4);
        w.submit(a, 0, &copy(DATA + 256, SHARED + 16));
        w.drain();
        assert_eq!(w.shared(a, 16), n);
    }
    w.clean();
}

/// No duration reaches the firmware as "off", and all count in one unit.
#[test]
fn timers_are_never_zero() {
    let cfg = Config {
        core_off: core::time::Duration::ZERO,
        ..config()
    };
    let mut w = world_with(model(), &cfg).up();
    let a = w.client(Class::Medium);
    w.shade(a, 0, job(DATA, 1));
    w.drain();
    w.clean();
    let cfg = Config {
        timer: Source::Cycles(850_000_000),
        ..config()
    };
    let w = world_with(model(), &cfg).up();
    let g = w.sim.with_device(|m, _| m.global());
    let off = g.poweroff.unwrap();
    assert!(off >= ms(10) && off < ms(10) + us(5), "{off:?}");
    w.clean();
}

/// Requests of the same kind, one after another, are each seen.
#[test]
fn a_request_can_be_repeated() {
    let mut w = world().up();
    let before = w.sim.with_device(|m, _| m.global()).pings;
    let a = w.client(Class::Medium);
    w.submit(a, 0, &wait_above(SHARED + 64, 0));
    // Status updates and pings, several times over.
    let cfg_ping = config().ping;
    for _ in 0..3 {
        w.sim.advance(cfg_ping);
        w.tick().unwrap();
        w.tick().unwrap();
    }
    let pings = w.sim.with_device(|m, _| m.global()).pings - before;
    assert_eq!(pings, 3);
    w.clean();
}

/// Offsets never wrap, and a queue continues where it stopped, for many
/// times the size of its ring.
#[test]
fn offsets_never_wrap() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    let mut last = 0;
    for n in 0..100 {
        last = w.submit(a, 0, &signal(SHARED + 64, 1));
        if n % 8 == 7 {
            w.drain();
        }
        if n % 30 == 29 {
            w.suspend().unwrap();
            assert_eq!(w.resume(Rails::Kept), Ok(Escalation::Done));
        }
    }
    w.drain();
    assert_eq!((last, w.shared(a, 64)), (100, 100));
    let q = w.group(a).queue(0).unwrap();
    assert_eq!((q.insert(), q.extract()), (100 * 128, 100 * 128));
    w.clean();
}

/// Interrupts that were on their way when the rails went find nothing to
/// touch.
#[test]
fn nothing_is_touched_without_power() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &store(SHARED, 1));
    w.sim.advance(us(200));
    let late = w.job.take_irq();
    w.suspend().unwrap();
    w.rails(false, false);
    let irq = late.unwrap_or(regs::JobIrq(1));
    assert_eq!(w.c.on_job_irq(&w.sim, &mut w.g, irq), Ok(Seen::default()));
    let faults = mali_csf::PageFaults {
        slots: 2,
        status: [regs::AsFaultStatus(0); 16],
        address: [0; 16],
        root: [0; 16],
    };
    assert_eq!(
        w.c.on_mmu_irq(&w.sim, &mut w.g, &faults),
        Ok(Seen::default())
    );
    let bus = mali_csf::GpuEvents {
        irq: regs::GpuIrq(1),
        status: regs::GpuFaultStatus(0),
        address: 0,
        root: 0,
    };
    assert_eq!(w.c.on_gpu_irq(&w.sim, &mut w.g, &bus), Ok(Seen::default()));
    assert_eq!(w.c.latest_flush(), 0);
    // Tables are only memory: they can change, and groups can go.
    let c = w.retire(a);
    assert!(c.space.into_chunks().is_ok());
    w.clean();
}

/// A group's memory comes back only after its last dirty line has left.
#[test]
fn memory_is_free_after_detach() {
    let mut w = world().up();
    for _ in 0..3 {
        let a = w.client(Class::Medium);
        w.shade(a, 0, job(DATA + 64, 1));
        w.shade(
            a,
            1,
            asm::Job {
                micros: 400,
                ..job(DATA + 128, 2)
            },
        );
        w.submit(a, 0, &spin());
        w.until(us(200), |_| false).unwrap();
        w.retire(a);
    }
    w.clean();
}

/// The firmware saved a group on taking it off its slot, into the caches. The
/// buffer is free as soon as the group is, whatever becomes of its space.
#[test]
fn a_saved_state_is_free_after_detach() {
    let mut w = world_with(small(3, 7), &config()).up();
    let all: Vec<_> = (0..4).map(|_| w.client(Class::Medium)).collect();
    for &c in &all {
        w.submit(c, 0, &spin());
    }
    let saved = |w: &World| {
        all.iter()
            .copied()
            .find(|&c| w.group(c).phase() == Phase::Saved)
    };
    assert_eq!(w.until(ms(50), |w| saved(w).is_some()), Ok(true));
    let a = saved(&w).unwrap();
    let c = w.clients[a].take().unwrap();
    w.sim.run(w.c.detach(&w.sim, &mut w.g, c.group)).unwrap();
    let (state, queues) = w.g.remove(c.group).unwrap().into_buffers();
    w.freed(&state);
    for q in queues.into_iter().flatten() {
        w.freed(&q.into_buffer());
    }
    w.clean();
}

/// Slots hold distinct priorities, also while groups of all classes push
/// each other around.
#[test]
fn priorities_are_distinct() {
    let mut w = world().up();
    let classes = [Class::Low, Class::Medium, Class::High, Class::Realtime];
    let mut all = Vec::new();
    for n in 0..7 {
        let c = w.client(classes[n % 4]);
        w.submit(c, 0, &wait_above(SHARED + 64, 0));
        w.submit(c, 0, &store(SHARED, 1));
        w.step().unwrap();
        all.push(c);
    }
    for &c in &all {
        w.signal(c, 64, 1);
        w.until(ms(11), |_| false).unwrap();
    }
    w.drain();
    w.clean();
}

/// The tiler gets a new chunk, not the one of last time.
#[test]
fn a_heap_grows_by_fresh_chunks() {
    let mut w = world().up();
    w.lag = us(100);
    let a = w.client(Class::Medium);
    let limits = Limits {
        chunks: 6,
        in_flight: 2,
    };
    w.heap(a, 6, 1, limits);
    let n = w.submit(a, 0, &render(4));
    w.drain();
    assert_eq!(w.result(a, 0, n), Some(true));
    assert!(w.at(a).heap.as_ref().unwrap().lent() >= 4);
    // Off the slot in the middle of it, and on again.
    let n = w.submit(a, 0, &render(6));
    w.sim.advance(us(60));
    w.suspend().unwrap();
    assert_eq!(w.resume(Rails::Kept), Ok(Escalation::Done));
    w.drain();
    assert!(w.result(a, 0, n).is_some());
    let mut c = w.retire(a);
    let mut heap = c.heap.take().unwrap();
    heap.reclaim();
    let (context, chunks) = heap.into_buffers().map_err(drop).unwrap();
    w.freed(&context);
    for chunk in chunks.into_iter().flatten() {
        w.freed(&chunk);
    }
    w.clean();
}

/// The reset interrupt is on before the command.
#[test]
fn a_reset_is_seen_to_finish() {
    let w = world().up();
    let events = w.sim.events();
    assert!(
        !events.iter().any(|e| e.contains("timed out")),
        "{events:?}"
    );
    w.clean();
}

/// 2 MiB of contiguous, aligned memory still becomes 4 KiB leaves.
#[test]
fn no_blocks() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    let d = w.sim.alloc(2 << 20, 2 << 20);
    let va = 0x4000_0000;
    let mut c = w.clients[a].take().unwrap();
    w.map(&mut c.space, va, &d, CACHED);
    w.clients[a] = Some(c);
    w.shade(a, 0, job(va + 0x1_2340, 6));
    w.drain();
    w.clean();
}

/// A cache partition's number leaves the tables with the mapping.
#[test]
fn partitions_can_be_released() {
    let mut w = world_with(
        ModelConfig {
            pbha_allowed: 0b1001,
            ..model()
        },
        &config(),
    )
    .up();
    let a = w.client(Class::Medium);
    let va = SPARE;
    let d = zeroed(&w.sim, PAGE);
    for pbha in [3, 0] {
        let mut c = w.clients[a].take().unwrap();
        w.map(&mut c.space, va, &d, Attributes { pbha, ..CACHED });
        w.clients[a] = Some(c);
        w.shade(a, 0, job(va, 6));
        w.drain();
        let mut c = w.clients[a].take().unwrap();
        w.sim
            .run(w.c.unmap(&w.sim, &mut c.space, va, 4096))
            .unwrap();
        w.clients[a] = Some(c);
        w.sim.with_device(|m, _| m.allow_pbha(3, false));
    }
    w.clean();
}

/// The system refuses the GPU a page: a bus fault that names the slot. The
/// space ends, a bystander does not.
#[test]
fn a_page_denied_by_the_system_ends_one_space() {
    let mut w = world().up();
    let (a, b) = (w.client(Class::Medium), w.client(Class::Medium));
    let va = SPARE;
    let d = zeroed(&w.sim, PAGE);
    let mut c = w.clients[a].take().unwrap();
    w.map(&mut c.space, va, &d, CACHED);
    w.clients[a] = Some(c);
    let denied = d.bus_addr().0;
    w.sim.with_bus(|bus| {
        bus.set_dma_route(move |r, _| (r.addr.0 & !0xfff != denied).then_some(r));
    });
    w.shade(a, 0, job(va, 1));
    w.submit(a, 0, &spin());
    let n = w.submit(b, 0, &store(SHARED, 4));
    w.until(ms(5), |w| w.group(a).phase() == Phase::Over)
        .unwrap();
    w.drain_one(b);
    assert_eq!(w.result(b, 0, n), Some(true));
    let c = w.clients[a].as_ref().unwrap();
    let Some(Report::Ended(f)) = c.reports.last() else {
        panic!("{:?}", c.reports)
    };
    assert_eq!((f.cause, f.scope), (Cause::Bus, Scope::Space));
    assert!(c.space.fault().is_some());
    w.clean();
}

/// A page goes while a stream writes to it. The lock holds the stream until
/// the page is gone, and then it faults instead of writing.
#[test]
fn a_page_in_use_can_go() {
    let mut w = world().up();
    let (a, b) = (w.client(Class::Medium), w.client(Class::Medium));
    for attributes in [CACHED, RW] {
        let a = if attributes == RW { b } else { a };
        let d = zeroed(&w.sim, PAGE);
        let mut c = w.clients[a].take().unwrap();
        w.map(&mut c.space, SPARE, &d, attributes);
        w.clients[a] = Some(c);
        let mut forever = if attributes == RW {
            signal(SPARE, 1)
        } else {
            let shader = job(SPARE, 7).bytes();
            let d = &mut w.at(a).shared;
            d.write_bytes(0x100, &shader);
            d.sync_for_device(0x100, 64);
            compute(SHARED + 0x100)
        };
        // Back to the instruction after the constants.
        let first = if attributes == RW { 2 } else { 1 };
        forever.push(asm::branch(
            first - i16::try_from(forever.len()).unwrap() - 1,
        ));
        w.submit(a, 0, &forever);
        w.until(us(300), |_| false).unwrap();
        d.sync_for_cpu(0, 4);
        let mut c = w.clients[a].take().unwrap();
        w.sim
            .run(w.c.unmap(&w.sim, &mut c.space, SPARE, 4096))
            .unwrap();
        w.freed(&d);
        w.clients[a] = Some(c);
        w.until(ms(5), |w| w.group(a).phase() == Phase::Over)
            .unwrap();
        w.freed(&d);
        let Some(Report::Ended(f)) = w.at(a).reports.last().copied() else {
            panic!("{:?}", w.at(a).reports)
        };
        assert!(
            matches!(f.cause, Cause::Translation { va, .. } if va & !0xfff == SPARE),
            "{f:?}"
        );
        assert_eq!(f.scope, Scope::Space);
    }
    w.clean();
}

/// A space that lost its slot has nothing left in the caches, so changing it
/// takes no flush.
#[test]
fn a_space_leaves_its_slot_clean() {
    let mut w = world_with(small(3, 1), &config()).up();
    let (a, b) = (w.client(Class::Medium), w.client(Class::Medium));
    w.shade(a, 0, job(DATA, 5));
    w.drain();
    w.submit(b, 0, &store(SHARED, 1));
    w.drain();
    // The CPU's view, and the page's next owner.
    assert_eq!(w.data(a, 0), 5);
    let mut c = w.clients[a].take().unwrap();
    w.sim.clear_trace();
    w.sim
        .run(w.c.unmap(&w.sim, &mut c.space, DATA, 4 * 4096))
        .unwrap();
    assert_eq!(
        query::count_writes(&w.sim.records(), regs::GPU_CMD.offset),
        0
    );
    w.freed(&c.data);
    w.clients[a] = Some(c);
    w.clean();
}

/// The space leaves its slot with its data, whoever comes next.
#[test]
fn an_evicted_space_has_no_dirty_lines() {
    let mut w = world_with(small(3, 1), &config()).up();
    // It has no jobs, so nothing but the driver flushes when it gets on.
    let b = w.client(Class::Low);
    let a = w.client(Class::Medium);
    w.shade(a, 0, job(DATA, 5));
    let moved = |w: &World| w.group(a).phase() == Phase::Saved;
    assert_eq!(w.until(ms(50), moved), Ok(true));
    assert_eq!(w.group(b).phase(), Phase::Running);
    assert_eq!(w.result(a, 0, 1), Some(true));
    assert_eq!(w.data(a, 0), 5);
    let mut c = w.clients[a].take().unwrap();
    w.sim
        .run(w.c.unmap(&w.sim, &mut c.space, DATA, 4 * 4096))
        .unwrap();
    w.freed(&c.data);
    w.clients[a] = Some(c);
    w.clean();
}

/// Adding pages to a space that is in use tells the hardware to look again.
#[test]
fn new_pages_are_announced() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &spin());
    w.until(us(300), |_| false).unwrap();
    let d = zeroed(&w.sim, PAGE);
    let mut c = w.clients[a].take().unwrap();
    w.sim.clear_trace();
    w.map(&mut c.space, SPARE, &d, RW);
    w.clients[a] = Some(c);
    let trace = w.sim.records();
    let reg = |r: hw::Reg<u32>| query::writes(&trace, r.at(1, 0x40).offset).map(|w| w.1);
    let commands: Vec<_> = reg(regs::AS_COMMAND).collect();
    let (lock, flush_pt) = (regs::as_command::LOCK, regs::as_command::FLUSH_PT);
    assert_eq!(commands, [lock.into(), flush_pt.into()]);
    let entry = query::rfind(
        &trace,
        |r| matches!(r, Record::Dma(d) if d.op == DmaOp::SyncForDevice),
    );
    let locked = query::find_write(&trace, regs::AS_COMMAND.at(1, 0x40).offset, |_| true);
    assert!(entry < locked);
    w.clean();
}

/// A slot that faulted is shut before anything else is asked of the
/// firmware: what still runs through it fails instead of waiting.
#[test]
fn a_faulted_space_is_shut_first() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &store(SPARE, 1));
    w.sim.advance(us(100));
    w.tick().unwrap();
    w.sim.advance(us(300));
    w.sim.clear_trace();
    w.take_interrupts().unwrap();
    w.tick().unwrap();
    let trace = w.sim.records();
    let shut = query::find_write(&trace, regs::AS_COMMAND.at(1, 0x40).offset, |_| true);
    let request = 0xe000 + 0x3000 + iface::CSG_REQ.offset;
    let asked = query::find(&trace, |r| {
        matches!(r, Record::Dma(d) if d.op == DmaOp::Write && d.offset == request
            && d.value.unwrap() & 7 == u64::from(iface::CsgReq::STATE_TERMINATE))
    });
    assert!(shut.unwrap() < asked.unwrap());
    let mode = query::writes(&trace, regs::AS_TRANSCFG.at(1, 0x40).offset).next();
    assert_eq!(mode.unwrap().1, 1);
    w.collect();
    let Some(Report::Ended(f)) = w.at(a).reports.last().copied() else {
        panic!("no report")
    };
    assert!(
        matches!(f.cause, Cause::Translation { va: SPARE, .. }),
        "{f:?}"
    );
    w.retire(a);
    w.clean();
}

/// A stream may ask for protected mode. Nobody here grants it.
#[test]
fn protected_mode_is_refused() {
    let mut w = world().up();
    let (a, b) = (w.client(Class::Medium), w.client(Class::Medium));
    w.submit(a, 0, &[asm::protected_region()]);
    let n = w.submit(b, 0, &store(SHARED, 1));
    let over = |w: &World| w.group(a).phase() == Phase::Over;
    assert_eq!(w.until(ms(5), over), Ok(true));
    w.drain();
    assert_eq!(w.result(a, 0, 1), Some(false));
    assert_eq!(w.result(b, 0, n), Some(true));
    // The hardware entering it by itself is another matter.
    w.inject(Injection::GpuIrq(1 << 1));
    let r = w.until(ms(1), |_| false);
    assert_eq!(r, Err(Fault::ProtectedMode.into()));
    assert_eq!(w.recover(), Ok(Escalation::Done));
    w.clean();
}

/// What a slot says about its last group is not said about the next.
#[test]
fn a_new_group_does_not_inherit() {
    let mut w = world_with(small(3, 1), &config()).up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &wait_above(SHARED + 64, 0));
    w.until(us(500), |_| false).unwrap();
    w.tick().unwrap();
    assert!(w.group(a).wait(0).is_some());
    let b = w.client(Class::Realtime);
    w.submit(b, 0, &spin());
    w.tick().unwrap();
    assert_eq!(w.group(b).phase(), Phase::Running);
    assert_eq!(
        (w.group(a).phase(), w.group(b).wait(0)),
        (Phase::Saved, None)
    );
    assert!(!w.idle);
    w.clean();
}

/// News of a page fault arrives after the slot has changed hands.
#[test]
fn a_late_fault_does_not_hit_the_next_owner() {
    let mut w = world_with(small(3, 1), &config()).up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &store(SPARE, 1));
    w.sim.advance(us(100));
    w.tick().unwrap();
    w.sim.advance(us(300));
    let faults = w.mmu.take_irq().expect("a page fault");
    assert_eq!((faults.slots, faults.address[1]), (2, SPARE));
    // The caller ends the group for reasons of its own, before it looks.
    w.retire(a);
    let b = w.client(Class::Medium);
    w.submit(b, 0, &spin());
    w.tick().unwrap();
    assert_eq!(w.group(b).phase(), Phase::Running);
    assert!(w.c.on_mmu_irq(&w.sim, &mut w.g, &faults).unwrap().tick);
    w.tick().unwrap();
    assert_eq!(
        (w.group(b).phase(), w.group(b).fault()),
        (Phase::Running, None)
    );
    assert_eq!(w.g.report(), None);
    w.clean();
}

/// The firmware interrupts when it executes the addition to a job's sync
/// object, and may publish how far it has read much later, or only when it is
/// asked. No further interrupt follows.
#[test]
fn a_finished_job_does_not_wait_for_the_ping() {
    for extract in [None, Some(us(0)), Some(us(30)), Some(us(500))] {
        let mut model = model();
        model.latency.extract = extract;
        let mut w = world_with(model, &config()).up();
        let c = w.client(Class::Medium);
        for _ in 0..20 {
            let n = w.submit(c, 0, &store(SHARED, 1));
            let over = |w: &World| w.result(c, 0, n).is_some();
            assert!(w.until(ms(5), over).unwrap(), "{extract:?}: {}", w.stuck());
        }
        w.clean();
    }
}

/// Asking the firmware how far it has read makes it look at the group, and
/// it may then say again that the group is idle. That must not become a
/// conversation.
#[test]
fn asking_does_not_keep_the_gpu_awake() {
    let mut m = model();
    m.latency.extract = Some(ms(3));
    let mut w = world_with(m, &config()).up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &store(SHARED, 1));
    w.submit(a, 0, &wait_above(SHARED + 64, 0));
    let n = w.submit(a, 1, &store(SHARED, 1));
    w.until(ms(40), |_| false).unwrap();
    assert_eq!(
        (w.result(a, 0, 1), w.result(a, 1, n)),
        (Some(true), Some(true))
    );
    assert_eq!(w.result(a, 0, 2), None);
    assert!(w.idle, "nothing moves");
    assert!(w.ticks < 40, "{} ticks", w.ticks);
    w.clean();
}

/// A queue that nobody asks about still becomes idle when it is done.
#[test]
fn an_old_offset_does_not_make_a_group_busy() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &store(SHARED, 1));
    // The caller does not care for the completion.
    let client = w.clients[a].take();
    assert!(w.until(ms(20), |w| w.idle).unwrap());
    w.clients[a] = client;
    w.clean();
}

/// Run a fresh group in the space of a client whose first group ended by a
/// page fault, and take pages from under it. The space must be known to be
/// where it runs, or the GPU keeps their translations.
fn a_faulted_space_runs_again(late: bool) {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &store(SPARE, 1));
    w.sim.advance(us(100));
    w.tick().unwrap();
    w.sim.advance(us(300));
    let held = if late {
        Some(w.mmu.take_irq().expect("a page fault"))
    } else {
        w.take_interrupts().unwrap();
        w.tick().unwrap();
        None
    };
    let mut c = w.clients[a].take().unwrap();
    w.sim.run(w.c.detach(&w.sim, &mut w.g, c.group)).unwrap();
    // The caller hears of the fault, and does not tell the space.
    let heard = core::iter::from_fn(|| w.g.report()).any(
        |(_, r)| matches!(r, Report::Ended(f) if matches!(f.cause, Cause::Translation { .. })),
    );
    assert_eq!(heard, !late);
    let (state, _) = w.g.remove(c.group).unwrap().into_buffers();
    if let Some(irq) = held {
        // No group is left that could tell.
        let seen = w.c.on_mmu_irq(&w.sim, &mut w.g, &irq).unwrap();
        assert!(seen.tick);
        assert!(w.g.report().is_none());
    }
    assert!(c.space.fault().is_none());

    let mut group = Group::new(state, Class::Medium, Endpoints::all(w.c.chip().unwrap()));
    let pages = w.sim.alloc(2 * PAGE, PAGE as u64);
    let queue = Queue::new(pages, RING + 0x1_0000, RING_BYTES, 1).map_err(|(e, _)| e);
    group.set_queue(1, queue.unwrap()).map_err(drop).unwrap();
    c.group = w.g.insert(group).map_err(drop).unwrap();
    w.sim
        .run(w.c.attach(&w.sim, &mut w.g, c.group, &mut c.space))
        .unwrap();
    w.clients[a] = Some(c);
    w.submit(a, 1, &[store(DATA, 9), spin()].concat());
    for _ in 0..3 {
        w.tick().unwrap();
        w.sim.advance(us(200));
    }
    assert_eq!(w.group(a).phase(), Phase::Running);

    let mut c = w.clients[a].take().unwrap();
    w.sim
        .run(w.c.unmap(&w.sim, &mut c.space, DATA, 4 * 4096))
        .unwrap();
    w.freed(&c.data);
    w.clients[a] = Some(c);
    w.clean();
}

/// The group is detached between the two halves of the interrupt, so nobody
/// can say that the space has faulted.
#[test]
fn a_fault_heard_after_its_group_left() {
    a_faulted_space_runs_again(true);
}

/// The report says so, and the caller does not call `Space::fail`.
#[test]
fn a_fault_the_caller_keeps_to_itself() {
    a_faulted_space_runs_again(false);
}
