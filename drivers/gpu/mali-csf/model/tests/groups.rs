//! Group slots and the request, acknowledge and interrupt protocol.
mod common;

use common::*;
use hw::{DmaBuffer, time::us};
use mali_csf_model::{
    Injection, Line, OnSlot, Violation,
    asm::{self, Condition},
};
use sim::Device;

/// Add one to 64-bit sync object `n`.
fn count(n: u64) -> [u64; 3] {
    [
        asm::mov48(0, SYNC + n * 16),
        asm::mov48(2, 1),
        asm::sync_add(true, 0, 2, false),
    ]
}

fn running() -> (World, Group) {
    let mut w = booted();
    let g = w.group(1);
    w.start(0, &g, START);
    w.clean();
    (w, g)
}

#[test]
fn a_group_runs_the_kernels_job() {
    let (mut w, mut g) = running();
    assert_eq!(
        w.model(|m| m.group(0)),
        Some(OnSlot {
            space: 1,
            priority: 15
        })
    );
    g.stream.write_bytes(0, &asm::bytes(&count(1)));
    g.stream.sync_for_device(0, 24);
    let id = w.r(LATEST_FLUSH);
    w.submit(0, &mut g, &job(STREAM, 24, id, SYNC));
    w.drained(&g);
    assert_eq!((World::sync_value(&g, 0), World::sync_value(&g, 1)), (1, 1));
    // SYNC_UPDATE, as an event of the group.
    assert_eq!(w.r(JOB_IRQ_RAWSTAT) & 1, 1);
    let events = w.get(World::csg_out(0)) ^ w.get(World::csg_in(0));
    assert_eq!(events >> 28 & 1, 1);
    w.clean();
}

#[test]
fn every_doorbell_step_counts() {
    let mut w = booted();
    let g = w.group(1);
    let doorbells = |w: &World| (w.get(GLB_IN + 8), w.get(World::csg_in(0) + 8));

    // No GLB_DB_REQ toggle: the group is not looked at.
    w.program(0, &g, START, 15);
    let (global, _) = doorbells(&w);
    w.put(GLB_IN + 8, global ^ 1);
    w.ring(0);
    assert!(!w.poll_word(World::csg_out(0), 7, START, us(1000)));

    // No CSG_DB_REQ toggle: the group starts, its queue does not.
    let (_, group) = doorbells(&w);
    w.put(World::csg_in(0) + 8, group ^ 1);
    w.put(GLB_IN + 8, global);
    w.ring(0);
    w.wait_state(0, START);
    assert_eq!(w.get(World::cs_out(0)) & 7, 0);

    // All three.
    w.announce_queue(0);
    w.wait_word(World::cs_out(0), 7, 1);
    w.clean();
}

#[test]
fn illegal_state_changes() {
    let mut w = booted();
    let g = w.group(1);
    let bad = |from, to| Violation::GroupState { group: 0, from, to };
    // SUSPEND before START was acknowledged.
    w.program(0, &g, START, 15);
    w.put(World::csg_in(0), SUSPEND);
    w.ring(0);
    w.sim.advance(us(500));
    w.expect(&[bad(TERMINATE, SUSPEND)]);
    w.put(World::csg_in(0), TERMINATE);

    w.start(0, &g, START);
    w.state(0, RESUME);
    w.ring(0);
    w.sim.advance(us(500));
    w.expect(&[bad(START, RESUME)]);
}

#[test]
fn priorities_spaces_and_endpoints() {
    let mut w = booted();
    let (a, b) = (w.group(1), w.group(2));
    w.program(0, &a, START, 9);
    w.program(1, &b, START, 9);
    w.ring(0);
    w.wait_state(1, START);
    w.expect(&[Violation::DuplicatePriority { group: 1, other: 0 }]);
    // EP_REQ counts only from the next EP_CFG on.
    let ep = World::csg_in(1) + 0x34;
    w.put(ep, w.get(ep) ^ 3 << 28);
    assert_eq!(w.model(|m| m.group(1)).unwrap().priority, 9);
    w.toggle(World::csg_in(1), World::csg_out(1), 1 << 4);
    w.toggle(GLB_IN + 8, GLB_OUT + 8, 2);
    w.ring(0);
    w.sim.advance(us(100));
    assert_eq!(w.model(|m| m.group(1)).unwrap().priority, 10);
    w.clean();

    w.change(1, TERMINATE);
    w.disable_space(2);
    w.program(1, &b, START, 1);
    w.put(ep, 7 | 2 << 16 | 1 << 28);
    w.ring(0);
    w.wait_state(1, START);
    w.expect(&[Violation::TilerEndpoints(1), Violation::GroupWithoutAs(1)]);
}

#[test]
fn global_configuration_comes_first() {
    let mut w = powered(mali_csf_model::ModelConfig::default());
    w.load_firmware();
    w.enable_space(0, w.mcu.root());
    assert!(w.boot());
    let g = w.group(1);
    w.start(0, &g, START);
    w.expect(&[Violation::StartBeforeGlobalInit(0)]);
}

#[test]
fn suspend_and_resume_across_power_off() {
    let (mut w, mut g) = running();
    // Registers live in the suspend buffer.
    w.submit(0, &mut g, &[asm::mov48(0, SYNC), asm::mov48(2, 7)]);
    w.drained(&g);
    w.change(0, SUSPEND);
    w.flush(CLEAN_ALL);
    w.suspend();
    assert!(w.resume());
    w.init_global();
    w.enable_space(1, g.tables.root());
    // On another slot, too.
    w.push(&mut g, &[asm::sync_add(true, 0, 2, false)]);
    w.start(4, &g, RESUME);
    w.drained(&g);
    assert_eq!(World::sync_value(&g, 0), 7);
    w.clean();
}

#[test]
fn a_suspend_without_a_clean_is_lost() {
    let (mut w, g) = running();
    w.change(0, SUSPEND);
    w.suspend();
    let first = pa(&w.shared[&g.suspend], 0);
    w.expect(&[Violation::LostWrites {
        pa: first,
        lines: 0x3000 / 64,
    }]);
    assert!(w.resume());
    w.init_global();
    w.enable_space(1, g.tables.root());
    w.start(0, &g, RESUME);
    w.expect(&[Violation::ResumeState(0)]);
    w.wait_word(World::cs_out(0), 1 << 30, 1 << 30);
    assert_eq!(w.get(World::cs_out(0) + 0x84), 0x41, "CS_UNRECOVERABLE");
}

#[test]
fn suspend_buffers() {
    let (mut w, mut a) = running();
    // The next group gets the buffer before it is clean.
    let mut b = w.group(2);
    w.change(0, SUSPEND);
    b.suspend = a.suspend;
    w.start(0, &b, START);
    w.expect(&[Violation::SuspendBufferReuse(0)]);
    // None at all.
    w.change(0, TERMINATE);
    w.flush(FLUSH_ALL);
    a.suspend = 0;
    w.start(0, &a, START);
    w.change(0, SUSPEND);
    w.expect(&[Violation::SuspendBuffer(0)]);
}

#[test]
fn resuming_twice_or_after_terminate() {
    let (mut w, g) = running();
    w.change(0, SUSPEND);
    w.start(0, &g, RESUME);
    w.change(0, TERMINATE);
    w.clean();
    w.start(0, &g, RESUME);
    w.expect(&[Violation::ResumeState(0)]);
}

#[test]
fn ring_offsets() {
    let (mut w, mut g) = running();
    let queue = |f: fn(u8, u8) -> Violation| f(0, 0);
    let insert = queue(|group, queue| Violation::Insert { group, queue });
    let extract = queue(|group, queue| Violation::ExtractInit { group, queue });
    // Several times around the ring, never wrapping.
    for _ in 0..200 {
        w.submit(0, &mut g, &count(0));
        w.drained(&g);
    }
    assert!(g.insert > RING_SIZE);
    assert_eq!(World::sync_value(&g, 0), 200);
    w.clean();
    // A wrapped INSERT.
    w.put64(g.user, g.insert % RING_SIZE);
    w.ring(1);
    w.sim.advance(us(100));
    w.expect(&[insert]);
    // More than the ring holds.
    w.put64(g.user, g.insert + RING_SIZE + 8);
    w.ring(1);
    w.sim.advance(us(100));
    w.expect(&[insert]);
    w.put64(g.user, g.insert);

    // EXTRACT_INIT left at zero replays the ring.
    w.change(0, TERMINATE);
    w.program(0, &g, START, 15);
    w.put64(g.user + 8, 0);
    w.ring(0);
    w.wait_state(0, START);
    w.expect(&[extract, insert]);
}

#[test]
fn bad_queue_pages() {
    let mut w = booted();
    let mut g = w.group(1);
    g.user = w.share(0x2000, WB);
    w.program(0, &g, START, 15);
    w.ring(0);
    w.wait_word(World::cs_out(0), 1 << 30, 1 << 30);
    assert_eq!(w.get(World::cs_out(0) + 0x84), 0x40, "CS_CONFIG_FAULT");
    assert!(
        w.violations()
            .contains(&Violation::QueueConfig { group: 0, queue: 0 })
    );
}

#[test]
fn blocked_queues_report_what_they_wait_for() {
    let (mut w, mut g) = running();
    let sync = SYNC + 0x20;
    w.submit(
        0,
        &mut g,
        &[
            asm::mov48(0, sync),
            asm::mov48(2, 0x1_0000_0004),
            asm::sync_wait(true, 0, 2, Condition::Gt, false),
        ],
    );
    w.sim.advance(us(200));
    w.change(0, SUSPEND);
    let out = World::cs_out(0);
    // Sync wait, 64 bits, greater than.
    assert_eq!(w.get(out + 0x48), 1 << 31 | 1 << 30 | 1 << 24);
    assert_eq!(w.get64(out + 0x50), sync);
    assert_eq!((w.get(out + 0x58), w.get(out + 0x64)), (4, 1));
    assert_eq!((w.get(out + 0x5c), w.get(out + 0x60)), (0, 3));
    assert_eq!(w.get64(g.user + 0x1000), g.insert - 8);

    // The host signals, and has to resume the group itself.
    g.sync.write_u64_le(0x20, 0x1_0000_0005);
    g.sync.sync_for_device(0x20, 8);
    w.sim.advance(us(10_000));
    assert_ne!(w.get(g.user + 0x1000), g.insert as u32);
    w.start(0, &g, RESUME);
    w.drained(&g);
    w.clean();
}

#[test]
fn groups_wake_each_other() {
    let mut w = booted();
    let (mut a, mut b) = (w.group(1), w.group(2));
    // Both see a's sync page.
    w.lock(2, SYNC, SYNC + 1);
    b.tables.map(&w.sim, SYNC, &a.sync, RW | NC << 2);
    w.unlock(2);
    w.start(0, &a, START);
    w.start(1, &b, START);
    w.submit(
        0,
        &mut a,
        &[
            asm::mov48(0, SYNC),
            asm::mov48(2, 1),
            asm::sync_wait(true, 0, 2, Condition::Ge, false),
        ],
    );
    w.sim.advance(us(500));
    assert_ne!(w.get(a.user + 0x1000), a.insert as u32);
    w.submit(1, &mut b, &count(0));
    w.drained(&a);
    w.clean();
}

#[test]
fn status_updates() {
    let (mut w, mut g) = running();
    w.submit(
        0,
        &mut g,
        &[
            asm::mov48(0, SYNC),
            asm::mov32(2, 1),
            asm::sync_wait(false, 0, 2, Condition::Ge, false),
        ],
    );
    w.sim.advance(us(200));
    assert_eq!(w.get(World::cs_out(0) + 0x60), 0, "not refreshed by itself");
    let bit = w.toggle(World::csg_in(0), World::csg_out(0), 1 << 5);
    w.toggle(GLB_IN + 8, GLB_OUT + 8, 1);
    w.ring(0);
    w.wait_word(World::csg_out(0), 1 << 5, bit);
    assert_eq!(w.get(World::cs_out(0) + 0x60), 3);
    assert_eq!(w.get(World::csg_out(0) + 0x18), 1, "idle");
    w.clean();
}

#[test]
fn idle_events() {
    let (mut w, mut g) = running();
    let event = 1 << 26;
    let old = w.get(GLB_OUT) & event;
    assert!(w.poll_word(GLB_OUT, event, old ^ event, us(2000)));
    let bits = w.get(GLB_IN) ^ event;
    w.put(GLB_IN, bits);
    // Not again without work in between.
    w.sim.advance(us(5000));
    assert_eq!((w.get(GLB_OUT) ^ w.get(GLB_IN)) & event, 0);
    w.submit(0, &mut g, &count(0));
    w.sim.advance(us(5000));
    assert_eq!((w.get(GLB_OUT) ^ w.get(GLB_IN)) & event, event);
    w.clean();
}

#[test]
fn queue_interrupts_need_the_handshake() {
    let (mut w, mut g) = running();
    let (input, output) = (World::csg_in(0), World::csg_out(0));
    let pending = |w: &World| w.get(output + 0xc) ^ w.get(input + 0xc);
    // Settle everything so far.
    let settle = |w: &mut World| {
        w.w(JOB_IRQ_CLEAR, !0);
        w.put(input + 0xc, w.get(output + 0xc));
        let events = 0xf000_0000;
        let csg = w.get(input) & !events | w.get(output) & events;
        w.put(input, csg);
        let cs = w.get(World::cs_in(0)) & !0xcc00_0000 | w.get(World::cs_out(0)) & 0xcc00_0000;
        w.put(World::cs_in(0), cs);
    };
    w.sim.advance(us(5000));
    settle(&mut w);
    assert_eq!(w.r(JOB_IRQ_RAWSTAT), 0);
    let fault = Injection::QueueFault {
        group: 0,
        queue: 0,
        kind: 0x58,
    };
    w.inject(fault);
    assert_eq!((w.r(JOB_IRQ_RAWSTAT), pending(&w)), (1, 1));
    assert_eq!(w.get(World::cs_out(0) + 0x80), 0x58);
    // IRQ_ACK forgotten: the next event does not interrupt.
    let ack = w.get(input + 0xc);
    settle(&mut w);
    w.put(input + 0xc, ack);
    w.inject(fault);
    assert_eq!(w.r(JOB_IRQ_RAWSTAT), 0);
    settle(&mut w);

    // An event right when the handler clears. Whoever reads the memory
    // first misses it.
    w.inject(Injection::EventAtIrqClear);
    w.inject(fault);
    let before = pending(&w);
    w.w(JOB_IRQ_CLEAR, !0);
    assert_eq!((w.r(JOB_IRQ_RAWSTAT), before, pending(&w)), (0, 0, 1));
    settle(&mut w);
    w.submit(0, &mut g, &count(0));
    w.drained(&g);
    w.clean();
}

#[test]
fn slot_requests_that_time_out() {
    let (mut w, g) = running();
    w.inject(Injection::IgnoreGroup { group: 0, bits: 7 });
    w.state(0, SUSPEND);
    w.ring(0);
    assert!(!w.poll_word(World::csg_out(0), 7, SUSPEND, us(100_000)));
    w.model(mali_csf_model::Model::heal);
    w.change(0, TERMINATE);
    drop(g);
    w.clean();
}

#[test]
fn halting_with_groups() {
    let (mut w, _g) = running();
    w.halt();
    w.expect(&[Violation::HaltWithGroups(1)]);
}

#[test]
fn lost_job_interrupts() {
    let (mut w, mut g) = running();
    w.sim.advance(us(5000));
    w.w(JOB_IRQ_CLEAR, !0);
    let ack = w.get(World::csg_out(0));
    w.put(World::csg_in(0), ack & 0xf000_0000 | START);
    w.inject(Injection::LoseInterrupts(Line::Job, 2));
    w.submit(0, &mut g, &count(0));
    w.drained(&g);
    assert_eq!(w.r(JOB_IRQ_RAWSTAT), 0);
    assert_ne!(w.get(World::csg_out(0)), ack, "the event is in memory");
    assert!(!w.sim.with_device(|m, _| m.vector_asserted(0)));
}

#[test]
fn a_flushed_group_survives_a_gpu_reset() {
    let (mut w, mut g) = running();
    w.submit(0, &mut g, &[asm::mov48(0, SYNC), asm::mov48(2, 3)]);
    w.drained(&g);
    w.change(0, SUSPEND);
    w.flush(FLUSH_ALL);
    // The MCU dies with everything on its slots, so it is loaded again.
    w.reset();
    w.l2_on();
    w.load_firmware();
    w.enable_space(0, w.mcu.root());
    assert!(w.boot());
    w.init_global();
    w.enable_space(1, g.tables.root());
    w.push(&mut g, &[asm::sync_add(true, 0, 2, false)]);
    w.start(0, &g, RESUME);
    w.drained(&g);
    assert_eq!(World::sync_value(&g, 0), 3);
    w.clean();
}
