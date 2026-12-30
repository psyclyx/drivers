//! What queues do with instructions, good and bad ones.
mod common;

use common::*;
use hw::{DmaBuffer, time::us};
use mali_csf_model::{
    Injection, Violation,
    asm::{self, Condition, Job},
};

const FAULT: u32 = 1 << 31;
const FATAL: u32 = 1 << 30;
const TILER_OOM: u32 = 1 << 26;
const PROGRESS: u32 = 1 << 31;

fn running() -> (World, Group) {
    let mut w = booted();
    let g = w.group(1);
    w.start(0, &g, START);
    w.clean();
    (w, g)
}

/// Is an event raised and not acknowledged?
fn raised(w: &World, bit: u32) -> bool {
    (w.get(World::cs_out(0)) ^ w.get(World::cs_in(0))) & bit != 0
}
#[track_caller]
fn wait_event(w: &World, bit: u32) {
    let end = w.sim.now() + us(50_000);
    while !raised(w, bit) {
        assert!(w.sim.now() < end, "no event {bit:#x}");
        w.sim.advance(us(10));
    }
}

fn put_job(g: &mut Group, at: usize, job: Job) {
    g.data.write_bytes(at, &job.bytes());
    g.data.sync_for_device(at, 24);
}

fn put_stream(g: &mut Group, code: &[u64]) -> u32 {
    let code = asm::bytes(code);
    g.stream.write_bytes(0, &code);
    g.stream.sync_for_device(0, code.len());
    code.len() as u32
}

fn call(size: u32) -> [u64; 3] {
    [asm::mov48(0, STREAM), asm::mov32(2, size), asm::call(0, 2)]
}

#[test]
fn compute_work_powers_cores_and_holds_a_scoreboard_entry() {
    let (mut w, mut g) = running();
    let job = Job {
        address: DATA + 0x100,
        value: 0xabcd,
        micros: 300,
        fault: 0,
    };
    put_job(&mut g, 0, job);
    w.submit(
        0,
        &mut g,
        &[
            asm::mov48(0, DATA),
            asm::run_compute(0, 3),
            asm::wait(1 << 3),
            asm::mov32(5, 0),
            asm::flush_cache2(0x233, 5, 0),
            asm::wait(asm::ALL_SCOREBOARDS),
        ],
    );
    w.sim.advance(us(200));
    assert_eq!(w.model(|m| m.shaders_ready()), 0x0111_1111);
    let bit = w.toggle(World::csg_in(0), World::csg_out(0), 1 << 5);
    w.toggle(GLB_IN + 8, GLB_OUT + 8, 1);
    w.ring(0);
    w.wait_word(World::csg_out(0), 1 << 5, bit);
    let out = World::cs_out(0);
    assert_eq!(
        (w.get(out + 0x5c), w.get(out + 0x60)),
        (8, 1),
        "waits on it"
    );
    w.drained(&g);
    g.data.sync_for_cpu(0x100, 4);
    assert_eq!(g.data.read_u32_le(0x100), 0xabcd);
    // Idle cores go off after the timer.
    w.sim.advance(us(11_000));
    assert_eq!(w.model(|m| m.shaders_ready()), 0);
    w.clean();
}

#[test]
fn loads_and_timestamps() {
    let (mut w, mut g) = running();
    g.sync.write_u32_le(0x40, 77);
    g.sync.sync_for_device(0x40, 4);
    w.submit(
        0,
        &mut g,
        &[
            asm::mov48(0, SYNC),
            asm::load(4, 0, 1, 0x40),
            asm::store(4, 0, 1, 0x80),
            asm::store_state(0, 0),
            asm::mov48(0, SYNC + 0x100),
            asm::mov32(6, 3),
            asm::sync_set(false, 0, 6, false),
        ],
    );
    w.drained(&g);
    g.sync.sync_for_cpu(0, 0x200);
    assert_eq!(g.sync.read_u32_le(0x80), 77);
    assert_eq!(g.sync.read_u32_le(0x100), 3);
    let now = u128::from(w.r(0x98));
    let then = u128::from(g.sync.read_u64_le(0));
    assert!(then > 0 && then <= now);
    w.clean();
}

#[test]
fn a_fault_reaches_the_sync_object_and_stops_at_the_barrier() {
    let (mut w, mut g) = running();
    put_job(
        &mut g,
        0,
        Job {
            address: DATA,
            value: 0,
            micros: 1,
            fault: 0x58,
        },
    );
    let good = Job {
        address: DATA + 0x80,
        value: 9,
        micros: 1,
        fault: 0,
    };
    put_job(&mut g, 0x40, good);
    let size = put_stream(
        &mut g,
        &[
            asm::mov48(0, DATA),
            asm::run_compute(0, 1),
            asm::wait(2),
            // Dropped: the stream is in the error state.
            asm::mov48(0, DATA + 0x40),
            asm::run_compute(0, 1),
            asm::wait(2),
        ],
    );
    w.submit(0, &mut g, &job(STREAM, size, 0, SYNC));
    w.drained(&g);
    assert!(raised(&w, FAULT) && !raised(&w, FATAL));
    assert_eq!(w.get(World::cs_out(0) + 0x80), 0x58);
    assert_eq!(World::sync_value(&g, 0), 1);
    assert_eq!(g.sync.read_u32_le(8), 0x58, "status");
    w.flush(CLEAN_ALL);
    g.data.sync_for_cpu(0x80, 4);
    assert_eq!(g.data.read_u32_le(0x80), 0);

    // The next job is not affected.
    w.submit(
        0,
        &mut g,
        &[asm::mov48(0, DATA + 0x40), asm::run_compute(0, 1)],
    );
    w.sim.advance(us(500));
    w.flush(CLEAN_ALL);
    g.data.sync_for_cpu(0x80, 4);
    assert_eq!(g.data.read_u32_le(0x80), 9);
    // Waiting for the broken object spreads the fault.
    w.put(World::cs_in(0), w.get(World::cs_in(0)) ^ FAULT);
    w.submit(
        0,
        &mut g,
        &[
            asm::mov48(0, SYNC),
            asm::mov48(2, 1),
            asm::sync_wait(true, 0, 2, Condition::Ge, false),
        ],
    );
    wait_event(&w, FAULT);
    assert_eq!(w.get(World::cs_out(0) + 0x80), 0x4b);
    w.clean();
}

#[test]
fn fatal_errors_stop_the_queue() {
    let fatal = |code: &[u64], kind: u32| {
        let (mut w, mut g) = running();
        w.submit(0, &mut g, code);
        wait_event(&w, FATAL);
        assert_eq!(w.get(World::cs_out(0) + 0x84), kind);
        let at = w.get(g.user + 0x1000);
        w.submit(0, &mut g, &[asm::nop()]);
        w.sim.advance(us(1000));
        assert_eq!(w.get(g.user + 0x1000), at);
        (w, g)
    };
    let (w, _g) = fatal(&[asm::nop(), asm::illegal()], 0x49);
    assert_eq!(w.get64(World::cs_out(0) + 0x90), RING + 8);
    fatal(&[asm::mov32(96, 0)], 0x49);
    // A stream that calls itself.
    let (mut w, mut g) = running();
    let size = put_stream(&mut g, &call(24));
    w.submit(0, &mut g, &call(size));
    wait_event(&w, FATAL);
    assert_eq!(w.get(World::cs_out(0) + 0x84), 0x4a);
}

#[test]
fn work_without_an_endpoint() {
    let mut w = booted();
    let mut g = w.group(1);
    put_job(
        &mut g,
        0,
        Job {
            address: DATA,
            value: 0,
            micros: 1,
            fault: 0,
        },
    );
    w.program(0, &g, START, 15);
    w.put(World::csg_in(0) + 0x34, 15 << 28);
    w.ring(0);
    w.wait_state(0, START);
    w.submit(0, &mut g, &[asm::mov48(0, DATA), asm::run_compute(0, 0)]);
    wait_event(&w, FATAL);
    assert_eq!(w.get(World::cs_out(0) + 0x84), 0x44);
}

#[test]
fn hung_shaders_time_out_and_cannot_be_suspended() {
    let (mut w, mut g) = running();
    let job = Job {
        address: DATA,
        value: 0,
        micros: Job::FOREVER,
        fault: 0,
    };
    put_job(&mut g, 0, job);
    w.submit(0, &mut g, &[asm::mov48(0, DATA), asm::run_compute(0, 0)]);
    let csg = World::csg_out(0);
    let old = w.get(csg) & PROGRESS;
    assert!(!w.poll_word(csg, PROGRESS, old ^ PROGRESS, us(2_900_000)));
    assert!(w.poll_word(csg, PROGRESS, old ^ PROGRESS, us(200_000)));
    w.state(0, SUSPEND);
    w.ring(0);
    assert!(!w.poll_word(csg, 7, SUSPEND, us(100_000)));
    w.change(0, TERMINATE);
    w.clean();
}

#[test]
fn what_outlives_the_eviction_time_is_killed() {
    let (mut w, mut g) = running();
    // 1 s, in units of 1024 ticks.
    w.put(GLB_IN + 0x90, 24_000);
    w.toggle(GLB_IN, GLB_OUT, 1 << 16);
    w.ring(0);
    let forever = Job {
        address: DATA,
        value: 0,
        micros: Job::FOREVER,
        fault: 0,
    };
    put_job(&mut g, 0, forever);
    w.submit(0, &mut g, &[asm::mov48(0, DATA), asm::run_compute(0, 0)]);
    w.sim.advance(us(1000));
    let csg = World::csg_out(0);
    w.state(0, SUSPEND);
    w.ring(0);
    assert!(!w.poll_word(csg, 7, SUSPEND, us(990_000)));
    assert!(!raised(&w, FAULT));
    assert!(w.poll_word(csg, 7, SUSPEND, us(20_000)));
    // CS_FAULT, and no CS_FATAL.
    assert!(raised(&w, FAULT) && !raised(&w, FATAL));
    assert_eq!(w.get(World::cs_out(0) + 0x80), 0x69);
    // It can go on.
    w.start(0, &g, RESUME);
    w.submit(0, &mut g, &[asm::error_barrier(), asm::nop()]);
    w.sim.advance(us(1000));
    assert_eq!(w.get(g.user + 0x1000), g.insert as u32);
    w.change(0, TERMINATE);
    w.clean();
}

#[test]
fn an_endless_stream_is_not_noticed_but_can_be_suspended() {
    let (mut w, mut g) = running();
    let size = put_stream(&mut g, &[asm::nop(), asm::branch(-2)]);
    w.submit(0, &mut g, &call(size));
    let csg = World::csg_out(0);
    let old = w.get(csg) & PROGRESS;
    assert!(!w.poll_word(csg, PROGRESS, old ^ PROGRESS, us(5_000_000)));
    w.change(0, SUSPEND);
    w.start(0, &g, RESUME);
    w.sim.advance(us(1000));
    assert_ne!(w.get(g.user + 0x1000), g.insert as u32);
    w.change(0, TERMINATE);
    w.clean();
}

// --- Tiler heap --------------------------------------------------------

/// Physical chunks, mapped at `HEAP`: the context first, then 8 KiB each.
struct Heap {
    dma: Dma,
}

fn chunk(n: u64) -> u64 {
    (HEAP + 0x1000 + n * 0x2000) | (0x2000 >> 12)
}

fn heap(w: &mut World, g: &mut Group) -> Heap {
    let mut dma = w.sim.alloc(0x1_1000, 4096);
    w.lock(1, HEAP, HEAP + 0x1_1000);
    g.tables.map(&w.sim, HEAP, &dma, RW | CACHED);
    w.unlock(1);
    // The first chunk links to the second.
    dma.write_u64_le(0, chunk(0));
    dma.write_u64_le(0x1000, chunk(1));
    dma.sync_for_device(0, dma.len());
    Heap { dma }
}

fn tile(chunks: u32) -> [u64; 5] {
    [
        asm::mov48(0, HEAP),
        asm::heap_set(0),
        asm::mov32(2, chunks),
        asm::run_idvs(2, 2),
        asm::wait(1 << 2),
    ]
}

fn answer(w: &mut World, start: u64) {
    let input = World::cs_in(0);
    w.put64(input + 0x20, start);
    w.put64(input + 0x28, start);
    let ack = w.get(World::cs_out(0)) & TILER_OOM;
    w.put(input, w.get(input) & !TILER_OOM | ack);
    w.announce_queue(0);
}

#[test]
fn heaps_grow_on_request() {
    let (mut w, mut g) = running();
    let h = heap(&mut w, &mut g);
    w.submit(0, &mut g, &tile(4));
    wait_event(&w, TILER_OOM);
    let out = World::cs_out(0);
    let counts = [0xc0, 0xc4, 0xcc].map(|at| w.get(out + at));
    assert_eq!(counts, [1, 0, 0], "one tiler job in flight");
    assert_eq!(w.get64(out + 0xd0), HEAP);
    w.sim.advance(us(5000));
    assert_ne!(w.get(g.user + 0x1000), g.insert as u32);
    answer(&mut w, chunk(2));
    wait_event(&w, TILER_OOM);
    answer(&mut w, chunk(3));
    w.drained(&g);
    assert_eq!(w.model(|m| m.shaders_ready()) & 1, 1);
    // The chunk is dirty in the caches until a flush.
    let at = pa(&h.dma, 0x5040);
    w.sim.with_device(|m, cx| m.release(cx, bus(at), 64));
    assert_eq!(w.violations()[0], Violation::FreedBeforeFlush(at));
}

#[test]
fn an_early_acknowledgement_hands_over_the_old_chunk() {
    let (mut w, mut g) = running();
    let _h = heap(&mut w, &mut g);
    w.submit(0, &mut g, &tile(5));
    wait_event(&w, TILER_OOM);
    answer(&mut w, chunk(2));
    wait_event(&w, TILER_OOM);
    let input = World::cs_in(0);
    w.put(input, w.get(input) ^ TILER_OOM);
    w.announce_queue(0);
    w.sim.advance(us(100));
    w.expect(&[Violation::StaleHeapChunk { group: 0, queue: 0 }]);
}

#[test]
fn no_chunk_fails_the_job() {
    let (mut w, mut g) = running();
    let _h = heap(&mut w, &mut g);
    w.submit(0, &mut g, &tile(3));
    wait_event(&w, TILER_OOM);
    answer(&mut w, 0);
    wait_event(&w, FAULT);
    assert_eq!(w.get(World::cs_out(0) + 0x80), 0x60);
    w.drained(&g);
    w.clean();
}

/// Three chunks are wanted, of which there are two at a time.
#[test]
fn no_chunk_calls_the_handler_of_the_stream() {
    for frees in [true, false] {
        let (mut w, mut g) = running();
        let mut h = heap(&mut w, &mut g);
        // In the context, behind what the tiler has there.
        let handler = [
            asm::mov32(5, 7),
            if frees {
                asm::finish_fragment(6, 8, false)
            } else {
                asm::nop()
            },
        ];
        for (at, i) in (0x800..).step_by(8).zip(handler) {
            h.dma.write_u64_le(at, i);
        }
        h.dma.sync_for_device(0x800, 16);
        let mut all = vec![
            asm::mov48(10, HEAP + 0x800),
            asm::mov32(12, 16),
            asm::on_no_chunk(10, 12),
        ];
        all.extend(tile(3));
        w.submit(0, &mut g, &all);
        wait_event(&w, TILER_OOM);
        answer(&mut w, 0);
        if frees {
            w.drained(&g);
            assert_eq!(w.get(World::cs_out(0) + 0x80), 0);
            let counts = [0xc0, 0xc4, 0xcc].map(|at| w.get(World::cs_out(0) + at));
            assert_eq!(counts[2], 0, "the pass is not over");
        } else {
            wait_event(&w, FAULT);
            assert_eq!(w.get(World::cs_out(0) + 0x80), 0x60);
            w.drained(&g);
        }
        w.clean();
    }
}

#[test]
fn oom_is_told_again_after_a_resume() {
    let (mut w, mut g) = running();
    let _h = heap(&mut w, &mut g);
    w.submit(0, &mut g, &tile(3));
    wait_event(&w, TILER_OOM);
    w.change(0, SUSPEND);
    w.start(0, &g, RESUME);
    wait_event(&w, TILER_OOM);
    answer(&mut w, chunk(2));
    w.drained(&g);
    w.clean();
}

// --- Injected ----------------------------------------------------------

#[test]
fn protected_mode_is_asked_for() {
    let (mut w, mut g) = running();
    w.submit(0, &mut g, &[asm::protected_region()]);
    wait_event(&w, 1 << 27);
    w.change(0, TERMINATE);
    w.clean();
}

#[test]
fn unrecoverable() {
    let (mut w, mut g) = running();
    w.inject(Injection::QueueFatal {
        group: 0,
        queue: 0,
        kind: 0x41,
    });
    assert!(raised(&w, FATAL));
    assert_eq!(w.get(World::cs_out(0) + 0x84), 0x41);
    w.submit(0, &mut g, &[asm::nop()]);
    w.sim.advance(us(1000));
    assert_eq!(w.get(g.user + 0x1000), 0, "dead");
}

#[test]
fn cached_sync_objects_stay_in_the_gpu() {
    let (mut w, mut g) = running();
    w.submit(
        0,
        &mut g,
        &[
            asm::mov48(0, DATA),
            asm::mov48(2, 1),
            asm::sync_add(true, 0, 2, false),
        ],
    );
    w.drained(&g);
    g.data.sync_for_cpu(0, 8);
    assert_eq!(g.data.read_u64_le(0), 0);
    w.expect(&[Violation::CachedSyncObject(DATA)]);
}
