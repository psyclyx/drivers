//! Address spaces, seen by command streams.
mod common;

use common::*;
use hw::{DmaBuffer, time::us};
use mali_csf_model::{
    Injection, Line, Violation,
    asm::{self, bytes},
};

/// A world with a group on slot 0, address space 1.
fn world() -> (World, Group) {
    let mut w = booted();
    let g = w.group(1);
    w.start(0, &g, START);
    (w, g)
}

/// Instructions that store `value` at `va`.
fn store(va: u64, value: u32) -> [u64; 3] {
    [
        asm::mov48(0, va),
        asm::mov32(2, value),
        asm::store(2, 0, 1, 0),
    ]
}

/// Edit a leaf the right way.
fn edit(w: &World, g: &mut Group, va: u64, pte: u64) {
    w.lock(g.space, va, va + 0x1000);
    g.tables.set(&w.sim, va, pte);
    w.unlock(g.space);
}

#[test]
fn stores_reach_memory_after_a_flush() {
    let (mut w, mut g) = world();
    w.submit(0, &mut g, &store(DATA + 8, 0x1234));
    w.drained(&g);
    g.data.sync_for_cpu(0, 64);
    assert_eq!(g.data.read_u32_le(8), 0);
    w.flush(CLEAN_ALL);
    g.data.sync_for_cpu(0, 64);
    assert_eq!(g.data.read_u32_le(8), 0x1234);
    w.clean();
}

#[test]
fn mapping_under_a_lock() {
    let (mut w, mut g) = world();
    let page = w.sim.alloc(4096, 4096);
    let va = DATA + 0x1000;
    w.lock(1, va, va + 0x1000);
    // The region is 32 KiB at least, so its neighbours wait as well.
    w.submit(0, &mut g, &store(DATA, 1));
    w.sim.advance(us(1000));
    assert_ne!(w.get(g.user + 0x1000), g.insert as u32);
    g.tables.map(&w.sim, va, &page, RW | NC << 2);
    w.unlock(1);
    w.drained(&g);
    w.submit(0, &mut g, &store(va, 5));
    w.drained(&g);
    page.sync_for_cpu(0, 4);
    assert_eq!(page.read_u32_le(0), 5);
    w.clean();
}

#[test]
fn edits_without_invalidation_leave_stale_translations() {
    let (mut w, mut g) = world();
    let va = DATA + 0x1000;
    // A failed walk is remembered.
    w.submit(0, &mut g, &store(va, 5));
    assert!(w.poll(MMU_IRQ_RAWSTAT, 2, 2, us(1000)));
    let page = w.sim.alloc(4096, 4096);
    g.tables.map(&w.sim, va, &page, RW | NC << 2);
    w.sim.advance(us(1000));
    w.clean();
    // Released with a region that misses the page.
    w.w(MMU_IRQ_CLEAR, 2);
    w.lock(1, SYNC, SYNC + 0x1000);
    w.unlock(1);
    w.sim.advance(us(200));
    w.expect(&[Violation::StaleTranslation { slot: 1, va }]);
    // And properly.
    w.lock(1, va, va + 0x1000);
    w.unlock(1);
    w.drained(&g);
    w.clean();

    // Unmapping without a lock: the old page is still written.
    g.tables.set(&w.sim, va, 0);
    w.submit(0, &mut g, &store(va, 6));
    w.drained(&g);
    page.sync_for_cpu(0, 4);
    assert_eq!(page.read_u32_le(0), 6);
    w.expect(&[Violation::StaleTranslation { slot: 1, va }]);
}

#[test]
fn table_walks_go_through_l2() {
    let (mut w, mut g) = world();
    let va = DATA + 0x1000;
    let page = w.sim.alloc(4096, 4096);
    // Bring the line of the entry into L2 by using its neighbour.
    w.submit(0, &mut g, &store(DATA, 1));
    w.drained(&g);
    w.lock(1, va, va + 0x1000);
    g.tables.map(&w.sim, va, &page, RW | NC << 2);
    w.command(1, UNLOCK);
    w.submit(0, &mut g, &store(va, 5));
    assert!(w.poll(MMU_IRQ_RAWSTAT, 2, 2, us(1000)));
    w.expect(&[Violation::StaleTranslation { slot: 1, va }]);
    // FLUSH_PT takes L2 along.
    w.command(1, FLUSH_PT);
    w.drained(&g);
    w.clean();
}

#[test]
fn unclean_tables() {
    let (mut w, mut g) = world();
    let va = DATA + 0x1000;
    let page = w.sim.alloc(4096, 4096);
    w.lock(1, va, va + 0x1000);
    let (table, at) = g.tables.entry(&w.sim, va, 3);
    g.tables.pages[table].write_u64_le(at, page.bus_addr().0 | RW | NC << 2);
    w.unlock(1);
    w.submit(0, &mut g, &store(va, 5));
    assert!(w.poll(MMU_IRQ_RAWSTAT, 2, 2, us(1000)));
    let entry = pa(&g.tables.pages[table], at as u64);
    w.expect(&[Violation::UncleanPageTable(entry)]);
}

#[test]
fn lock_regions() {
    let (w, _g) = world();
    assert_eq!(World::lockaddr(0x4_f000, 0x5_1000), 0x4_0000 | 16);
    let at = space_regs(1) + 0x10;
    // 4 KiB.
    w.w64(at, DATA | 0xb);
    w.command(1, LOCK);
    let bad = |lockaddr| Violation::LockRegion { slot: 1, lockaddr };
    w.expect(&[bad(DATA | 0xb)]);
    // Architecture 12's skip levels.
    w.w64(at, DATA | 0xe | 1 << 6);
    w.command(1, LOCK);
    w.expect(&[bad(DATA | 0xe | 1 << 6)]);

    w.lock(1, DATA, DATA + 0x1000);
    w.command(1, LOCK);
    w.expect(&[Violation::NestedLock(1)]);
    w.w64(at, World::lockaddr(SYNC, SYNC + 0x1000));
    w.command(1, UNLOCK);
    w.expect(&[Violation::UnlockElsewhere(1)]);
}

#[test]
fn commands_at_the_wrong_time() {
    let (mut w, g) = world();
    let command = space_regs(1) + 0x18;
    w.w64(space_regs(1) + 0x10, World::lockaddr(DATA, DATA + 1));
    w.w(command, LOCK);
    w.w(command, UNLOCK);
    w.expect(&[Violation::AsCommandWhileBusy(1)]);
    w.wait(space_regs(1) + 0x28, 1, 0);
    w.command(1, UPDATE);
    w.expect(&[Violation::UpdateWhileLocked(1)]);
    w.command(1, FLUSH_MEM);
    w.expect(&[Violation::FlushMem(1)]);

    w.enable_space(0, w.mcu.root());
    w.expect(&[Violation::As0WhileMcuRuns]);
    w.enable_space(1, w.mcu.root());
    w.expect(&[Violation::AsReusedOnSlot(1)]);

    w.change(0, TERMINATE);
    w.disable_space(1);
    drop(g);
    w.suspend();
    w.clean();
    w.w(command, UPDATE);
    w.expect(&[Violation::MmuWhileL2Off(1)]);
}

#[test]
fn no_commands_while_the_core_mask_changes() {
    let (mut w, _g) = world();
    w.put64(GLB_IN + 0x18, 0x11);
    let bits = w.toggle(GLB_IN, GLB_OUT, 1 << 2);
    w.ring(0);
    w.lock(1, DATA, DATA + 1);
    w.unlock(1);
    w.expect(&[Violation::MmuDuringCoreMaskChange(1)]);
    w.wait_word(GLB_OUT, 1 << 2, bits);
    w.lock(1, DATA, DATA + 1);
    w.unlock(1);
    w.clean();
}

#[test]
fn unlocking_waits_for_core_transitions() {
    let (mut w, mut g) = world();
    g.data.write_bytes(
        0,
        &asm::Job {
            address: DATA + 64,
            value: 1,
            micros: 1,
            fault: 0,
        }
        .bytes(),
    );
    g.data.sync_for_device(0, 24);
    w.lock(1, SYNC, SYNC + 1);
    w.flush(FLUSH_ALL);
    w.submit(0, &mut g, &[asm::mov48(0, DATA), asm::run_compute(0, 1)]);
    while w.r(SHADER_PWRTRANS) == 0 {
        w.sim.advance(us(1));
    }
    w.command(1, UNLOCK);
    w.expect(&[Violation::UnlockDuringCoreTransition(1)]);
}

#[test]
fn a_stuck_slot() {
    let (w, _g) = world();
    w.inject(Injection::StickAs(1));
    w.w64(space_regs(1) + 0x10, World::lockaddr(DATA, DATA + 1));
    w.w(space_regs(1) + 0x18, LOCK);
    assert!(!w.poll(space_regs(1) + 0x28, 1, 0, us(200_000)));
    w.reset();
    w.l2_on();
    w.lock(1, DATA, DATA + 1);
    w.command(1, UNLOCK);
    w.clean();
}

#[test]
fn faults() {
    let (mut w, mut g) = world();
    // A write to a read-only page.
    let at = pa(&g.data, 0);
    edit(&w, &mut g, DATA, at | RW | CACHED | 1 << 7);
    w.submit(0, &mut g, &store(DATA + 0x10, 1));
    assert!(w.poll(MMU_IRQ_RAWSTAT, 2, 2, us(1000)));
    assert!(w.model(|m| m.line(Line::Mmu)));
    let regs = space_regs(1);
    assert_eq!(w.r(regs + 0x1c) & 0x3ff, 0x3cb, "permission, write");
    assert_eq!(w.r(regs + 0x20), (DATA + 0x10) as u32);
    // The queue waits for the host, who disables the slot: it dies with a
    // bus fault that says nothing about the cause.
    assert_eq!(w.get(World::cs_out(0)) >> 30 & 1, 0);
    w.disable_space(1);
    w.wait_word(World::cs_out(0), 1 << 30, 1 << 30);
    assert_eq!(w.get(World::cs_out(0) + 0x84), 0x48);
    w.clean();
}

#[test]
fn attributes_and_leaf_bits() {
    let (mut w, mut g) = world();
    let at = pa(&g.data, 0);
    let leaf = at | RW | CACHED;
    edit(&w, &mut g, DATA, leaf | 3 << 59);
    w.submit(0, &mut g, &store(DATA, 1));
    w.drained(&g);
    assert_eq!(w.model(|m| m.pbha(1, DATA)), Some(3));
    let stale = Violation::StalePbha {
        slot: 1,
        va: DATA,
        pbha: 3,
    };
    w.expect(&[stale]);
    // The partition exists: fine. kbase's page count bits are, too.
    w.model(|m| m.allow_pbha(3, true));
    edit(&w, &mut g, DATA, leaf | 3 << 59 | 9 << 55);
    w.submit(0, &mut g, &store(DATA, 1));
    w.drained(&g);
    w.clean();
    // Access flag clear.
    edit(&w, &mut g, DATA, leaf & !(1 << 10));
    w.submit(0, &mut g, &store(DATA, 1));
    assert!(w.poll(MMU_IRQ_RAWSTAT, 2, 2, us(1000)));
    assert_eq!(w.r(space_regs(1) + 0x1c) & 0xff, 0xdb);

    // Write-back with CPU coherency, which this system does not have.
    let regs = space_regs(2);
    w.w64(regs, g.tables.root());
    w.w64(regs + 8, 0x4c4c_4c4c_4c4c_4c98);
    w.w64(regs + 0x30, 0x4200_01c6);
    w.command(2, UPDATE);
    w.expect(&[Violation::CoherentMemattr { slot: 2, index: 0 }]);
    w.w64(regs + 0x30, 0x4200_01c8);
    w.command(2, UPDATE);
    assert!(w.violations().contains(&Violation::Transcfg(2)));
}

#[test]
fn blocks_work_and_are_reported() {
    let (mut w, mut g) = world();
    let big = w.sim.alloc(0x20_0000, 0x20_0000);
    let va = 0x4000_0000;
    let (table, at) = g.tables.entry(&w.sim, va, 2);
    let pte = big.bus_addr().0 | (RW & !3) | 1 | NC << 2;
    w.lock(1, va, va + 0x20_0000);
    g.tables.pages[table].write_u64_le(at, pte);
    g.tables.pages[table].sync_for_device(at, 8);
    w.unlock(1);
    w.submit(0, &mut g, &store(va + 0x1_2340, 7));
    w.drained(&g);
    big.sync_for_cpu(0x1_2340, 4);
    assert_eq!(big.read_u32_le(0x1_2340), 7);
    let va = va + 0x1_2000;
    w.expect(&[Violation::BlockMapping { slot: 1, va }]);
}

#[test]
fn memory_goes_back_after_disable_and_flush() {
    let (mut w, mut g) = world();
    w.submit(0, &mut g, &store(DATA, 1));
    w.drained(&g);
    w.change(0, TERMINATE);
    let page = pa(&g.data, 0);
    let release = |w: &World| w.sim.with_device(|m, cx| m.release(cx, bus(page), 4096));
    release(&w);
    w.expect(&[
        Violation::FreedBeforeFlush(page),
        Violation::FreedWhileMapped { slot: 1, pa: page },
    ]);
    // Without the flush the line lands in its new owner's data.
    g.data.write_u32_le(4, 99);
    g.data.sync_for_device(4, 4);
    w.disable_space(1);
    w.expect(&[Violation::WritebackOverCpu(page)]);
    release(&w);
    let tables = pa(&g.tables.pages[1], 0);
    w.sim.with_device(|m, cx| m.release(cx, bus(tables), 4096));
    w.clean();
}

#[test]
fn stage_two_denial_is_a_bus_fault() {
    let (mut w, mut g) = world();
    let denied = pa(&g.sync, 0);
    w.sim.with_bus(|b| {
        b.set_dma_route(move |request, _| {
            (!(denied..denied + 4096).contains(&request.addr.0)).then_some(request)
        });
    });
    w.submit(0, &mut g, &store(SYNC, 1));
    w.wait_word(World::cs_out(0), 1 << 30, 1 << 30);
    // A write with a valid address, slot 1.
    assert_eq!(w.r(GPU_FAULT_STATUS) & 0xffff, 0x1f80);
    assert_eq!(w.r(MMU_IRQ_RAWSTAT), 0);
    w.clean();
}

#[test]
fn programs_are_data_too() {
    // The user's stream is cached: a rewrite needs an invalidation, which
    // is what the flush number decides about.
    let (mut w, mut g) = world();
    let fill = |g: &mut Group, value: u32| {
        let code = bytes(&store(SYNC + 0x100, value));
        g.stream.write_bytes(0, &code);
        g.stream.sync_for_device(0, code.len());
    };
    let result = |w: &World, g: &Group| {
        w.drained(g);
        g.sync.sync_for_cpu(0x100, 4);
        g.sync.read_u32_le(0x100)
    };
    fill(&mut g, 1);
    w.submit(0, &mut g, &job(STREAM, 24, 0, SYNC));
    assert_eq!(result(&w, &g), 1);
    fill(&mut g, 2);
    let id = w.r(LATEST_FLUSH);
    w.submit(0, &mut g, &job(STREAM, 24, id, SYNC));
    assert_eq!(result(&w, &g), 2, "no flush since: this one happens");
    w.clean();
    // Read too early: the flush between makes the job skip its own.
    let early = w.r(LATEST_FLUSH);
    w.submit(0, &mut g, &job(STREAM, 24, 0, SYNC));
    assert_eq!(result(&w, &g), 2);
    fill(&mut g, 3);
    w.submit(0, &mut g, &job(STREAM, 24, early, SYNC));
    assert_eq!(result(&w, &g), 2, "stale");
    assert!(
        w.violations()
            .contains(&Violation::StaleLine(pa(&g.stream, 8)))
    );
    assert_eq!(World::sync_value(&g, 0), 4);
}

#[test]
fn cores_share_cached_memory_only_if_told() {
    let (mut w, mut g) = world();
    // The job writes to the page that describes it.
    let job = asm::Job {
        address: DATA + 0x100,
        value: 1,
        micros: 10,
        fault: 0,
    };
    g.data.write_bytes(0, &job.bytes());
    g.data.sync_for_device(0, 64);
    let code = [
        asm::mov48(0, DATA),
        asm::run_compute(0, 1),
        asm::wait(asm::ALL_SCOREBOARDS),
    ];
    let leaf = pa(&g.data, 0) | RW;
    let missing = Violation::NotShareable { slot: 1, va: DATA };
    for (shareability, violations) in [(0, vec![missing]), (2, vec![]), (3, vec![])] {
        edit(&w, &mut g, DATA, leaf | WB << 2 | shareability << 8);
        w.submit(0, &mut g, &code);
        w.drained(&g);
        w.expect(&violations);
    }
    // There is nothing to share about memory that is in no cache.
    w.flush(FLUSH_ALL);
    edit(&w, &mut g, DATA, leaf | NC << 2);
    w.submit(0, &mut g, &code);
    w.drained(&g);
    w.clean();
}
