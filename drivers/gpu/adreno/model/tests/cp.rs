//! The command processor: start, ring, streams, tables, caches, interrupts
//! and hangs.
mod common;

use adreno_model::{
    Access, Cause, Client, Injection, Model, ModelConfig, Resume, Stream, Violation as V,
    microcode, pm4::op,
};
use common::*;
use core::time::Duration;

const LONG: Duration = Duration::from_millis(20);

/// Bring up `plan`, submit one empty job, and return what was noticed.
fn found(plan: &Plan) -> (Gpu, Vec<V>) {
    let mut gpu = Gpu::up(plan);
    let space = gpu.space(1);
    gpu.submit(space, &Stream::new().nop(1), 1);
    gpu.run(100 * US);
    let violations = gpu.violations();
    (gpu, violations)
}
/// Run a hostile stream on a clean chip. It must not cause a violation.
fn user(commands: &Stream) -> (Gpu, Space) {
    let mut gpu = Gpu::clean();
    let space = gpu.space(1);
    gpu.submit(space, commands, 1);
    gpu.run(200 * US);
    assert_eq!(gpu.violations(), []);
    (gpu, space)
}

// ---- start -----------------------------------------------------------------

#[test]
fn a_correct_bring_up_and_submission_are_clean() {
    let (gpu, violations) = found(&Plan::default());
    assert_eq!(violations, []);
    assert_eq!(gpu.fence(), 1);
    assert_eq!(gpu.mem(gpu.shadow), gpu.wptr, "WHERE_AM_I came last");
    assert!(gpu.sim.irq_asserted());
    assert_eq!(gpu.rd(INT_STATUS), FLUSH_TS);
    gpu.wr(INT_CLEAR, FLUSH_TS);
    assert!(!gpu.sim.irq_asserted());
    assert!(gpu.idle());
    // The vendor's longer ME_INIT is as good.
    let mut me_init = vec![0x16f, 3, 0x2000_0000, 0, 0, 0, 2];
    me_init.extend([RING as u32, 1, 0, 0]);
    assert_eq!(
        found(&Plan {
            me_init,
            ..Plan::default()
        })
        .1,
        []
    );
}

#[test]
fn wrong_microcode_hangs_without_a_word() {
    let dead = |plan: Plan| {
        let gpu = Gpu::up(&Plan {
            zap: false,
            leave_secure: false,
            ..plan
        });
        gpu.run(LONG);
        assert!(!gpu.idle());
        assert_eq!(gpu.rd(INT_STATUS), 0, "no error is raised");
        gpu.violations()
    };
    assert_eq!(
        dead(Plan {
            skip: 0,
            ..Plan::default()
        }),
        [V::MicrocodeLeadingDword]
    );
    assert_eq!(
        dead(Plan {
            skip: 2,
            ..Plan::default()
        }),
        [V::MicrocodeWrong]
    );
    let refused = V::KernelAccessRefused(Client::Microcode, Access::Execute, SQE);
    assert_eq!(
        dead(Plan {
            sqe: USER | RO | XN,
            ..Plan::default()
        }),
        [refused]
    );
    let injection = Some(Injection::MicrocodeDead);
    assert_eq!(
        dead(Plan {
            injection,
            ..Plan::default()
        }),
        []
    );
}

#[test]
fn old_microcode_cannot_say_where_it_is() {
    let mut cfg = ModelConfig::holi();
    cfg.microcode = microcode(0x18f);
    let (gpu, violations) = found(&Plan {
        cfg,
        ..Plan::default()
    });
    assert!(violations.contains(&V::MicrocodeTooOld));
    assert!(violations.contains(&V::UnknownRingOperation(op::WHERE_AM_I)));
    assert_eq!(gpu.mem(gpu.shadow), 0);
    // The other way to know it.
    let mut cfg = ModelConfig::holi();
    (cfg.microcode[1], cfg.microcode[3]) = (0x016e_e00a, 1);
    assert_eq!(
        found(&Plan {
            cfg,
            ..Plan::default()
        })
        .1,
        []
    );
}

#[test]
fn page_permissions_of_the_kernels_buffers() {
    let first = |plan| found(&plan).1[0];
    let plan = Plan::default;
    let refused = V::KernelAccessRefused;
    assert_eq!(
        first(Plan {
            ring: RO | XN,
            ..plan()
        }),
        refused(Client::Ring, Access::Read, RING)
    );
    assert_eq!(
        first(Plan {
            fence: XN,
            ..plan()
        }),
        refused(Client::Fence, Access::Write, FENCE)
    );
    assert_eq!(
        first(Plan {
            shadow: USER | XN,
            ..plan()
        }),
        V::ShadowNotPrivileged
    );
    assert_eq!(
        first(Plan {
            ring: USER | XN,
            ..plan()
        }),
        V::UserWritable(Client::Ring)
    );
    assert_eq!(
        first(Plan {
            sqe: USER,
            ..plan()
        }),
        V::UserWritable(Client::Microcode)
    );
}

#[test]
fn chip_setup_is_checked_at_the_start() {
    let (_, violations) = found(&Plan {
        address_modes: 11,
        ..Plan::default()
    });
    assert_eq!(violations, [V::AddressMode(0xf810)]);
    let (_, violations) = found(&Plan {
        rb_cntl: 0x20c,
        ..Plan::default()
    });
    assert_eq!(violations[0], V::RptrUpdateWithoutApriv);
    // The automatic update has no privilege, so the shadow refuses it.
    let refused = V::KernelAccessRefused(Client::Shadow, Access::Write, SHADOW);
    assert!(violations.contains(&refused));
}

#[test]
fn me_init_comes_first_and_right() {
    let mut gpu = Gpu::new(&Plan::default());
    gpu.program(&Plan::default());
    gpu.wr(SQE_CNTL, 1);
    gpu.commit(&Stream::new().nop(4).wait_idle());
    gpu.run(100 * US);
    assert_eq!(
        gpu.violations(),
        [V::BeforeInit(u32::from(op::WAIT_FOR_IDLE))]
    );
    let gpu = Gpu::up(&Plan {
        me_init: vec![0x2f, 3],
        zap: false,
        ..Plan::default()
    });
    assert_eq!(gpu.violations(), [V::MeInit]);
}

#[test]
fn secure_mode_ends_with_the_zap_image_after_me_init() {
    let (_, violations) = found(&Plan {
        leave_secure: false,
        ..Plan::default()
    });
    assert_eq!(violations, [V::StillSecure]);
    let (gpu, violations) = found(&Plan {
        zap: false,
        ..Plan::default()
    });
    assert_eq!(violations, [V::SecureExitWithoutZap, V::StillSecure]);
    assert_eq!(gpu.fence(), 0);
    let gpu = Gpu::new(&Plan::default());
    gpu.with(Model::load_zap);
    assert_eq!(gpu.violations(), [V::ZapTooEarly]);
    let injection = Some(Injection::SecureStuck);
    assert_eq!(
        found(&Plan {
            injection,
            ..Plan::default()
        })
        .1,
        [V::StillSecure]
    );
}

#[test]
fn memory_must_be_cleaned_for_the_gpu() {
    use hw::DmaBuffer;
    let mut gpu = Gpu::clean();
    let mut buffer = gpu.sim.alloc(4096, 4096);
    let pa = buffer.bus_addr();
    let space = gpu.space(1);
    gpu.with(|_, cx| map(cx, space.ttbr0, IB, pa, 4096, USER | RO | XN | NG));
    let commands = Stream::new().write(DATA, &[9]);
    buffer.write_bytes(0, &commands.bytes());
    let size = commands.words().len() as u32;
    gpu.commit(&job(space, size, 1));
    gpu.run(100 * US);
    assert_eq!(gpu.violations(), [V::Uncleaned(Client::Stream, IB)]);
    assert_eq!(gpu.mem(space.data), 0, "zeros are no commands");
}

// ---- ring ------------------------------------------------------------------

#[test]
fn packets_and_the_ring_wrap() {
    let mut gpu = Gpu::clean();
    let space = gpu.space(1);
    for seqno in 1..=400 {
        gpu.submit(space, &Stream::new().write(DATA, &[seqno]), seqno);
        gpu.run(50 * US);
        assert_eq!((gpu.fence(), gpu.mem(space.data)), (seqno, seqno));
        assert_eq!(gpu.mem(gpu.shadow), gpu.wptr);
    }
    assert_eq!(gpu.violations(), []);
}

#[test]
fn work_is_not_done_when_the_register_write_returns() {
    let mut gpu = Gpu::clean();
    gpu.commit(&finish(Stream::new(), 1));
    assert_eq!(gpu.fence(), 0);
    assert_ne!(gpu.rd(STATUS) & !1, 0);
    gpu.run(100 * US);
    assert_eq!(gpu.fence(), 1);
}

#[test]
fn ring_misuse() {
    let mut gpu = Gpu::clean();
    gpu.wr(0x800, 0);
    assert_eq!(gpu.violations(), [V::RingChangedWhileRunning]);
    gpu.wr(0x800, RING as u32);
    gpu.violations();
    gpu.commit(&Stream::new().stall().nop(4000));
    gpu.run(10 * US);
    gpu.commit(&Stream::new().nop(4000));
    assert_eq!(gpu.violations(), [], "all but a few dwords");
    gpu.commit(&Stream::new().nop(4000));
    assert_eq!(gpu.violations(), [V::RingOverrun]);

    let gpu = Gpu::clean();
    gpu.wr(RB_WPTR, 8192);
    assert_eq!(gpu.violations(), [V::WptrOutOfRange(8192)]);

    let mut gpu = Gpu::clean();
    gpu.commit(&Stream::new().op(0x7e, &[]));
    gpu.run(10 * US);
    assert_eq!(gpu.violations(), [V::UnknownRingOperation(0x7e)]);
    assert!(gpu.idle(), "skipped");
    gpu.commit(&Stream::new().raw(0x7090_0001));
    gpu.run(10 * US);
    assert_eq!(gpu.violations(), [V::BadRingPacket(0x7090_0001)]);
    assert!(!gpu.idle(), "lost");
}

#[test]
fn ring_commands_are_protected_too() {
    let mut gpu = Gpu::clean();
    gpu.commit(&Stream::new().poke(0x50e, &[1]));
    gpu.run(10 * US);
    assert_eq!(gpu.violations(), [V::ProtectedAccess(0x50e)]);
}

#[test]
fn preemption_is_reported_as_missing() {
    let mut gpu = Gpu::clean();
    let after = finish(Stream::new(), 1);
    let where_am_i = &after.words()[after.words().len() - 3..];
    let commands = where_am_i.iter().fold(
        Stream::new().op(op::CONTEXT_SWITCH_YIELD, &[0; 4]),
        |s, w| s.raw(*w),
    );
    gpu.commit(&commands);
    gpu.run(100 * US);
    let yielded = V::Unsupported(op::CONTEXT_SWITCH_YIELD);
    assert_eq!(gpu.violations(), [yielded, V::YieldThenWhereAmI]);
    assert_eq!(gpu.rd(CP_INT), 1 << 1);
}

// ---- tables ----------------------------------------------------------------

#[test]
fn a_table_switch_needs_the_aperture_and_the_globals() {
    let (gpu, violations) = found(&Plan {
        aperture: false,
        ..Plan::default()
    });
    assert_eq!(violations, [V::ApertureClosed]);
    assert_eq!(gpu.fence(), 0);

    for (iova, client, access) in [
        (SQE, Client::Microcode, Access::Execute),
        (FENCE, Client::Fence, Access::Write),
        (SHADOW, Client::Shadow, Access::Write),
    ] {
        let mut gpu = Gpu::clean();
        let space = gpu.space(1);
        gpu.with(|_, cx| set_leaf(cx, space.ttbr0, iova, 0));
        gpu.submit(space, &Stream::new().nop(1), 1);
        gpu.run(100 * US);
        assert_eq!(
            gpu.violations()[0],
            V::KernelAccessRefused(client, access, iova)
        );
    }
}

#[test]
fn a_stale_translation_survives_the_wrong_invalidation() {
    let mut gpu = Gpu::clean();
    let space = gpu.space(3);
    gpu.submit(space, &Stream::new().write(DATA, &[1]), 1);
    gpu.run(100 * US);
    gpu.with(|m, cx| {
        set_leaf(cx, space.ttbr0, DATA, 0);
        m.mmu.invalidate_page(4, DATA);
        assert_eq!(m.mmu.stale, []);
    });
    gpu.submit(space, &Stream::new().write(DATA, &[2]), 2);
    gpu.run(100 * US);
    assert_eq!(gpu.mem(space.data), 2, "a use after free");
    gpu.with(|m, _| {
        assert_eq!(m.mmu.stale[0].asid, 3);
        m.mmu.stale.clear();
        m.mmu.invalidate_asid(3);
    });
    gpu.submit(space, &Stream::new().write(DATA, &[3]), 3);
    gpu.run(100 * US);
    assert_eq!(gpu.mem(space.data), 2);
    gpu.with(|m, _| {
        assert_eq!(m.mmu.stale, []);
        assert_eq!(m.mmu.faults[0].cause, Cause::Translation(3));
    });
}

#[test]
fn caches_must_not_leak_between_tables() {
    let mut gpu = Gpu::clean();
    let (a, b) = (gpu.space(1), gpu.space(2));
    gpu.sim.with_bus(|bus| {
        bus.write_u32_le(a.data, 0x005e_c2e7);
        bus.write_u32_le(b.data, 0x0b);
    });
    let copy = Stream::new()
        .shade_copy(DATA + 0x100, DATA, 1)
        .flush(DATA + 0x200, 1);
    gpu.submit(a, &copy, 1);
    gpu.run(100 * US);
    assert_eq!(gpu.mem(a.data.offset(0x100)), 0x005e_c2e7);
    // With CACHE_INVALIDATE in the switch, b sees its own data ...
    gpu.submit(b, &copy, 2);
    gpu.run(100 * US);
    assert_eq!(gpu.mem(b.data.offset(0x100)), 0x0b);
    assert_eq!(gpu.violations(), []);
    // ... and without it, that of the other process.
    let size = gpu.load(a, &copy);
    let (lo, hi) = (a.ttbr0 as u32, (a.ttbr0 >> 32) as u32);
    gpu.commit(
        &Stream::new()
            .op(op::SET_PROTECTED_MODE, &[0])
            .op(op::SMMU_TABLE_UPDATE, &[lo, hi, 0, 0])
            .op(op::SET_PROTECTED_MODE, &[1])
            .call(IB, size),
    );
    gpu.run(100 * US);
    assert_eq!(gpu.mem(a.data.offset(0x100)), 0x0b);
    assert_eq!(gpu.violations(), [V::CacheNotInvalidated]);
}

#[test]
fn unwritten_data_must_not_cross_a_switch() {
    let mut gpu = Gpu::clean();
    let (a, b) = (gpu.space(1), gpu.space(2));
    let size = gpu.load(a, &Stream::new().shade(DATA, 1, 7));
    // No fence, so nothing flushes.
    gpu.commit(&switch(a).call(IB, size));
    gpu.submit(b, &Stream::new().nop(1), 2);
    gpu.run(200 * US);
    assert_eq!(gpu.violations(), [V::DirtyCacheAtSwitch]);
    assert_eq!(gpu.mem(a.data), 0);
}

// ---- streams ---------------------------------------------------------------

#[test]
fn shader_data_is_in_memory_only_after_the_flush() {
    let mut gpu = Gpu::clean();
    let space = gpu.space(1);
    let size = gpu.load(space, &Stream::new().shade(DATA, 4, 0xc0de));
    // RB_DONE_TS writes a timestamp, but flushes nothing.
    gpu.commit(
        &switch(space)
            .call(IB, size)
            .timestamp(0x16 | 1 << 31, FENCE, 1),
    );
    gpu.run(100 * US);
    assert_eq!((gpu.fence(), gpu.mem(space.data)), (1, 0));
    assert_eq!(gpu.violations(), [V::FenceBeforeFlush]);
    gpu.commit(&finish(Stream::new(), 2));
    gpu.run(100 * US);
    assert_eq!((gpu.fence(), gpu.mem(space.data.offset(12))), (2, 0xc0de));
    assert_eq!(gpu.violations(), []);
}

#[test]
fn the_colour_cache_has_its_own_flush() {
    let (gpu, space) = user(&Stream::new().fill(DATA, 8, 0xff).flush(DATA + 0x100, 1));
    assert_eq!(gpu.mem(space.data), 0);
    drop(gpu);
    let (gpu, space) = user(
        &Stream::new()
            .fill(DATA, 8, 0xff)
            .flush_color(DATA + 0x100, 1),
    );
    assert_eq!(gpu.mem(space.data.offset(28)), 0xff);
    assert_eq!(gpu.mem(space.data.offset(32)), 0);
    // CCU_INVALIDATE_COLOR throws the data away.
    let lost = Stream::new().fill(DATA, 8, 0xff).event(0x19);
    let (gpu, space) = user(&lost.flush_color(DATA + 0x100, 1));
    assert_eq!(gpu.mem(space.data), 0);
}

#[test]
fn a_stream_cannot_reach_protected_registers() {
    for (reg, read) in [
        (0x50e, false),
        (0x800, true),
        (0x3c45, false),
        (0x11c05, true),
    ] {
        let commands = if read {
            Stream::new().peek(reg, DATA)
        } else {
            Stream::new().poke(reg, &[1])
        };
        let (gpu, _) = user(&commands);
        assert_eq!(gpu.rd(INT_STATUS), CP_ERROR | FLUSH_TS, "{reg:#x}");
        assert_eq!(gpu.rd(CP_INT), 1 << 4);
        assert_eq!(gpu.rd(CP_INT), 0, "clears on read");
        let status = gpu.rd(PROTECT_STATUS);
        assert_eq!(status & 0x3_ffff, reg);
        assert_eq!(status & 1 << 20 != 0, read);
        assert_eq!(gpu.fence(), 1, "not fatal");
    }
    // Read-only registers can be read, and free ones written.
    let (gpu, space) = user(
        &Stream::new()
            .peek(0x885, DATA)
            .poke(0x886, &[6])
            .peek(0x982, DATA),
    );
    assert_eq!(gpu.rd(INT_STATUS), FLUSH_TS);
    assert_eq!(gpu.rd(0x886), 6);
    assert_ne!(gpu.mem(space.data), 0);
}

#[test]
fn a_stream_cannot_use_kernel_operations() {
    for (code, payload) in [
        (op::SET_PROTECTED_MODE, vec![0]),
        (op::SMMU_TABLE_UPDATE, vec![0, 0, 0, 0]),
        (op::SET_SECURE_MODE, vec![1]),
        (op::ME_INIT, vec![0; 8]),
    ] {
        let (gpu, _) = user(&Stream::new().op(code, &payload).poke(0x50e, &[1]));
        assert_eq!(gpu.rd(CP_INT), 1 << 7 | 1 << 4, "{code:#x}");
        assert_eq!(gpu.fence(), 1);
        gpu.with(|m, _| assert_eq!(m.mmu.switches.len(), 1));
    }
}

#[test]
fn a_stream_cannot_write_kernel_memory_but_can_forge_a_fence() {
    let where_am_i = [SHADOW as u32, (SHADOW >> 32) as u32];
    let commands = Stream::new()
        .write(SHADOW, &[0xbad])
        .op(op::WHERE_AM_I, &where_am_i)
        .write(RING, &[0xbad])
        .write(SQE, &[0xbad]);
    let (gpu, _) = user(&commands);
    gpu.with(|m, _| assert_eq!(m.mmu.faults.len(), 4));
    assert_eq!(gpu.mem(gpu.shadow), gpu.wptr);
    assert_eq!(gpu.fence(), 1);

    let (gpu, _) = user(&Stream::new().forge_fence(FENCE, 1000).stall());
    assert_eq!(gpu.fence(), 1000);
    assert!(gpu.sim.irq_asserted());
    assert!(!gpu.idle());
}

#[test]
fn a_privileged_or_unprotected_stream_is_the_drivers_fault() {
    let hostile = Stream::new().poke(0x50b, &[0x55]).write(SHADOW, &[0xbad]);
    let run = |plan: Plan, before: Stream, flags: u32| {
        let mut gpu = Gpu::clean_with(&plan);
        let space = gpu.space(1);
        let size = gpu.load(space, &hostile);
        let commands = switch(space);
        let commands = before.words().iter().fold(commands, |s, w| s.raw(*w));
        gpu.commit(&commands.call(IB, size | flags));
        gpu.run(100 * US);
        (gpu.rd(0x50b), gpu.mem(gpu.shadow), gpu.violations())
    };
    // Bit 20 of the size: IB_PRIV. Both writes land.
    let (reg, shadow, violations) = run(Plan::default(), Stream::new(), 1 << 20);
    assert_eq!((reg, shadow), (0x55, 0xbad));
    assert_eq!(violations, [V::PrivilegedUser]);
    let off = Stream::new().op(op::SET_PROTECTED_MODE, &[0]);
    let (reg, shadow, violations) = run(Plan::default(), off, 0);
    assert_eq!((reg, shadow), (0x55, 0));
    assert_eq!(violations, [V::UserUnprotected]);
    let plan = Plan {
        protect: false,
        ..Plan::default()
    };
    let (reg, _, violations) = run(plan, Stream::new(), 0);
    assert_eq!(reg, 0x55);
    assert_eq!(violations, [V::ProtectionNotProgrammed]);
}

#[test]
fn a_nested_buffer_cannot_elevate_itself() {
    let inner = IB + 0x800;
    let commands = Stream::new().call(inner, 4 | 1 << 20);
    let pad = commands.nop(0x200 - 4).write(SHADOW, &[0xbad]);
    let mut gpu = Gpu::clean();
    let space = gpu.space(1);
    gpu.load(space, &pad);
    gpu.commit(&finish(switch(space).call(IB, 4), 1));
    gpu.run(100 * US);
    gpu.with(|m, _| assert_eq!(m.mmu.faults[0].request.client, Client::User));
    assert_eq!(gpu.fence(), 1);
    assert_eq!(gpu.violations(), []);
}

#[test]
fn garbage_in_a_stream_is_an_opcode_error() {
    let (gpu, _) = user(&Stream::new().op(0x7e, &[1, 2]));
    assert_eq!(gpu.rd(CP_INT), 1);
    gpu.wr(0x908, 1);
    assert_eq!(gpu.rd(0x909) >> 16 & 0x7f, 0x7e);
    assert_eq!(gpu.fence(), 1);
    let (gpu, _) = user(&Stream::new().raw(0xffff_ffff));
    assert_eq!(gpu.rd(CP_INT), 1);
    assert_eq!(gpu.fence(), 0, "the CP lost its place");
}

// ---- faults, hangs, interrupts ----------------------------------------------

#[test]
fn a_fault_without_stall_reads_zeros_and_goes_on() {
    let (gpu, space) = user(&Stream::new().write(DATA, &[5]).copy(DATA, HOLE));
    assert_eq!((gpu.fence(), gpu.mem(space.data)), (1, 0));
    gpu.with(|m, _| assert_eq!(m.mmu.faults[0].request.iova, HOLE));
}

#[test]
fn a_stalled_fault_can_be_retried_or_ended() {
    for how in [Resume::Retry, Resume::Terminate] {
        let mut gpu = Gpu::clean();
        gpu.with(|m, _| m.mmu.stall = true);
        let space = gpu.space(1);
        gpu.submit(space, &Stream::new().write(HOLE, &[5]).write(DATA, &[6]), 1);
        gpu.run(LONG);
        // The hang detector fires, but STATUS3 names the reason.
        assert_eq!(gpu.rd(INT_STATUS), HANG);
        assert_eq!(gpu.rd(STATUS3), 1 << 24);
        assert_eq!(gpu.mem(space.data), 0);
        gpu.with(|m, cx| {
            assert_eq!(m.mmu.faults.len(), 1);
            map(
                cx,
                space.ttbr0,
                HOLE,
                space.data.offset(4096),
                4096,
                USER | XN,
            );
            m.mmu.resume(how);
        });
        gpu.run(100 * US);
        assert_eq!((gpu.fence(), gpu.mem(space.data)), (1, 6));
        let landed = if how == Resume::Retry { 5 } else { 0 };
        assert_eq!(gpu.mem(space.data.offset(4096)), landed);
        assert_eq!(gpu.violations(), []);
    }
}

#[test]
fn hangs_with_and_without_progress() {
    // 0x3fffff cycles at 253 MHz are 16.6 ms.
    let (gpu, _) = user(&Stream::new().nop(2).stall());
    gpu.run(Duration::from_millis(16));
    assert_eq!(gpu.rd(INT_STATUS), 0);
    gpu.run(Duration::from_millis(1));
    assert_eq!(gpu.rd(INT_STATUS), HANG);
    assert_eq!((gpu.rd(0x928), gpu.rd(0x92a)), (IB as u32, 7));
    gpu.wr(INT_CLEAR, HANG);
    gpu.run(LONG);
    assert_eq!(gpu.rd(INT_STATUS), 0, "once per hang");

    let (gpu, _) = user(&Stream::new().spin(IB));
    gpu.run(LONG);
    assert_eq!(gpu.rd(INT_STATUS), 0, "a loop is progress");
    assert_eq!(gpu.fence(), 0);
    gpu.wr(SQE_CNTL, 3);
    assert!(gpu.halt());

    let mut gpu = Gpu::clean();
    gpu.with(|m, _| m.inject(Injection::CpStuck));
    gpu.commit(&finish(Stream::new(), 1));
    gpu.run(LONG);
    assert_eq!(gpu.rd(INT_STATUS), HANG);
}

#[test]
fn a_wait_ends_when_memory_changes() {
    let mut gpu = Gpu::clean();
    let space = gpu.space(1);
    gpu.submit(
        space,
        &Stream::new().wait_mem(DATA, 1).write(DATA + 4, &[2]),
        1,
    );
    gpu.run(1000 * US);
    assert_eq!(gpu.fence(), 0);
    gpu.sim.with_bus(|bus| bus.write_u32_le(space.data, 1));
    gpu.run(100 * US);
    assert_eq!((gpu.fence(), gpu.mem(space.data.offset(4))), (1, 2));
}

#[test]
fn clearing_after_handling_loses_an_event() {
    let race = |clear_first: bool| {
        let mut gpu = Gpu::clean();
        gpu.commit(&finish(Stream::new(), 1));
        gpu.run(100 * US);
        gpu.commit(&finish(Stream::new(), 2));
        gpu.with(|m, _| m.inject(Injection::RaceClear));
        let status = gpu.rd(INT_STATUS);
        let seen = if clear_first {
            gpu.wr(INT_CLEAR, status);
            gpu.fence()
        } else {
            let seen = gpu.fence();
            gpu.wr(INT_CLEAR, status);
            seen
        };
        gpu.run(100 * US);
        assert_eq!(gpu.fence(), 2);
        seen == 2 || gpu.sim.irq_asserted()
    };
    assert!(race(true));
    assert!(!race(false));
}

#[test]
fn interrupts_can_be_dropped_masked_and_invented() {
    let mut gpu = Gpu::clean();
    gpu.with(|m, _| m.inject(Injection::DropInterrupts(1)));
    gpu.commit(&finish(Stream::new(), 1));
    gpu.run(100 * US);
    assert_eq!((gpu.fence(), gpu.rd(INT_STATUS)), (1, 0));
    gpu.wr(INT_MASK, 0);
    gpu.commit(&finish(Stream::new(), 2));
    gpu.run(100 * US);
    assert_eq!(gpu.rd(INT_STATUS), FLUSH_TS);
    assert!(!gpu.sim.irq_asserted());
    gpu.wr(INT_MASK, 0x03d0_e242);
    assert!(gpu.sim.irq_asserted());
    gpu.with(|m, _| {
        m.inject(Injection::Raise(1 << 24));
        m.inject(Injection::RaiseCp(1 << 2));
    });
    assert_eq!(gpu.rd(INT_STATUS), FLUSH_TS | 1 << 24 | CP_ERROR);
    assert_eq!(gpu.rd(CP_INT), 1 << 2);
    let mut gpu = Gpu::clean();
    gpu.with(|m, _| m.inject(Injection::ShadowLost));
    gpu.commit(&finish(Stream::new(), 1));
    gpu.run(100 * US);
    assert_eq!((gpu.fence(), gpu.mem(gpu.shadow)), (1, 0));
}

/// The real microcode, if there is one, is what the start check accepts.
#[test]
fn real_microcode_is_new_enough() {
    let Ok(dir) = std::env::var("GPU_FW_DIR") else {
        eprintln!("skipped: GPU_FW_DIR is not set");
        return;
    };
    let file = std::fs::read(std::path::Path::new(&dir).join("a630_sqe.fw")).unwrap();
    let mut cfg = ModelConfig::holi();
    cfg.microcode = file
        .as_chunks()
        .0
        .iter()
        .map(|w| u32::from_le_bytes(*w))
        .collect();
    let (gpu, violations) = found(&Plan {
        cfg,
        ..Plan::default()
    });
    assert_eq!(violations, []);
    assert_eq!(gpu.fence(), 1);
}

/// Another translation can stand in for the built-in one.
#[test]
fn translation_is_replaceable() {
    use adreno_model::{Rail, Refused, Request, Translate};
    use hw::{BusAddr, Mmio, Reg};
    use sim::{Ctx, Sim};
    /// Bus addresses pass unchanged below 4 GiB; everything else stalls
    /// until let go.
    #[derive(Default)]
    struct Identity {
        held: bool,
        requests: usize,
    }
    impl Translate for Identity {
        fn translate(&mut self, _: &mut Ctx, request: Request) -> Result<BusAddr, Refused> {
            self.requests += 1;
            self.held = request.iova >> 32 != 0;
            if self.held {
                return Err(Refused::Stalled);
            }
            Ok(BusAddr(request.iova))
        }
        fn switch_table(&mut self, _: &mut Ctx, _: u32, _: u64, _: u32) -> bool {
            true
        }
        fn stalled(&self) -> bool {
            self.held
        }
    }
    let model = Model::with_translation(ModelConfig::holi(), Identity::default());
    let sim = Sim::new(model, adreno_model::DMA_BASE);
    sim.with_device(|m, cx| {
        for rail in [Rail::Cx, Rail::Gx, Rail::Clocks] {
            m.set_power(cx, rail, true);
        }
    });
    let mmio = sim.mmio();
    mmio.write(Reg::<u32>::new(0x831 * 4), 1);
    mmio.write(Reg::<u32>::new(SQE_CNTL as usize * 4), 1);
    sim.advance(100 * US);
    assert_eq!(mmio.read(Reg::<u32>::new(STATUS3 as usize * 4)), 1 << 24);
    sim.with_device(|m, _| assert!(m.mmu.requests > 1, "presented again"));
}

#[test]
fn translation_does_not_survive_the_loss_of_cx() {
    let mut gpu = Gpu::clean();
    assert!(gpu.halt());
    gpu.sptprac_off();
    gpu.power_off();
    gpu.with(Model::power_up);
    // The SMMU is not started again.
    gpu.start(&Plan {
        zap: false,
        ..Plan::default()
    });
    let refused = V::KernelAccessRefused(Client::Microcode, Access::Execute, SQE);
    assert_eq!(gpu.violations(), [refused]);
    gpu.with(|m, _| assert_eq!(m.mmu.faults[0].cause, Cause::Disabled));
}

/// Data left in the colour cache goes to the space it came from.
#[test]
fn a_switch_writes_the_colour_cache_back() {
    let mut gpu = Gpu::clean();
    let (a, b) = (gpu.space(1), gpu.space(2));
    let size = gpu.load(a, &Stream::new().fill(DATA, 1, 7));
    gpu.commit(&switch(a).call(IB, size));
    gpu.run(100 * US);
    assert_eq!(gpu.mem(a.data), 0);
    gpu.submit(b, &Stream::new().nop(1), 2);
    gpu.run(100 * US);
    assert_eq!((gpu.mem(a.data), gpu.mem(b.data)), (7, 0));
    assert_eq!(gpu.violations(), []);
}
