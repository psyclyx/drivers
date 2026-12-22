//! Power domains, halts, resets and everything else reached by registers.
mod common;

use adreno_model::{
    GARBAGE, Injection, ModelConfig, Rail, Resume, SecureExit, Stream, Violation as V,
};
use common::*;
use core::time::Duration;

/// A chip that is up and holds a stalled user fault.
fn stalled() -> Gpu {
    let mut gpu = Gpu::clean();
    gpu.with(|m, _| m.mmu.stall = true);
    let space = gpu.space(1);
    gpu.submit(space, &Stream::new().write(HOLE, &[1]), 1);
    gpu.run(100 * US);
    assert_eq!(gpu.rd(STATUS3), 1 << 24);
    assert_eq!(gpu.violations(), []);
    gpu
}

#[test]
fn a_correct_power_cycle_is_clean_and_loses_everything() {
    let plan = Plan::default();
    let mut gpu = Gpu::clean();
    let space = gpu.space(1);
    gpu.submit(space, &Stream::new().write(DATA, &[7]), 1);
    gpu.run(100 * US);
    assert_eq!((gpu.fence(), gpu.mem(space.data)), (1, 7));
    assert!(gpu.idle());
    assert!(gpu.halt());
    gpu.sptprac_off();
    gpu.power_off();
    gpu.with(|m, cx| {
        m.power_up(cx);
        m.mmu.start(gpu.table);
        m.set_aperture(true);
    });
    // Registers are gone, and so is the halt; the zap image is not.
    assert_eq!((gpu.rd(0x842), gpu.rd(GPR0), gpu.rd(GBIF_HALT)), (0, 0, 0));
    gpu.start(&Plan { zap: false, ..plan });
    gpu.submit(space, &Stream::new().write(DATA, &[8]), 2);
    gpu.run(100 * US);
    assert_eq!((gpu.fence(), gpu.mem(space.data)), (2, 8));
    assert_eq!(gpu.violations(), []);
}

#[test]
fn each_domain_answers_only_with_its_power() {
    let gpu = Gpu::new(&Plan::default());
    // SPTPRAC is off after power up: SP and TP registers are dead.
    gpu.wr(0xae01, 1);
    assert_eq!(gpu.rd(0xb601), GARBAGE);
    assert_eq!(
        gpu.violations(),
        [V::SptpracOff(0xae01 * 4), V::SptpracOff(0xb601 * 4)]
    );
    gpu.sptprac_on();
    assert_eq!(gpu.rd(0xae01), 0, "the write was lost");
    gpu.sptprac_off();

    // GX off: core registers die, GBIF and the wrapper live.
    gpu.with(|m, cx| m.set_power(cx, Rail::Gx, false));
    assert_eq!(gpu.rd(STATUS), GARBAGE);
    assert_eq!(gpu.rd(GBIF_HALT), 0);
    assert_eq!(gpu.rd(PWR_CLK_STATUS) & 1 << 6, 1 << 6);
    assert_eq!(gpu.violations(), [V::Unpowered(0x210 * 4)]);
    gpu.wr(POWER_CONTROL, 0x77_8000);
    assert_eq!(gpu.violations(), [V::SptpracWithoutGx]);

    // Clocks off: nothing answers, but nothing is lost.
    gpu.with(|m, cx| m.set_power(cx, Rail::Gx, true));
    gpu.wr(0x842, 1);
    gpu.with(|m, cx| m.set_power(cx, Rail::Clocks, false));
    assert_eq!(gpu.rd(0x842), GARBAGE);
    assert_eq!(gpu.rd(PWR_CLK_STATUS), GARBAGE);
    gpu.with(|m, cx| m.set_power(cx, Rail::Clocks, true));
    assert_eq!(gpu.rd(0x842), 1);
    assert_eq!(
        gpu.violations(),
        [V::Unpowered(0x842 * 4), V::Unpowered(0x1f8d0 * 4)]
    );
}

#[test]
fn power_is_cut_in_order() {
    let gpu = Gpu::clean();
    assert!(gpu.halt());
    gpu.power_off();
    assert_eq!(gpu.violations(), [V::SptpracLeftOn]);

    let gpu = Gpu::clean();
    gpu.sptprac_off();
    gpu.power_off();
    assert_eq!(gpu.violations(), [V::CutWithTraffic], "idle is not halted");
}

#[test]
fn the_other_halt_register_blocks_but_never_acknowledges() {
    let mut gpu = Gpu::clean();
    gpu.wr(0x016, 1);
    assert!(!gpu.poll(0x017, 1, 1));
    assert_eq!(gpu.violations(), [V::WrongHaltRegister]);
    gpu.commit(&finish(Stream::new(), 1));
    gpu.run(100 * US);
    assert_eq!(gpu.fence(), 0);
    gpu.wr(0x016, 0);
    gpu.run(100 * US);
    assert_eq!(gpu.fence(), 1);
}

#[test]
fn halt_steps_wait_for_each_other() {
    let gpu = Gpu::clean();
    gpu.wr(GPR0, 0x1e0);
    gpu.wr(GBIF_HALT, 1);
    assert_eq!(gpu.violations(), [V::HaltOutOfOrder]);

    let gpu = Gpu::clean_with(&Plan {
        injection: Some(Injection::HaltStuck),
        ..Plan::default()
    });
    assert!(!gpu.halt());
    gpu.with(|m, _| m.repair());
    assert!(gpu.halt());
}

#[test]
fn a_stalled_fault_blocks_the_halt_until_it_is_ended() {
    let gpu = stalled();
    assert!(!gpu.halt());
    assert_eq!(gpu.violations(), [V::HaltWhileStalled, V::HaltOutOfOrder]);
    gpu.wr(GBIF_HALT, 0);
    gpu.wr(GPR0, 0);

    // End it first and the same halt works.
    let gpu = stalled();
    gpu.with(|m, _| {
        m.mmu.stall = false;
        m.mmu.resume(Resume::Terminate);
    });
    assert!(gpu.halt());
    gpu.sptprac_off();
    gpu.power_off();
    assert_eq!(gpu.violations(), []);

    let gpu = stalled();
    gpu.sptprac_off();
    gpu.power_off();
    assert_eq!(gpu.violations(), [V::ResetWhileStalled]);
}

#[test]
fn a_soft_reset_takes_time_and_turns_sptprac_off() {
    let mut gpu = Gpu::clean();
    assert!(gpu.halt());
    gpu.wr(SW_RESET, 1);
    gpu.run(100 * US);
    gpu.wr(SW_RESET, 0);
    assert_eq!(gpu.rd(0x842), 0);
    assert_eq!(gpu.rd(PWR_CLK_STATUS) & 0x38, 0x30, "SPTPRAC went off");
    assert_eq!(gpu.rd(GPR0), 0x1e0, "the halt did not");
    gpu.start(&Plan {
        zap: false,
        ..Plan::default()
    });
    gpu.commit(&finish(Stream::new(), 5));
    gpu.run(100 * US);
    assert_eq!(gpu.fence(), 5);
    assert_eq!(gpu.violations(), []);

    gpu.wr(SW_RESET, 1);
    gpu.wr(SW_RESET, 0);
    assert_eq!(gpu.violations(), [V::ResetTooShort], "idle, so no traffic");

    let mut gpu = Gpu::clean();
    gpu.commit(&finish(Stream::new(), 1));
    gpu.wr(SW_RESET, 1);
    assert_eq!(gpu.violations(), [V::ResetWithTraffic]);

    let gpu = stalled();
    gpu.wr(SW_RESET, 1);
    assert_eq!(gpu.violations(), [V::ResetWhileStalled]);
}

#[test]
fn a_start_needs_the_halt_released_and_sptprac_on() {
    let gpu = Gpu::up(&Plan {
        halted: 0x1e0,
        zap: false,
        leave_secure: false,
        ..Plan::default()
    });
    assert_eq!(gpu.violations(), [V::StartedWhileHalted]);
    assert_eq!(gpu.rd(RB_RPTR), 0, "nothing is fetched");
    assert!(!gpu.idle());

    let gpu = Gpu::up(&Plan {
        sptprac: false,
        ..Plan::default()
    });
    let found = gpu.violations();
    assert!(found.contains(&V::StartedWithoutSptprac), "{found:?}");
}

#[test]
fn registers_that_are_not_ours_are_noticed() {
    let gpu = Gpu::new(&Plan::default());
    assert_eq!(gpu.rd(0x24403), 1 << 31, "reading a GDSC is harmless");
    gpu.wr(0x24403, 1 << 11);
    assert_eq!(gpu.violations(), [V::ForeignRegister(0x24403 * 4)]);
    assert_eq!(gpu.rd(0x1f888), 0, "the GMU's counter does not count");
    assert_eq!(gpu.violations(), [V::NoGmu(0x1f888 * 4)]);
    gpu.rd(0x10000);
    assert_eq!(gpu.violations(), [V::NoDevice(0x4_0000)]);
    gpu.wr(0xf400, 0);
    assert_eq!(gpu.violations(), [V::TrustRegisterBlocked]);
}

#[test]
fn clock_gating_needs_the_sp_clock_off() {
    let gpu = Gpu::up(&Plan {
        gate_sp_clock: false,
        ..Plan::default()
    });
    assert_eq!(gpu.violations(), [V::HwcgWithSpClock]);
}

#[test]
fn a_board_without_zap_uses_the_trust_register() {
    let mut cfg = ModelConfig::holi();
    cfg.secure_exit = SecureExit::TrustRegister;
    let mut gpu = Gpu::up(&Plan {
        cfg,
        zap: false,
        leave_secure: false,
        ..Plan::default()
    });
    gpu.wr(0xf400, 0);
    gpu.commit(&finish(Stream::new(), 3));
    gpu.run(100 * US);
    assert_eq!(gpu.fence(), 3);
    assert_eq!(gpu.violations(), []);
}

#[test]
fn injected_power_faults_show_in_registers() {
    let inject = |injection| {
        Gpu::new(&Plan {
            injection: Some(injection),
            ..Plan::default()
        })
    };
    let gpu = inject(Injection::SptpracStuck);
    gpu.sptprac_on();
    assert_ne!(gpu.rd(PWR_CLK_STATUS) & 0x38, 0x28);

    let gpu = inject(Injection::GxClamped);
    assert_eq!(gpu.rd(STATUS), GARBAGE);
    assert_eq!(gpu.violations(), [V::Unpowered(0x210 * 4)]);

    let gpu = inject(Injection::SramStuck);
    gpu.wr(0x50e, 1);
    assert!(!gpu.poll(0x50f, 1, 1));
    gpu.with(|m, _| m.repair());
    gpu.wr(0x50e, 1);
    assert!(gpu.poll(0x50f, 1, 1));

    let gpu = inject(Injection::Gone);
    assert_eq!(gpu.rd(STATUS), !0);
    gpu.wr(STATUS, 0);
    assert!(!gpu.sim.irq_asserted());
}

#[test]
fn unimplemented_bits_read_back_as_zero() {
    let mut cfg = ModelConfig::holi();
    cfg.unimplemented = vec![(0xe19 * 4, 0x80), (0xe19 * 4, 1), (GPR0 as usize * 4, 0x1f)];
    let plan = Plan {
        cfg,
        ..Plan::default()
    };
    let gpu = Gpu::new(&plan);
    gpu.wr(0xe19, 0x83);
    assert_eq!(gpu.rd(0xe19), 2);
    gpu.wr(0xe18, 0x83);
    assert_eq!(gpu.rd(0xe18), 0x83);
}

#[test]
fn counters_run_at_19_2_mhz_and_can_tear() {
    let mut gpu = Gpu::clean();
    let on = gpu.rd(0x980);
    gpu.run(Duration::from_millis(10));
    assert_eq!(gpu.rd(0x980) - on, 192_000);

    // Busy time counts only work.
    let busy = gpu.rd(0x1f844);
    gpu.run(Duration::from_millis(10));
    assert_eq!(gpu.rd(0x1f844), busy);
    gpu.commit(&Stream::new().stall());
    gpu.run(Duration::from_millis(10));
    assert_eq!(gpu.rd(0x1f844) - busy, 192_000);

    let mut cfg = ModelConfig::holi();
    cfg.counter_base = (1 << 32) - (3 << 19);
    let plan = Plan {
        cfg,
        injection: Some(Injection::CounterStep(1 << 20)),
        ..Plan::default()
    };
    let gpu = Gpu::new(&plan);
    let (hi, lo) = (gpu.rd(0x981), gpu.rd(0x980));
    assert_eq!(hi, 0, "read just before the wrap");
    assert!(lo < 1 << 20, "and this one after it: {lo:#x}");
    assert_eq!(gpu.violations(), []);
}
