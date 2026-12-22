//! Up, down and up again, rung by rung.

mod common;

use common::*;
use core::time::Duration;
use hw::time::us;
use mali_csf::regs::{self, GpuId};
use mali_csf::sched::Class;
use mali_csf::wire::image::Image;
use mali_csf::{Error, Escalation, Fault, Invalid, Rails, State, Unsupported, Wait};
use mali_csf_model::image::Builder;

fn timeout(r: &Result<Escalation, Error>) -> Option<Wait> {
    match r {
        Err(Error::Timeout { waiting_for, .. }) => Some(*waiting_for),
        _ => None,
    }
}
fn start(w: &mut World) -> Result<Escalation, Error> {
    let image = Image::parse(&w.image).unwrap();
    w.sim.run(w.c.start(&w.sim, &image))
}
fn works(w: &mut World) {
    let a = w.client(Class::Medium);
    let n = w.submit(a, 1, &store(SHARED, 77));
    w.drain();
    assert_eq!((w.result(a, 1, n), w.shared(a, 0)), (Some(true), 77));
    w.retire(a);
}

#[test]
fn one_rung_at_a_time() {
    let mut w = world();
    let image = Image::parse(&w.image).unwrap();
    let early = Err(Invalid::State.into());
    assert_eq!(w.sim.run(w.c.power_l2(&w.sim)), early);
    assert_eq!(w.sim.run(w.c.init_global(&w.sim)), early);
    let chip = w.c.identify(&w.sim).unwrap();
    assert_eq!((chip.cores, chip.tilers, chip.l2), (0x0111_1111, 1, 1));
    // Identifying changes nothing.
    assert!(probe::query::only_reads(&w.sim.records()));
    assert_eq!(w.sim.run(w.c.boot(&w.sim, &image)), early);
    assert_eq!(w.sim.run(w.c.reset(&w.sim)), Ok(Escalation::Done));
    w.sim.run(w.c.power_l2(&w.sim)).unwrap();
    w.sim.run(w.c.boot(&w.sim, &image)).unwrap();
    assert_eq!(w.c.interface().unwrap().suspend_size, 0x3000);
    w.sim.run(w.c.init_global(&w.sim)).unwrap();
    assert_eq!(w.c.state(), State::Running);
    let g = w.sim.with_device(|m, _| m.global());
    assert_eq!(g.alloc_en, 0x0111_1111);
    works(&mut w);
    w.clean();
}

/// Durations arrive as durations, whatever unit the fields count in.
#[test]
fn the_firmware_gets_the_right_times() {
    let w = world().up();
    let g = w.sim.with_device(|m, _| m.global());
    let near = |got: Option<Duration>, want: Duration| {
        let got = got.expect("configured");
        got >= want && got <= want + us(50)
    };
    assert!(near(g.poweroff, hw::time::ms(10)), "{g:?}");
    assert!(near(g.idle, us(800)), "{g:?}");
    w.clean();
}

#[test]
fn a_hung_soft_reset_becomes_a_hard_one() {
    let mut w = world();
    w.inject(Injection::HangSoftReset);
    w.bring_up();
    assert!(w.sim.events().iter().any(|e| e.contains("soft reset")));
    works(&mut w);
    w.clean();
}

#[test]
fn no_reset_at_all_asks_for_the_rails() {
    let mut w = world();
    w.inject(Injection::HangReset);
    assert_eq!(start(&mut w), Ok(Escalation::CycleRails));
    assert_eq!(w.c.state(), State::Failed);
    assert_eq!(start(&mut w), Err(Invalid::Failed.into()));
    w.heal();
    w.cycle_rails();
    assert_eq!(w.recover(), Ok(Escalation::Done));
    works(&mut w);
    w.clean();
}

#[test]
fn every_rung_that_fails_says_which() {
    let ignore = |f: hw::bits::Field<u32>| Injection::IgnoreGlobal(1 << f.shift);
    for (injection, what) in [
        (Injection::HangL2, Wait::L2On),
        (Injection::StickAs(0), Wait::AsCommand),
        (Injection::SilentBoot, Wait::Boot),
        (
            ignore(mali_csf::iface::GlbReq::CFG_ALLOC_EN),
            Wait::GlobalInit,
        ),
        (ignore(mali_csf::iface::GlbReq::PING), Wait::Ping),
    ] {
        let mut w = world();
        w.inject(injection);
        let r = start(&mut w);
        assert_eq!(timeout(&r), Some(what), "{injection:?}: {r:?}");
        assert_eq!(w.c.state(), State::Failed);
        w.heal();
        assert_eq!(w.recover(), Ok(Escalation::Done), "{injection:?}");
        works(&mut w);
        w.clean();
    }
}

#[test]
fn a_dead_firmware_is_not_waited_for() {
    let mut w = world().up();
    let before = w.sim.now();
    w.inject(Injection::FirmwareFatal);
    let r = w.until(hw::time::ms(1), |_| false);
    assert!(matches!(r, Err(Error::Device(Fault::Firmware(_)))), "{r:?}");
    assert!(w.sim.now() < before.saturating_add(hw::time::ms(1)));
    assert_eq!(w.recover(), Ok(Escalation::Done));
    works(&mut w);
    w.clean();
}

#[test]
fn other_chips_and_interfaces_are_refused() {
    let id = |major, product| {
        GpuId(0)
            .with(GpuId::ARCH_MAJOR, major)
            .with(GpuId::ARCH_MINOR, 8)
            .with(GpuId::PROD_MAJOR, product)
    };
    for (gpu_id, want) in [
        (id(10, 7), Unsupported::Architecture(10)),
        (id(12, 0), Unsupported::Architecture(12)),
    ] {
        let mut w = world_with(
            ModelConfig {
                gpu_id,
                ..ModelConfig::default()
            },
            &config(),
        );
        assert_eq!(w.c.identify(&w.sim), Err(want.into()));
        assert!(probe::query::only_reads(&w.sim.records()));
        w.clean();
    }
    let firmware = Builder {
        version: 0x0400_0000,
        ..Builder::default()
    }
    .build();
    let mut w = world_with(
        ModelConfig {
            firmware,
            ..ModelConfig::default()
        },
        &config(),
    );
    let want = Unsupported::Interface(0x0400_0000);
    assert_eq!(start(&mut w), Err(want.into()));
}

/// Bits that a chip leaves out are not errors.
#[test]
fn unimplemented_bits_do_no_harm() {
    let all = [
        (regs::GPU_L2_CONFIG.offset, 0x00ff_ffff),
        (regs::SHADER_CONFIG.offset, !0),
        (regs::TILER_CONFIG.offset, !0),
        (regs::CSF_CONFIG.offset, !0),
        (regs::L2_MMU_CONFIG.offset, !0),
        (regs::GPU_ASN_HASH.at(2, 4).offset, !0),
    ];
    for lacking in all {
        let mut w = world_with(
            ModelConfig {
                unimplemented: vec![lacking],
                ..ModelConfig::default()
            },
            &config(),
        )
        .up();
        works(&mut w);
        w.clean();
    }
}

/// Work queued before a rest is done after it, whether the rails stay up or
/// not, and nothing touches a register in between.
#[test]
fn a_rest_loses_nothing() {
    for rails in [Rails::Kept, Rails::Lost] {
        let mut w = world().up();
        let a = w.client(Class::Medium);
        let first = w.submit(a, 0, &store(SHARED, 1));
        w.drain();
        // One that waits for a signal across the rest.
        let waiting = w.submit(a, 0, &wait_above(SHARED + 64, 0));
        let after = w.submit(a, 0, &store(SHARED + 4, 2));
        assert_eq!(w.until(us(500), |_| false), Ok(false));
        w.suspend().unwrap();
        assert_eq!(w.c.state(), State::Asleep);
        w.rails(false, false);
        assert_eq!(w.c.latest_flush(), 0);
        let asleep = Err(Error::from(Invalid::Asleep));
        assert_eq!(w.try_submit(a, 0, &spin()), asleep);
        assert_eq!(w.tick(), Err(Invalid::Asleep.into()));
        // The CPU signals while the GPU sleeps.
        w.signal(a, 64, 1);
        w.sim.advance(hw::time::ms(100));
        w.rails(true, rails == Rails::Kept);
        assert_eq!(w.resume(rails), Ok(Escalation::Done));
        w.drain();
        for n in [first, waiting, after] {
            assert_eq!(w.result(a, 0, n), Some(true));
        }
        assert_eq!((w.shared(a, 0), w.shared(a, 4)), (1, 2));
        w.retire(a);
        w.clean();
    }
}

#[test]
fn a_firmware_that_will_not_halt_needs_recovery() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &wait_above(SHARED + 64, 0));
    w.until(us(500), |_| false).unwrap();
    w.inject(Injection::HangHalt);
    let r = w.suspend();
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Halt,
                ..
            })
        ),
        "{r:?}"
    );
    w.heal();
    assert_eq!(w.recover(), Ok(Escalation::Done));
    // It had been saved, and is saved for good by the flush in recovery.
    assert_eq!(w.at(a).reports, []);
    w.signal(a, 64, 1);
    w.drain();
    w.retire(a);
    w.clean();
}

/// A GPU that cannot be brought back still returns everybody's memory.
#[test]
fn everything_comes_back_from_a_dead_gpu() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &spin());
    w.until(us(500), |_| false).unwrap();
    w.inject(Injection::HangReset);
    w.c.give_up(&w.sim);
    assert_eq!(w.recover(), Ok(Escalation::CycleRails));
    w.cycle_rails();
    assert_eq!(w.recover(), Ok(Escalation::CycleRails));
    w.rails(false, false);
    w.c.power_lost(&w.sim, &mut w.g);
    w.collect();
    // Recovery saved it before the reset it never got.
    assert_eq!(w.at(a).reports, []);
    let c = w.retire(a);
    assert!(c.space.into_chunks().is_ok());
    assert!(w.c.into_buffers().is_ok());
    assert_eq!(w.sim.with_device(|m, _| m.take_violations()), []);
}

#[test]
fn one_image_for_life() {
    let mut w = world().up();
    w.c.give_up(&w.sim);
    let mut other = w.image.clone();
    other[8] ^= 1;
    let image = Image::parse(&other).unwrap();
    let r = w.sim.run(w.c.recover(&w.sim, &mut w.g, &image));
    assert_eq!(r, Err(Invalid::OtherImage.into()));
    assert_eq!(start(&mut w), Ok(Escalation::Done));
    works(&mut w);
    w.clean();
}
