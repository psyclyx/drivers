//! Programming, holders, staling and failed commands.
mod common;
use common::{config, controller, run, world};
use hw::{Bound, NopHal, testing::ZeroMmio, time::us};
use proptest::prelude::*;
use qcom_llcc::{
    Config, Controller, Error, Flags, Invalid, Slice, State, Timeouts, Unsupported, Wait, Windows,
    regs, slice::misfit, table, table::usecase,
};
use qcom_llcc_model::{Injection, Model, ModelConfig};
use sim::{DMA_BASE, Sim};

#[test]
fn tables() {
    for fuses in [0, 0xff00_0000, 0xff] {
        let t = table::canoe(fuses);
        assert_eq!((t.len(), misfit(t)), (35, None));
        // Each id and each use once.
        for (i, s) in t.iter().enumerate() {
            assert!(
                t[i + 1..]
                    .iter()
                    .all(|o| o.id != s.id && o.usecase != s.usecase)
            );
        }
    }
    let island = |fuses| {
        let t = table::canoe(fuses);
        let s = t.iter().find(|s| s.usecase == usecase::ISLAND1).unwrap();
        (s.kib, s.bonus_ways)
    };
    assert_eq!(island(0), (7937, 0x7fff_ffff));
    assert_eq!(island(1 << 16), (4096, 0x0000_ffff));
    assert_eq!(island(1), (4096, 0xffff_0000));
}
#[test]
fn start_programs_every_bank() {
    let s = world();
    let m = s.mmio();
    let mut c = controller(&m);
    let found = run(&s, c.start(&s)).unwrap();
    assert_eq!((found.version, found.banks), (0x0600_0000, 4));
    assert_eq!(c.state(), State::Running);
    let now = s.now();
    s.with_device(|d, _| {
        // CVP: 800 KiB, priority 5, fixed, in the group of slice 33.
        for bank in 0..4 {
            assert_eq!(d.reg(bank, regs::TRP_ATTR2.at(8, 0x40)), 0x0121_5100);
            assert_eq!(d.reg(bank, regs::TRP_ATTR3.at(8, 0x40)), 3200);
        }
        assert_eq!(d.reg(3, regs::TRP_WRS_EN), 1 << 1 | 1 << 17);
        assert_eq!(d.reg(3, regs::TRP_WRS_EN.at(1, 4)), 1);
        assert_eq!(d.reg(0, regs::TRP_WRS_CACHEABLE_EN), 1 << 9);
        for slice in table::canoe(0) {
            let on = slice.flags.contains(Flags::AT_START);
            assert_eq!(d.is_active(now, slice.id), on, "{}", slice.id);
        }
    });
    assert_eq!(c.writes_back(1), Ok(true));
    assert_eq!(c.writes_back(9), Ok(false));
}
#[test]
fn holders_share_a_slice() {
    let s = world();
    let m = s.mmio();
    let mut c = controller(&m);
    assert_eq!(run(&s, c.activate(&s, 9)), Err(Invalid::State.into()));
    run(&s, c.start(&s)).unwrap();
    let gpu = c.slice(usecase::GPU).unwrap().id;
    let on = |s: &Sim<Model>, id| s.with_device(|d, cx| d.is_active(cx.now(), id));
    run(&s, c.activate(&s, gpu)).unwrap();
    run(&s, c.activate(&s, gpu)).unwrap();
    run(&s, c.deactivate(&s, gpu)).unwrap();
    assert!(on(&s, gpu));
    run(&s, c.deactivate(&s, gpu)).unwrap();
    assert!(!on(&s, gpu));
    assert_eq!(
        run(&s, c.deactivate(&s, gpu)),
        Err(Invalid::Inactive(gpu).into())
    );
    assert_eq!(run(&s, c.activate(&s, 63)), Err(Invalid::Slice(63).into()));
    // The chip needs its own slices on, whoever comes and goes.
    run(&s, c.activate(&s, 1)).unwrap();
    run(&s, c.deactivate(&s, 1)).unwrap();
    assert!(on(&s, 1));
}
#[test]
fn staling() {
    let s = world();
    let m = s.mmio();
    let mut c = controller(&m);
    run(&s, c.start(&s)).unwrap();
    let id = c.slice(usecase::DISP).unwrap().id;
    let attr = |s: &Sim<Model>| {
        s.with_device(|d, _| d.reg(1, regs::TRP_STAL_ATTR1.at(usize::from(id), 0x1000)))
    };
    c.stale_by_frames(id, 3, true).unwrap();
    assert_eq!(attr(&s), 0x1031);
    c.frame_done(id).unwrap();
    s.with_device(|d, _| assert_eq!(d.frames[usize::from(id)], 1));
    c.stale_by_capacity(id).unwrap();
    assert_eq!(attr(&s), 0x30);
    assert_eq!(
        c.stale_by_frames(id, 8, false),
        Err(Invalid::Distance(8).into())
    );
}
#[test]
fn a_stuck_bank_fails_the_command_and_a_retry_recovers() {
    let s = world();
    let m = s.mmio();
    let mut c = controller(&m);
    run(&s, c.start(&s)).unwrap();
    s.with_device(|d, _| d.inject(Injection::Stuck(2)));
    assert!(matches!(
        run(&s, c.activate(&s, 9)),
        Err(Error::Timeout {
            waiting_for: Wait::Complete,
            ..
        })
    ));
    assert_eq!(c.holders(9), 0);
    s.with_device(|d, _| d.inject(Injection::Unstick));
    run(&s, c.activate(&s, 9)).unwrap();
    // A power loss takes the slice, a new start gives it back.
    s.with_device(|d, _| {
        d.inject(Injection::PowerLoss);
        d.inject(Injection::Stuck(0));
    });
    assert!(run(&s, c.start(&s)).is_err());
    assert_eq!(c.state(), State::Failed);
    s.with_device(|d, _| d.inject(Injection::Unstick));
    run(&s, c.start(&s)).unwrap();
    s.with_device(|d, cx| assert!(d.is_active(cx.now(), 9)));
    assert_eq!(c.holders(9), 1);
}
#[test]
fn refuses_what_it_does_not_know() {
    let old = ModelConfig {
        version: 0x0501_0000,
        ..ModelConfig::default()
    };
    let s = Sim::new(Model::new(old), DMA_BASE);
    let m = s.mmio();
    assert_eq!(
        run(&s, controller(&m).start(&s)),
        Err(Unsupported::Version(0x0501_0000).into())
    );
    // A group member larger than its parent, before any access.
    let mut bad: Vec<Slice> = table::canoe(0).to_vec();
    bad.iter_mut().find(|s| s.id == 14).unwrap().kib = 7000;
    let w = Windows {
        bank0: ZeroMmio,
        any: ZeroMmio,
        all: ZeroMmio,
    };
    let cfg = Config {
        slices: &bad,
        ..config()
    };
    assert_eq!(
        run(&s, Controller::new(w, cfg).start(&s)),
        Err(Invalid::Group(14).into())
    );
}
#[test]
fn a_wait_without_a_pause_is_refused() {
    let w = Windows {
        bank0: ZeroMmio,
        any: ZeroMmio,
        all: ZeroMmio,
    };
    let command = Bound::new(us(100), us(0));
    let cfg = Config {
        timeouts: Timeouts { command },
        ..config()
    };
    let s = world();
    assert_eq!(
        run(&s, Controller::new(w, cfg).start(&s)),
        Err(Invalid::Timing.into())
    );
}
#[test]
fn send() {
    let w = Windows {
        bank0: ZeroMmio,
        any: ZeroMmio,
        all: ZeroMmio,
    };
    let mut c = Controller::new(w, config());
    let f = c.start(&NopHal);
    hw::testing::assert_send(&f);
    println!("start {}", size_of_val(&f));
    drop(f);
    let f = c.activate(&NopHal, 9);
    hw::testing::assert_send(&f);
    println!("activate {}", size_of_val(&f));
}
proptest! {
    #[test]
    fn slices_with_a_misfit_name_it(i in 0usize..35, kib in 6145u16..) {
        let mut t = table::canoe(0).to_vec();
        t[i].kib = kib;
        // Slice 33 is its own parent, so it always fits.
        let member = t[i].parent.is_some() && t[i].id != 33;
        prop_assert_eq!(misfit(&t), member.then_some(t[i].id));
    }
}
