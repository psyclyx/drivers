//! Monitor and core disappear at independently observable accesses.
use super::*;
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
use probe::{Faulty, Removal};

async fn path(s: &World, regs: impl Mmio, t: &mut impl Monitor) -> Result<()> {
    let mut c = Controller::<_, _, 1, 4>::new_protected(regs, buffers(s), cfg(), SECURITY)?;
    c.start_protected(s, t).await?;
    c.suspend_protected(s, t).await?;
    c.resume_protected(s, t).await?;
    c.stop_protected(s, t).await
}

fn run(after: u64) -> u64 {
    let s = world();
    let plan = Removal::after(after);
    let regs = Faulty::new(s.mmio(), &plan);
    let view = Window::new(Faulty::new(s.mmio(), &plan), MONITOR);
    let mut t = Conduit::new(&s, view);
    let result = s
        .run_within(ms(20), path(&s, regs, &mut t))
        .expect("bounded");
    if after == u64::MAX {
        result.unwrap();
        s.with_device(|m, _| assert_eq!(m.failure(), None));
        let trace = s.records();
        assert_eq!(probe::audit::fences(&trace, r::MFC).count(), 0);
        assert_eq!(probe::audit::sync(&trace, r::MFC).count(), 0);
    } else {
        match result {
            Err(e) => assert_eq!(e, Error::Gone, "after {after}"),
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "after {after}"),
        }
    }
    plan.accesses()
}

#[test]
fn clean_path() {
    assert!(run(u64::MAX) > 2000);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("exynos-mfc protected removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}

#[test]
fn futures_are_send_and_bounded() {
    fn check(f: impl core::future::Future + Send) {
        assert_send(&f);
        let size = core::mem::size_of_val(&f);
        eprintln!("exynos-mfc protected future = {size} B");
        drop(f);
        assert!(size < 8192);
    }
    let storage = |address: u32, bytes| {
        Protected::new(
            (),
            Arena::new(Segment::new(BusAddr(u64::from(address)), bytes)).unwrap(),
        )
    };
    let b = Buffers::direct(
        storage(IMAGE, wire::FIRMWARE_BYTES),
        storage(IMAGE + wire::FIRMWARE_BYTES, wire::SYSTEM_BYTES),
    );
    let mut c = Controller::<_, _, 1, 4>::new_protected(ZeroMmio, b, cfg(), SECURITY).unwrap();
    let mut t = smccc_model::Model::default();
    check(c.start_protected(&NopHal, &mut t));
    check(c.suspend_protected(&NopHal, &mut t));
    check(c.resume_protected(&NopHal, &mut t));
    check(c.stop_protected(&NopHal, &mut t));
}
