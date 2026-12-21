//! Rebase each simulated window before register auditing. Surprise
//! removal counts every access across all six mappings together.
mod common;
use common::{DP, S, WAKE, bring_up, check_stop, config, world};
use dp::Drive;
use exynos_usbdrd::{
    Controller, Error, Line, Result,
    regs::{blk, combo, debug, eusb, link, tca},
};
use exynos_usbdrd_model::{BLK, COMBO, DEBUG, END, EUSB, LINK, TCA, resources, windows};
use hw::{
    Mmio,
    time::{ms, us},
};
use probe::{Faulty, Record, Removal, audit};
use usb_pd::typec::Orientation;

async fn exercise(s: &S, m: &impl Mmio) -> Result<()> {
    let mut p = Controller::new(windows(m), config())?;
    let mut set = resources(s);
    let result = async {
        p.start(s, Orientation::Cc1, true, &mut set).await?;
        p.eusb_state()?;
        p.configure_dp(s, DP).await?;
        p.activate_dp(s).await?;
        p.drive(s, [Drive::request(9); 4]).await?;
        p.leave_dp(s).await?;
        p.suspend(s, WAKE).await?;
        s.with_device(|m, _| m.wake(Line::Wake));
        let irq = p.irq_handle().capture(Line::Wake)?;
        assert!(p.on_capture(s, irq).await?.is_some());
        p.resume(s).await?;
        p.stop(s, &mut set).await
    }
    .await;
    if result == Err(Error::Gone) {
        p.release_removed(s, &mut set).await?;
    }
    result
}

#[test]
fn per_window_audits() {
    let (s, _) = world();
    s.run(exercise(&s, &s.mmio())).unwrap();
    let records = s.records();
    for (start, end, map) in [
        (BLK, EUSB, blk::BLKCON),
        (EUSB, DEBUG, eusb::EUSB),
        (DEBUG, COMBO, debug::EUSB_PHY),
        (COMBO, TCA, combo::COMBO),
        (TCA, LINK, tca::TCA),
        (LINK, END, link::LINK),
    ] {
        let mut found = false;
        let local: Vec<_> = records
            .iter()
            .filter_map(|s| {
                let mut r = s.record;
                if let Record::Mmio(io) = &mut r {
                    if !(start..end).contains(&io.offset) {
                        return None;
                    }
                    io.offset -= start;
                    assert!(
                        hw::regmap::lookup(map, io.offset).is_some(),
                        "{start:x} {io:?}"
                    );
                    found = true;
                }
                Some(r)
            })
            .collect();
        assert!(found);
        assert!(audit::fences(&local, map).next().is_none());
        assert!(audit::sync(&local, map).next().is_none());
    }
    s.with_device(|m, _| assert_eq!(m.violations(), 0));
}

#[test]
fn cancellation_during_crossbar_wait_masks_events() {
    let (s, mut p) = world();
    bring_up(&s, &mut p);
    s.with_device(|m, _| m.set(TCA, tca::INTR_EN, 0x400));
    assert!(s.run_within(us(1), p.low_power(&s, true)).is_none());
    s.with_device(|m, _| assert_eq!(m.get(TCA, tca::INTR_EN), 0x403));
    check_stop(&s, &mut p);
    s.with_device(|m, _| assert_eq!(m.get(TCA, tca::INTR_EN), 0x400));
}

#[test]
fn surprise_removal_at_every_access() {
    let run = |k| {
        let (s, _) = world();
        let remove = Removal::after(k);
        let m = Faulty::new(s.mmio(), &remove);
        let result = s.run_within(ms(30), exercise(&s, &m)).expect("bounded");
        if remove.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
        }
        s.with_device(|m, _| assert_eq!(m.votes(), 0));
        remove.accesses()
    };
    let n = run(u64::MAX);
    println!("combo PHY {n} accesses");
    assert!(n > 1000);
    for k in 0..=n {
        run(k);
    }
}
