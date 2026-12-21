//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
mod common;
use exynos_decon::{Error, Frame, regs::MAIN};
use exynos_decon_model::{Display, bind};

fn run(plan: &Removal) -> (Sim<Display>, Result<(), Error>) {
    let s = Sim::new(Display::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let cfg = common::config();
            let mut c = bind(&m, cfg)?;
            c.reset(&s).await?;
            c.configure(&s)?;
            let windows = [common::solid(cfg.timing)];
            c.commit(&s, &Frame::new(&windows)).await?;
            c.wait_frame(&s).await?;
            c.idle(&s).await?;
            c.stop(&s).await?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MAIN).count(), 0);
    assert_eq!(audit::sync(&trace, MAIN).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

#[test]
fn lost_interrupt_enable_prevents_frame_submission() {
    use exynos_decon::regs::{DECON_INT_EN, DECON_INT_EN_EXTRA, TRIG_CON};
    let cfg = common::config();
    for reg in [DECON_INT_EN, DECON_INT_EN_EXTRA, TRIG_CON] {
        let s = Sim::new(Display::default(), DMA_BASE);
        let blocked = Faulty::new(s.mmio(), probe::fault::DropWrites { offset: reg.offset });
        let mut c = bind(&blocked, cfg).unwrap();
        assert!(c.configure(&s).is_err());
        assert!(
            c.submit(&s, &Frame::new(&[common::solid(cfg.timing)]))
                .is_err()
        );
    }
}

#[test]
fn ignored_irq_mask_blocks_stop_during_takeover() {
    let cfg = common::config();
    let (s, mut prev) = common::world(cfg);
    s.run(prev.commit(&s, &Frame::new(&[common::solid(cfg.timing)])))
        .unwrap();
    let blocked = Faulty::new(
        s.mmio(),
        probe::fault::DropWrites {
            offset: exynos_decon::regs::DECON_INT_EN.offset,
        },
    );
    let mut c = bind(&blocked, cfg).unwrap();
    assert_eq!(c.adopt(&s).unwrap(), 1);
    assert!(s.run(c.stop(&s)).is_err());
    assert_eq!(c.state(), exynos_decon::State::Failed);
}

#[test]
fn lost_tear_mask_keeps_pending_frame_and_blocks_shutdown() {
    use exynos_decon::regs::{HW_TRIG_EN, HW_TRIG_MASK_DECON, TRIG_CON};
    struct Mask(core::cell::Cell<bool>);
    impl probe::fault::Plan for Mask {
        fn write(&self, _: u64, offset: usize, _: hw::regmap::Width, v: u64) -> Option<u64> {
            (!(self.0.get()
                && offset == TRIG_CON.offset
                && v & u64::from(HW_TRIG_EN | HW_TRIG_MASK_DECON) == u64::from(HW_TRIG_MASK_DECON)))
            .then_some(v)
        }
    }
    let block = Mask(core::cell::Cell::new(true));
    let mut cfg = common::config();
    cfg.timing.trigger = exynos_decon::Trigger::Te1;
    let s = Sim::new(Display::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), &block);
    let mut c = bind(&m, cfg).unwrap();
    c.configure(&s).unwrap();
    assert!(
        s.run(c.commit(&s, &Frame::new(&[common::solid(cfg.timing)])))
            .is_err()
    );
    assert!(c.pending());
    assert!(s.run(c.stop(&s)).is_err());
    block.0.set(false);
    s.run(c.stop(&s)).unwrap();
    assert!(!c.pending());
}
