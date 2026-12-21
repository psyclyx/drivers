//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
mod common;
use dsi_model::CLIENT;
use exynos_dsim::Error;
use exynos_dsim_model::{Host, bind, map};

fn run(plan: &Removal) -> (Sim<Host>, Result<(), Error>) {
    let s = Sim::new(Host::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = bind(&m, common::config())?;
            c.configure(&s).await?;
            c.start(&s).await?;
            c.interrupts(true)?;
            CLIENT.brightness(&mut c, &s, 0x1234).await?;
            CLIENT.read(&mut c, &s, 0x52, &mut [0; 2]).await?;
            c.irq_handle().take_irq()?;
            c.suspend(&s).await?;
            c.resume(&s).await?;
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
    let regs = map();
    for record in &trace {
        if let probe::Record::Mmio(io) = &record.record {
            assert!(hw::regmap::lookup(regs, io.offset).is_some(), "{io:?}");
        }
    }
    assert_eq!(audit::fences(&trace, regs).count(), 0);
    assert_eq!(audit::sync(&trace, regs).count(), 0);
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
fn rejected_mask_updates_do_not_publish_a_live_or_stopped_link() {
    use exynos_dsim::{
        State,
        regs::{CLK_CTRL, FRAME_DONE, INTMSK, IRQ_MASK, TX_HS},
    };
    use probe::fault::DropWrites;
    let s = Sim::new(Host::default(), DMA_BASE);
    let blocked = Faulty::new(
        s.mmio(),
        DropWrites {
            offset: INTMSK.offset,
        },
    );
    let mut c = bind(&blocked, common::config()).unwrap();
    s.run(c.configure(&s)).unwrap();
    s.run(c.start(&s)).unwrap();
    assert!(c.interrupts(true).is_err());
    s.with_device(|d, _| {
        d.set(INTMSK, !IRQ_MASK);
        d.raise(FRAME_DONE);
    });
    assert!(s.irq_asserted());
    assert!(c.interrupts(false).is_err());
    assert!(s.run(c.suspend(&s)).is_err());
    assert_eq!(c.state(), State::Failed);
    s.with_device(|d, _| {
        assert_eq!(d.reg(CLK_CTRL) & TX_HS, TX_HS);
        d.set(INTMSK, u32::MAX);
    });
    s.run(c.stop(&s)).unwrap();
    s.run(c.configure(&s)).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|d, _| d.raise(FRAME_DONE));
    assert!(!s.irq_asserted());
}

#[test]
fn noncontinuous_start_requires_a_latched_high_speed_request() {
    use exynos_dsim::{Fault, State, regs::CLK_CTRL};
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut cfg = common::config();
    cfg.mode.link.continuous = false;
    let blocked = Faulty::new(
        s.mmio(),
        probe::fault::DropWrites {
            offset: CLK_CTRL.offset,
        },
    );
    let mut c = bind(&blocked, cfg).unwrap();
    s.run(c.configure(&s)).unwrap();
    assert_eq!(s.run(c.start(&s)), Err(Error::Device(Fault::HighSpeed)));
    assert_eq!(c.state(), State::Failed);
}
