//! Power transition, role and offload audits.
mod common;
use common::*;
use dwc3_msm::{
    Controller, Error, Result, Route, Session,
    dbm::{Dbm, Flags, Pipe},
    gsi::Gsi,
    regs,
};
use dwc3_msm_model::resources;
use hw::{BusAddr, Mmio, Segment, time::ms};
use probe::{
    audit,
    fault::{Faulty, Removal},
};

async fn lifecycle(s: &S, mmio: impl Mmio) -> Result<()> {
    let mut c = Controller::new(&mmio, config());
    let mut op = resources(s);
    let result = async {
        c.start(s, &mut op, GADGET).await?;
        c.connected()?;
        s.with_device(|m, _| m.event(0x200c, false));
        let event = c.irq_handle().take_irq()?;
        let notice = c.on_irq(event);
        assert_eq!(notice.p3, Some(false));
        assert!(notice.wake_gadget);
        let mut g = Gsi::new(&mmio, gsi_cfg(), [buffers(s)])?;
        g.setup(s)?;
        g.configure(s, channel(1))?;
        g.connect(s, 1, BusAddr(0x4000))?;
        g.enable(s)?;
        g.arm_out(s, 1)?;
        g.suspend(s).await?;
        g.resume(s)?;
        g.stop(s).await?;
        let mut dbm = Dbm::new(&mmio, Segment::new(BusAddr(0x8000), 256), fast())?;
        let mut trbs = s.alloc(32, 16);
        dbm.bind(
            s,
            Pipe {
                channel: 1,
                endpoint: 4,
                fifo: Segment::new(BusAddr(0x20_0000), 0x2000),
                ioc: true,
                flags: Flags::PRODUCER,
            },
        )?;
        dbm.prepare(s, 1, &mut trbs, 0x9000, true)?;
        dbm.reset_endpoint(s, 1).await?;
        dbm.unbind(1)?;
        c.switch(s, &mut op, Some(HOST)).await?;
        c.suspend(s, &mut op, SLEEP).await?;
        c.resume(s, &mut op).await?;
        c.switch(
            s,
            &mut op,
            Some(Session {
                route: Route::Usb2,
                ..GADGET
            }),
        )
        .await
    }
    .await;
    result.and(c.stop(s, &mut op).await)
}

#[test]
fn dma_publication_and_sync() {
    let (s, _) = world();
    s.run(lifecycle(&s, s.mmio())).unwrap();
    let records = s.records();
    assert!(audit::fences(&records, regs::MSM).next().is_none());
    assert!(audit::sync(&records, regs::MSM).next().is_none());
    s.with_device(|m, _| {
        assert_eq!(m.held(), []);
        assert!(m.violations().is_empty(), "{:?}", m.violations());
    });
}

#[test]
fn surprise_removal_at_every_access() {
    let run = |k| {
        let (s, _) = world();
        let remove = Removal::after(k);
        let mmio = Faulty::new(s.mmio(), &remove);
        let result = s.run_within(ms(250), lifecycle(&s, mmio)).expect("bounded");
        if remove.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
        }
        s.with_device(|m, _| assert_eq!(m.held(), [], "k={k}"));
        remove.accesses()
    };
    let n = run(u64::MAX);
    println!("{n} accesses");
    assert!(n > 150);
    for k in 0..=n {
        run(k);
    }
}
