//! Surprise removal, complete register coverage and DMA ordering.
mod common;
use common::*;
use hw::{Kind, time::ms};
use probe::{Faulty, Record, Removal, audit};
use qcom_qrtr_model::fixture;
use qmi::slimbus as service;
use slim_ngd::{Controller, Error, Mailbox, Pio, Receiver, Result, Suspend, Timeouts, regs};
use slim_ngd_model::{BAM, ModelConfig, Service};
use slimbus::{Access, Bus, Command, Manager, Space};

async fn exercise<M: hw::Mmio, Q: Mailbox, H: hw::Hal>(
    mut c: Controller<M, Q>,
    h: &H,
) -> Result<()> {
    let mut p = Service::default();
    c.start(&mut p, h).await?;
    assert_eq!(c.resolve(h, EA).await?, Some(la()));
    c.transfer(
        h,
        la(),
        Access::write(Space::Value, 0x20, &[0xff; 8]).unwrap(),
    )
    .await?;
    let mut buf = [0; 8];
    c.transfer(h, la(), Access::read(Space::Value, 0x20, &mut buf).unwrap())
        .await?;
    assert_eq!(buf, [0xff; 8]);
    c.command(
        h,
        Command::Reserve {
            owner: la(),
            slots: 9,
        },
    )
    .await?;
    c.command(h, Command::Reconfigure { owner: la() }).await?;
    c.suspend(&mut p, h, Suspend::Deferred).await?;
    c.resume(&mut p, h).await?;
    c.stop(&mut p, h).await
}
fn check(trace: &[probe::Stamped]) {
    let cfg = ModelConfig::default();
    let ngd = regs::base(cfg.revision, cfg.id);
    for (base, end, map) in [
        (0, ngd, regs::COMPONENT),
        (ngd, BAM, regs::NGD),
        (BAM, usize::MAX, LAYOUT.map()),
    ] {
        let local: Vec<_> = trace
            .iter()
            .filter_map(|event| {
                let mut r = event.record;
                if let Record::Mmio(io) = &mut r {
                    if !(base..end).contains(&io.offset) {
                        return None;
                    }
                    io.offset -= base;
                    assert!(
                        hw::regmap::lookup(map, io.offset).is_some(),
                        "{base:#x} {io:?}"
                    );
                }
                Some(r)
            })
            .collect();
        assert_eq!(audit::fences(&local, map).next(), None);
        assert_eq!(audit::sync(&local, map).next(), None);
    }
}
fn run(plan: &Removal, dma: bool) -> Result<()> {
    let (trace, r) = if dma {
        let s = world_dma(ModelConfig::default());
        let mut slots = Slots::new();
        let mmio = Faulty::new(s.mmio(), plan);
        let q = slots.backend(&s, &mmio, Some(Receiver::Words));
        let c = Controller::new(&mmio, q, fast())?;
        let result = s.run_within(ms(50), exercise(c, &s)).expect("bounded");
        (s.records(), result)
    } else {
        let s = world();
        let mmio = Faulty::new(s.mmio(), plan);
        let c = Controller::new(mmio, Pio, fast())?;
        let result = s.run_within(ms(50), exercise(c, &s)).expect("bounded");
        (s.records(), result)
    };
    if r.is_ok() {
        check(&trace);
    }
    r
}
#[test]
fn surprise_removal_at_every_access() {
    for dma in [false, true] {
        let clean = Removal::after(u64::MAX);
        run(&clean, dma).unwrap();
        let n = clean.accesses();
        println!("BAM {dma} {n} accesses");
        assert!(n > 30);
        for k in 0..=n {
            let plan = Removal::after(k);
            let result = run(&plan, dma);
            if plan.lost_reads() == 0 {
                assert_eq!(result, Ok(()), "BAM {dma} k={k}");
            } else {
                assert_eq!(result, Err(Error::Gone), "BAM {dma} k={k}");
            }
        }
    }
}
#[test]
fn ordering_without_removal() {
    let plan = Removal::after(u64::MAX);
    run(&plan, false).unwrap();
    run(&plan, true).unwrap();
}
async fn stack(s: &fixture::Host, plan: &Removal) -> core::result::Result<(), Kind> {
    let ngd = world();
    let mut peer = Service::default();
    let service =
        qrtr::Service::qmi(service::SERVICE, service::VERSION, service::INSTANCE).unwrap();
    fixture::exercise(
        s,
        plan,
        service,
        move |raw| peer.respond(raw),
        async |port| {
            let mut cfg = fast();
            cfg.timeouts.qmi = Timeouts::LINUX.qmi;
            let mut c = Controller::new(ngd.mmio(), Pio, cfg).map_err(fixture::kind)?;
            c.start(port, s).await.map_err(fixture::kind)?;
            assert_eq!(c.resolve(s, EA).await.map_err(fixture::kind)?, Some(la()));
            c.check_framer(port, s).await.map_err(fixture::kind)?;
            c.suspend(port, s, Suspend::Runtime)
                .await
                .map_err(fixture::kind)?;
            c.resume(port, s).await.map_err(fixture::kind)?;
            c.stop(port, s).await.map_err(fixture::kind)
        },
    )
    .await
}
#[test]
fn qrtr_glink_ipcc_removal() {
    let n = fixture::sweep(&stack);
    println!("IPCC {n} accesses");
    assert!(n > 10);
}
