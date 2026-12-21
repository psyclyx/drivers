//! Register coverage and exhaustive surprise removal.
mod common;
use common::*;
use dma_model::Model;
use exynos_dp::{Controller, Error, Events, Result, regs};
use exynos_dp_model::resources;
use hw::{Mmio, time::ms};
use probe::{Faulty, Record, Removal, audit};

async fn exercise(s: &S, m: &impl Mmio) -> Result<()> {
    let mut c = Controller::new(m, config())?;
    let mut dma = Model::default();
    let mut op = resources(s);
    let result = async {
        c.start(s, &mut op).await?;
        c.probe(s).await?;
        c.read_edid(s, 0, &mut [0; 128]).await?;
        c.train(s, &mut op).await?;
        c.video(s, mode(), None).await?;
        c.start_audio(s, &mut dma, playback()).await?;
        s.with_device(|m, _| {
            m.raise(Events {
                video: 128,
                audio: 64,
                ..Events::default()
            });
        });
        let e = c.irq_handle().take_irq()?;
        c.on_irq(e)?;
        c.stop_audio(s, &mut dma).await?;
        c.stop_video(s)?;
        c.sink_power(s, false).await?;
        c.stop(s, &mut op).await
    }
    .await;
    if result == Err(Error::Gone) {
        if dma.active() {
            dma::Channel::stop(&mut dma, s).await.unwrap();
        }
        c.release_removed(s, &mut op).await?;
    }
    assert!(!dma.active());
    result
}
#[test]
fn link_register_coverage() {
    let (s, _) = world();
    s.run(exercise(&s, &s.mmio())).unwrap();
    let records: Vec<_> = s.records().into_iter().map(|r| r.record).collect();
    for rec in &records {
        if let Record::Mmio(io) = rec {
            assert!(
                hw::regmap::lookup(regs::LINK, io.offset).is_some(),
                "{io:?}"
            );
        }
    }
    assert!(audit::fences(&records, regs::LINK).next().is_none());
    assert!(audit::sync(&records, regs::LINK).next().is_none());
}
#[test]
fn surprise_removal_at_every_access() {
    let run = |k| {
        let (s, _) = world();
        let removal = Removal::after(k);
        let m = Faulty::new(s.mmio(), &removal);
        let r = s.run_within(ms(40), exercise(&s, &m)).expect("bounded");
        if removal.lost_reads() > 0 {
            assert_eq!(r, Err(Error::Gone), "k={k}");
        } else {
            r.unwrap();
        }
        s.with_device(|m, _| assert_eq!(m.held(), (false, None)));
        removal.accesses()
    };
    let n = run(u64::MAX);
    assert!(n > 500);
    for k in 0..=n {
        run(k);
    }
}
