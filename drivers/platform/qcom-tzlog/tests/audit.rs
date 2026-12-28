//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_scm_model::fixture::{exercise, kind, sweep};
use qcom_tzlog::{
    Controller, Cursor, Error, Features, Ownership, Shared, Target, Unsupported, ctrl::HEADER,
    shared::ENVELOPE,
};
use qcom_tzlog_model::{Model, ModelConfig, SIZE, reply};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let cfg = s.with_device(|d, _| d.config().host());
        let mut ctl = Controller::new(&m, cfg)?;
        ctl.start(&s)?;
        let mut buf = [0; SIZE];
        let img = ctl.snapshot(&s, &mut buf)?;
        assert_eq!(img.cpu(1)?.warm.entry, 21);
        assert_eq!(img.interrupt(0)?.counts[0], 210);
        let mut out = [0; 5];
        img.ring()?.read(&mut Cursor::default(), &mut out)?;
        assert_eq!(&out, b"ready");
        ctl.stop(&s);
        Ok(())
    })();
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, HEADER).count(), 0);
    assert_eq!(audit::sync(&trace, HEADER).count(), 0);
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
fn monitor_conduit() {
    for (sealed, minor) in [(false, 0), (false, 2), (true, 2), (true, 4), (false, 4)] {
        let total = sweep(&async |s, plan| {
            exercise(s, plan, async |fw| {
                let cfg = Features {
                    sealed,
                    diag: if minor == 0 {
                        0
                    } else {
                        (9 << 22) | (minor << 12)
                    },
                    ..ModelConfig::default().features
                };
                s.with_device(|m, _| m.respond_with(move |cx, r| reply(cfg, cx, r)));
                // The SM8850 has the newer query and the choice of extent.
                let found = if minor == 4 {
                    Features::query_status(fw, s).await
                } else {
                    Features::query(fw, s).await
                }
                .map_err(kind)?;
                assert_eq!(found, cfg);
                let size = found.application_bytes();
                let area = s.alloc(size, 4096);
                let mut channel = Shared::new(area, found).ok().unwrap();
                channel.register(fw, s).await.map_err(kind)?;
                assert_eq!(channel.state(), Ownership::Registered);
                if sealed {
                    let mut export = Shared::new(s.alloc(size + 4096, 4096), found).ok().unwrap();
                    for src in [Target::Monitor, Target::Applications] {
                        let all = export.export_all(fw, s, src).await;
                        if minor == 4 {
                            assert_eq!(all.map_err(kind)?, ENVELOPE + 4);
                        } else {
                            assert_eq!(all, Err(Unsupported::Extent.into()));
                        }
                        let n = export.export(fw, s, src).await.map_err(kind)?;
                        assert_eq!(n, ENVELOPE + 4);
                        let mut opaque = [0; ENVELOPE + 4];
                        export.envelope(&mut opaque).map_err(kind)?;
                        assert_eq!(&opaque[ENVELOPE..], &0x5f20_4b3au32.to_le_bytes());
                    }
                    assert!(export.into_buffer().is_ok());
                } else {
                    let mut buf = vec![0; size];
                    let data = channel.applications(s, &mut buf).map_err(kind)?;
                    let mut out = [0; 4];
                    data.read(&mut Cursor::default(), &mut out).map_err(kind)?;
                    assert_eq!(&out, b"open");
                }
                // No further device access after the simulated reset.
                channel.after_reset(s);
                assert!(channel.into_buffer().is_ok());
                Ok(())
            })
            .await
        });
        println!("sealed={sealed} minor={minor} {total} monitor accesses");
    }
}
