//! Register ordering and surprise removal on every access boundary.
use exynos_dbgc::{
    Controller, Error,
    plugins::{Detector, ELD, S2D, Scan},
};
use exynos_dbgc_model::{CONFIG, Firmware};
use gs_mailbox::regs::MBOX;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Firmware>, Result<(), Error>) {
    let s = Sim::new(Firmware::default(), DMA_BASE);
    let timer = s.alloc(4, 4);
    s.with_device(|d, _| {
        d.sjtag = Some(exynos_dbgc_model::Sjtag {
            status: 0x10,
            ticks: 36,
            timer: hw::DmaBuffer::bus_addr(&timer),
        });
    });
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(m, CONFIG)?;
            c.start(&s).await?;
            c.sjtag_status(&s).await?;
            c.sjtag_time(&s, &timer).await?;
            let det = c.open(&s, ELD).await?;
            let scan = c.open(&s, S2D).await?;
            c.detector(
                &s,
                det,
                Detector::Initialize {
                    interval: 25,
                    warnings: 4,
                    online: 7,
                },
            )
            .await?;
            c.detector(&s, det, Detector::Enable(true)).await?;
            assert_eq!(c.detector(&s, det, Detector::Enabled).await?, Some(true));
            c.scan(
                &s,
                scan,
                Scan::Block {
                    enabled: true,
                    index: 55,
                },
            )
            .await?;
            c.close(&s, scan).await?;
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
    assert_eq!(audit::fences(&trace, MBOX).count(), 0);
    assert_eq!(audit::sync(&trace, MBOX).count(), 0);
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
