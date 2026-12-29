//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_qfprom::regs::QFPROM;
use qcom_qfprom::{Config, Controller, Error, canoe, holi};
use qcom_qfprom_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(
                m,
                Config {
                    presence: Some(0x1e6),
                    ..Config::HOLI
                },
            )?;
            c.cell(holi::ADSP_VARIANT)?;
            c.cell(holi::GPU_SPEED_BIN)?;
            c.cell(holi::GPU_GAMING_BIN)?;
            c.cell(holi::FEAT_CONF8)?;
            c.cell(holi::FEAT_CONF9)?;
            holi::QUSB_HSTX.read(&mut c, &mut (), &s).await?;
            c.read(0x6024, &mut [0; 8])?;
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
    assert_eq!(audit::fences(&trace, QFPROM).count(), 0);
    assert_eq!(audit::sync(&trace, QFPROM).count(), 0);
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
/// The same sweep with the word reads of SM8850.
#[test]
fn canoe_removal() {
    let run = |plan: &Removal| {
        let s = Sim::new(
            Model::new(ModelConfig {
                span: canoe::SPAN as usize,
                words: true,
                keepout: canoe::KEEPOUT,
                ..ModelConfig::default()
            }),
            DMA_BASE,
        );
        let r = Controller::new(
            Faulty::new(s.mmio(), plan),
            Config {
                presence: Some(0x142),
                ..Config::CANOE
            },
        )
        .and_then(|c| {
            c.cell(canoe::GPU_SPEED_BIN)?;
            c.cell(canoe::DISPLAY)?;
            c.read(0x141, &mut [0; 8])
        });
        assert_eq!(audit::fences(&s.records(), QFPROM).count(), 0);
        assert_eq!(s.with_device(|d, _| d.forbidden), 0);
        r
    };
    let plan = Removal::after(u64::MAX);
    run(&plan).unwrap();
    // Three intervals of one, one and three words, and a presence word each.
    assert_eq!(plan.accesses(), 8);
    for k in 0..plan.accesses() {
        assert_eq!(run(&Removal::after(k)), Err(Error::Gone), "k={k}");
    }
}
