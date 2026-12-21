//! One removal plan spanning the arbiter, IMEM, secure calls and power hold.
use hw::time::ms;
use probe::{Faulty, Removal, audit};
use qcom_pshold::{Config, Controller, Error, Reason, Request, Result, Storage, Trigger};
use qcom_pshold_model::{Model, ModelConfig, PRIMARY, Pon, map, windows};
use qcom_scm::{Config as ScmConfig, Controller as Scm, wire::EXT_BYTES};
use qcom_scm_model::{CONDUIT, Conduit, Model as Firmware};
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::ArbModel;
use sim::{DMA_BASE, Sim};
fn run(plan: &Removal, clean: bool) -> Result<()> {
    let mut arb = ArbModel::new(qcom_spmi_model::ModelConfig::default());
    arb.assign(0, PRIMARY, 0, true);
    arb.bus = ModelConfig::default().bus();
    let s = Sim::new(arb, DMA_BASE);
    let power = Sim::new(Model::default(), DMA_BASE);
    let fw = Sim::new(Firmware::default(), DMA_BASE);
    let mmio = Faulty::new(power.mmio(), plan);
    let adapter = Faulty::new(s.mmio(), plan);
    let monitor = Conduit::new(&fw, Faulty::new(fw.mmio(), plan));
    let result = s
        .run_within(ms(100), async {
            let mut b = Arb::new(
                qcom_spmi_model::windows(&adapter),
                ArbConfig {
                    channels: 1,
                    ..ArbConfig::HOLI
                },
            );
            b.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            let mut service = Scm::new(monitor, fw.alloc(EXT_BYTES, 64), ScmConfig::probe(2));
            service.start(&fw).map_err(|e| {
                assert_eq!(e, qcom_scm::Error::Gone);
                Error::Gone
            })?;
            let (hold, imem) = windows(&mmio);
            let mut c = Controller::new(
                hold,
                imem,
                Storage::spare(PRIMARY, false),
                Config::single(PRIMARY),
            )?;
            c.start(&mut b, &s).await?;
            c.causes(&mut b, &s, 0).await?;
            c.trigger(&mut b, &s, Trigger::Rtc, true).await?;
            c.watchdog(&mut b, &s, true).await?;
            let request = Request::reboot(Some(Reason::Recovery), false, true);
            c.prepare(&mut b, &s, request).await?;
            c.cancel(&mut b, &s).await?;
            c.prepare(&mut b, &s, request).await?;
            c.issue(&mut service, &power).await?;
            Ok(())
        })
        .expect("power operation hung");
    if clean {
        s.with_device(|d, _| {
            let p = d.bus.target::<Pon>(PRIMARY).unwrap();
            assert!(p.valid);
            assert_eq!(p.route(), [0x97, 0x99]);
        });
        power.with_device(|d, _| assert_eq!(d.issued, [0x7766_5502]));
        fw.with_device(|d, _| {
            assert!(d.valid);
            let r = d.requests.last().unwrap();
            assert_eq!(r.function.raw(), 0xc200_0902);
            assert_eq!(r.info, 1);
            assert_eq!(r.arguments, [0; 10]);
        });
        for (trace, regs) in [
            (s.records(), qcom_spmi_model::map()),
            (power.records(), map()),
            (fw.records(), CONDUIT),
        ] {
            assert_eq!(audit::fences(&trace, regs).count(), 0);
            assert_eq!(audit::sync(&trace, regs).count(), 0);
        }
    }
    result
}
#[test]
fn audit_and_removal() {
    let clean = Removal::after(u64::MAX);
    run(&clean, true).unwrap();
    println!("{} accesses", clean.accesses());
    assert!(clean.accesses() > 20);
    for k in 0..=clean.accesses() {
        let plan = Removal::after(k);
        match run(&plan, false) {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
