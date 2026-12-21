//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_pdphy::{Controller, Error, Filter, Irq, Tx};
use qcom_pdphy_model::{CONFIG, PAGES, SINK, bus, packet};
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, map, windows};
use sim::{DMA_BASE, Sim};
use usb_pd::Reset;
fn model() -> ArbModel {
    let mut dev = ArbModel::new(ModelConfig::default());
    for (i, page) in PAGES.into_iter().enumerate() {
        dev.assign(i as u16, page, 0, true);
    }
    dev.bus = bus();
    dev
}

fn run(plan: &Removal, op: u8) -> (Sim<ArbModel>, Result<(), Error>) {
    let s = Sim::new(model(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut b = Arb::new(
                windows(&m),
                ArbConfig {
                    channels: PAGES.len() as u16,
                    ..ArbConfig::HOLI
                },
            );
            b.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            match op {
                0 => {
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s, SINK, Filter::PORT).await?;
                    c.send(&mut b, &s, Tx::Message(packet()), || Irq(4)).await?;
                    c.stop(&mut b, &s).await?;
                }
                1 => {
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s, SINK, Filter::PORT).await?;
                    c.bist(&mut b, &s, Some(8)).await?;
                    c.send(&mut b, &s, Tx::Signal(Reset::Hard), || Irq(1))
                        .await?;
                    c.configure(&mut b, &s, SINK, Filter::PORT).await?;
                }
                _ => unreachable!(),
            }
            Ok(())
        })
        .expect("hung");
    (s, result)
}
fn audit_and_removal(op: u8) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, op);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map()).count(), 0);
    assert_eq!(audit::sync(&trace, map()).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, op).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn packet_transfer() {
    audit_and_removal(0);
}
#[test]
fn hard_reset() {
    audit_and_removal(1);
}
