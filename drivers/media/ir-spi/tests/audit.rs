//! A burst through the GENI serial engine, removed at every access.
use hw::{error::Kind, time::ms};
use ir_spi::{Blaster, DUTY, Modulator};
use ir_spi_model::Receiver;
use probe::{Faulty, Removal, audit};
use qcom_geni::{Config, Controller as Adapter, Protocol, regs::GENI as MAP};
use qcom_geni_model::{GeniModel as Model, ModelConfig};
use sim::{DMA_BASE, Sim};

/// 24 MHz divided by five.
const HZ: u32 = 4_800_000;

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Kind>) {
    let mut chip = Model::new(ModelConfig::new(1));
    chip.spi = spi_model::TargetBus::default().with(0, Receiver::default());
    let s = Sim::new(chip, DMA_BASE);
    let m = Modulator::new(HZ, 38_000, DUTY).unwrap();
    let pattern = [200, 200, 100];
    let mut buffer = vec![0; m.size(&pattern).unwrap()];
    let burst = m.encode(&pattern, &mut buffer).unwrap();
    let result = s
        .run_within(ms(400), async {
            let cfg = Config::holi(Protocol::Spi, 24_000_000);
            let mut bus = Adapter::new(Faulty::new(s.mmio(), plan), cfg).map_err(|e| e.kind())?;
            bus.start(&s).await.map_err(|e| e.kind())?;
            let mut ir = Blaster::new(spi::Client {
                cs: 0,
                max_hz: 5_000_000,
                mode: spi::Mode::Mode0,
            });
            ir.send(&mut bus, &s, burst).await.map_err(|e| e.kind())
        })
        .expect("hung");
    (s, result)
}

#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    s.with_device(|d, _| {
        let marks = d.spi.target::<Receiver>(0).unwrap().marks(HZ);
        let cycles: Vec<_> = marks.iter().map(|m| (m.start, m.cycles)).collect();
        // 126 bits of 208.33 ns per period.
        assert_eq!(cycles, [(0, 7), (1920, 3)]);
    });
    let records = s.records();
    assert_eq!(audit::fences(&records, MAP).count(), 0);
    assert_eq!(audit::sync(&records, MAP).count(), 0);
    println!("{} accesses", plan.accesses());
    assert!(plan.accesses() > 30);
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}
