//! OEM reports over the same corrected aperture as byte reads.
use hw::regmap::Width;
use probe::{Faulty, Removal, audit, query};
use qcom_qfprom::{
    Config, Controller, Error, Invalid,
    oem::{Binding, Stage, Words},
    regs::OEM,
};
use qcom_qfprom_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};

const CFG: Config = Config {
    span: 32,
    presence: Some(2),
    ..Config::HOLI
};
const WORDS: Words = Words {
    config: 28,
    anti: 8,
};

fn world(c: u32, a: u32) -> Sim<Model> {
    let mut m = Model::new(ModelConfig {
        span: CFG.span as usize,
        fill: 0,
        ..ModelConfig::default()
    });
    assert!(m.load(WORDS.config as usize, &c.to_le_bytes()));
    assert!(m.load(WORDS.anti as usize, &a.to_le_bytes()));
    Sim::new(m, DMA_BASE)
}

#[test]
fn reports() {
    for c in [0, 1, 0x8000_0000, u32::MAX] {
        for a in [0, 0x0100_0000, 1, u32::MAX] {
            let h = world(c, a);
            let rom = Controller::new(h.mmio(), CFG).unwrap();
            let stage = rom.oem_stage(WORDS).unwrap();
            let (expected, base, clear) = if c == 0 {
                (Stage::Off, Binding::Unknown, Binding::On)
            } else if a == 0 {
                (Stage::One, Binding::Unknown, Binding::On)
            } else {
                (Stage::Two, Binding::Off, Binding::Off)
            };
            assert_eq!(stage, expected);
            assert_eq!(stage.binding(None), base);
            assert_eq!(stage.binding(Some(false)), clear);
            assert_eq!(stage.binding(Some(true)), Binding::On);
            let trace = h.records();
            assert!(query::only_reads(&trace));
            assert_eq!(audit::sync(&trace, OEM).count(), 0);
            for (index, (offset, width, value)) in
                [(28, Width::W32, c), (8, Width::W32, a), (2, Width::W8, 0)]
                    .into_iter()
                    .enumerate()
            {
                assert_eq!(query::find_read(&trace, offset, |_| true), Some(index));
                assert!(query::reads(&trace, offset).eq([(width, u64::from(value))]));
            }
        }
    }
}

#[test]
fn partial_or_alias() {
    let h = world(0, 0);
    let rom = Controller::new(h.mmio(), CFG).unwrap();
    for (config, anti) in [(1, 4), (4, 1), (4, 4), (4, 32), (32, 4), (4, u32::MAX - 3)] {
        assert_eq!(
            rom.oem_stage(Words { config, anti }),
            Err(Invalid::Range.into())
        );
    }
    let short = Controller::new(h.mmio(), Config { span: 31, ..CFG }).unwrap();
    assert_eq!(short.oem_stage(WORDS), Err(Invalid::Range.into()));
    assert_eq!(h.records().len(), 0);
}

#[test]
fn interrupted() {
    let h = world(0, 0);
    for k in 0..=3 {
        let plan = Removal::after(k);
        let rom = Controller::new(Faulty::new(h.mmio(), &plan), CFG).unwrap();
        let expected = if k == 3 {
            Ok(Stage::Off)
        } else {
            Err(Error::Gone)
        };
        assert_eq!(rom.oem_stage(WORDS), expected);
        assert_eq!(plan.accesses(), 3);
    }
}
