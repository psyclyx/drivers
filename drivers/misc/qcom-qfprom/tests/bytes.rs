//! Corrected reads, bit cells and trimmed PHY input.
use proptest::prelude::*;
use qcom_qfprom::{Cell, Invalid, wire::range};
use qcom_qfprom::{Config, Controller, Error, canoe, holi};
use qcom_qfprom_model::Model;
use qcom_qfprom_model::ModelConfig;
use sim::{DMA_BASE, Sim, Width, trace};
#[test]
fn feature_words() {
    let mut device = Model::default();
    assert!(device.load(0x1e6, &[0x80, 0x02]));
    assert!(device.load(0x6024, &[0x12, 0x34, 0x56, 0x78, 0xff, 0xff, 0xff, 0xff]));
    let s = Sim::new(device, DMA_BASE);
    let mut c = Controller::new(s.mmio(), Config::HOLI).unwrap();
    assert_eq!(c.cell(holi::ADSP_VARIANT), Ok(10));
    assert_eq!(c.cell(holi::FEAT_CONF8), Ok(0x7856_3412));
    assert_eq!(
        s.run(holi::FEAT_CONF9.read(&mut c, &mut (), &s)),
        Ok(u64::from(u32::MAX))
    );
    let rec = s.trace();
    assert_eq!(rec.len(), 10);
    assert_eq!(trace::reads(&rec, 0x1e7), [(Width::W8, 2)]);
}
#[test]
fn gpu_bins() {
    // Every speed grade the phone tree lists, next to bytes and bits that
    // a wrong offset, width or shift would pick up.
    for (bin, gaming) in [(0u8, false), (138, true), (92, false), (0xff, true)] {
        let mut device = Model::new(ModelConfig {
            fill: if gaming { 0 } else { 0xff },
            ..ModelConfig::default()
        });
        assert!(device.load(0x6015, &[bin]));
        assert!(device.load(0x6026, &[if gaming { 1 << 5 } else { !(1 << 5) }]));
        let s = Sim::new(device, DMA_BASE);
        let c = Controller::new(s.mmio(), Config::HOLI).unwrap();
        assert_eq!(c.cell(holi::GPU_SPEED_BIN), Ok(u64::from(bin)));
        assert_eq!(c.cell(holi::GPU_GAMING_BIN), Ok(u64::from(gaming)));
        let rec = s.trace();
        assert_eq!(rec.len(), 2);
        assert_eq!(trace::reads(&rec, 0x6015), [(Width::W8, u64::from(bin))]);
        let word = c.cell(holi::FEAT_CONF8).unwrap();
        assert_eq!(word >> 21 & 1, u64::from(gaming));
    }
}
#[test]
fn hstx() {
    for code in 0..8u32 {
        let mut device = Model::default();
        let word = 0xf1ff_ffff | (code << 25);
        assert!(device.load(0x268, &word.to_le_bytes()));
        let s = Sim::new(device, DMA_BASE);
        let c = Controller::new(s.mmio(), Config::HOLI).unwrap();
        let field = c.cell(holi::QUSB_HSTX).unwrap();
        let tune = qusb2::Trim::from_efuse(field as u32, 0, 3).unwrap();
        assert_eq!(Some(tune), qusb2::Trim::from_efuse(word, 25, 3));
        assert_eq!(tune.apply(0xac), ((code as u8) << 4) | 0x0c);
        let rec = s.trace();
        assert_eq!(rec.len(), 1);
        assert_eq!(
            trace::reads(&rec, 0x26b),
            [(Width::W8, u64::from(word >> 24))]
        );
    }
}
#[test]
fn all_ones_and_removal() {
    let mut rom = Model::new(ModelConfig {
        span: 10,
        fill: 255,
        ..ModelConfig::default()
    });
    assert!(rom.load(0, &[0x3f]));
    let s = Sim::new(rom, DMA_BASE);
    let c = Controller::new(
        s.mmio(),
        Config {
            span: 10,
            presence: Some(0),
            ..Config::HOLI
        },
    )
    .unwrap();
    let field = Cell::bits(1, 9, 7, 64).unwrap();
    assert_eq!(c.cell(field), Ok(u64::MAX));
    s.with_device(|d, _| d.inject(Some(0)));
    assert_eq!(c.cell(field), Err(Error::Gone));
    s.with_device(|d, _| d.inject(None));
    assert_eq!(c.cell(field), Ok(u64::MAX));
    s.with_device(|d, _| d.vanish());
    assert_eq!(c.cell(field), Err(Error::Gone));
}
#[test]
fn checked_ranges() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let c = Controller::new(s.mmio(), Config::HOLI).unwrap();
    assert!(
        Controller::new(
            s.mmio(),
            Config {
                span: 10,
                presence: Some(10),
                ..Config::HOLI
            }
        )
        .is_err()
    );
    assert!(
        Controller::new(
            s.mmio(),
            Config {
                span: 0,
                presence: None,
                ..Config::HOLI
            }
        )
        .is_err()
    );
    assert_eq!(c.read(holi::SPAN, &mut []), Ok(()));
    let mut data = [0x44; 2];
    assert_eq!(
        c.read(holi::SPAN - 1, &mut data),
        Err(Error::Invalid(Invalid::Range))
    );
    assert_eq!(
        c.read(u32::MAX, &mut data),
        Err(Error::Invalid(Invalid::Range))
    );
    assert_eq!(data, [0x44; 2]);
    assert_eq!(s.records().len(), 0);
}
/// linux: qfprom_reg_read of SM8850 reads words, and canoe_qfprom_keepout
/// lists what no one may read.
#[test]
fn canoe_words_and_holes() {
    let mut device = Model::new(ModelConfig {
        span: canoe::SPAN as usize,
        words: true,
        keepout: canoe::KEEPOUT,
        ..ModelConfig::default()
    });
    assert!(device.load(0x142, &[0b1010_1000, 0b0000_1010]));
    assert!(device.load(0x783, &[1 << 6]));
    assert!(device.load(0x9dc, &[0xc0, 0x02]));
    let s = Sim::new(device, DMA_BASE);
    let c = Controller::new(s.mmio(), Config::CANOE).unwrap();
    assert_eq!(c.cell(canoe::GPU_SPEED_BIN), Ok(0x155));
    assert_eq!(c.cell(canoe::GPU_NIDEN), Ok(1));
    assert_eq!(c.cell(canoe::DEBUG_BUS), Ok(0));
    assert_eq!(c.cell(canoe::CPR_GFX), Ok(11));
    let rec = s.trace();
    assert_eq!(rec.len(), 4);
    assert_eq!(trace::reads(&rec, 0x140), [(Width::W32, 0x0aa8_0000)]);
    // Two words for an interval across a boundary.
    let mut out = [0; 4];
    c.read(0x141, &mut out).unwrap();
    assert_eq!(out, [0, 0xa8, 0x0a, 0]);
    assert_eq!(s.trace().len(), 6);
    for (at, len) in [(0x23, 1), (0x14c, 5), (0x26, 4), (0xecf, 2), (0, 0x1000)] {
        assert_eq!(
            c.read(at, &mut vec![0; len]),
            Err(Error::Invalid(Invalid::Range))
        );
    }
    assert_eq!(s.trace().len(), 6);
    assert_eq!(s.with_device(|d, _| d.forbidden), 0);
    for bad in [
        Config {
            presence: Some(0x90),
            ..Config::CANOE
        },
        Config {
            span: 0xffe,
            ..Config::CANOE
        },
    ] {
        assert!(Controller::new(s.mmio(), bad).is_err());
    }
}
proptest! {
#[test]
fn interval(span in any::<u32>(),offset in any::<u32>(),len in any::<usize>()){
let r=range(span,offset,len);
prop_assert_eq!(r.is_some(),u128::from(offset)+len as u128<=u128::from(span));
}
}
#[test]
fn futures() {
    let mut c = Controller::new(hw::testing::ZeroMmio, Config::HOLI).unwrap();
    let h = hw::NopHal::new();
    let mut bus = ();
    {
        let f = holi::ADSP_VARIANT.read(&mut c, &mut bus, &h);
        hw::testing::assert_send(&f);
        println!("cell {}", size_of_val(&f));
    }
}
