//! Steppings, calibration source data, cells and silicon changes.
use gs_chipid::{Config, Controller, Error, Fault, Identity, Invalid, Product, Unsupported, wire};
use gs_chipid_model::{Model, ModelConfig};
use hw::{
    NopHal,
    testing::{PresetMmio, assert_send},
};
use nvmem::{Cell, Reader};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
#[test]
fn generations() {
    for (chip, major, kind, package, n) in [
        (Product::Gs101, 2, 0x12, 1, 58),
        (Product::Gs201, 5, 0x17, 3, 66),
        (Product::Zuma, 2, 0x12, 3, 86),
        (Product::ZumaPro, 2, 0x12, 3, 82),
    ] {
        let cfg = ModelConfig {
            product: chip as u32 | 0x112,
            revision: 0x0357_0000,
            unique: 0x1011_1213_1415_1617,
            ..ModelConfig::default()
        };
        let h = Sim::new(Model::new(cfg), DMA_BASE);
        let c = Controller::new(h.mmio(), Config::FULL).unwrap();
        let info = c.identify().unwrap();
        assert_eq!(
            info,
            Identity {
                product: chip,
                major,
                minor: 7,
                package,
                soc_type: kind,
                dvfs: 12
            }
        );
        assert_eq!(info.revision(), major << 4 | 7);
        assert_eq!(c.unique_id(), Ok(cfg.unique));
        assert_eq!(c.tuning(), Ok(cfg.tuning));
        let mut buf = [0xff; 90];
        assert_eq!(
            c.raw(&mut buf[..n - 1]),
            Err(Error::Invalid(Invalid::Range))
        );
        assert_eq!(buf, [0xff; 90]);
        assert_eq!(c.raw(&mut buf), Ok(n));
        assert_eq!(&buf[..6], &cfg.unique.to_le_bytes()[..6]);
        assert_eq!(&buf[6..n - 16], &cfg.hpm[..n - 22]);
        assert_eq!(&buf[n - 16..n], &cfg.asv[..16]);
        assert_eq!(buf[n], 255);
    }
}
#[test]
fn bounded_cells() {
    let cfg = ModelConfig {
        unique: u64::MAX,
        ..ModelConfig::default()
    };
    let h = Sim::new(Model::new(cfg), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::FULL).unwrap();
    for (off, n) in [
        (12, 1),
        (10, 4),
        (0x8fff, 1),
        (0xa03f, 2),
        (0xc31f, 2),
        (u32::MAX, 2),
    ] {
        assert_eq!(
            c.read(off, &mut [0; 4][..n]),
            Err(Error::Invalid(Invalid::Range))
        );
    }
    assert_eq!(h.records().len(), 0);
    let field = Cell::bits(0x9000, 64, 8 * 11 + 6, 14).unwrap();
    assert_eq!(
        h.run(field.read(&mut c, &mut (), &h)),
        Ok(0x0d_0c0b >> 6 & 0x3fff)
    );
    assert_eq!(c.unique_id(), Ok(u64::MAX));
    h.with_device(|d, _| d.inject(0));
    assert_eq!(c.tuning(), Err(Error::Device(Fault::Changed)));
    assert_eq!(
        c.identify(),
        Err(Error::Unsupported(Unsupported::Product(0)))
    );
    h.with_device(|d, _| d.vanish());
    assert_eq!(c.identify(), Err(Error::Gone));
}
#[test]
fn mappings() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let cfg = Config {
        span: 12,
        expected: Some(Product::ZumaPro),
    };
    let c = Controller::new(h.mmio(), cfg).unwrap();
    assert_eq!(c.identify(), Err(Error::Invalid(Invalid::Range)));
    assert_eq!(c.unique_id(), Ok(0));
    let other = Controller::new(
        h.mmio(),
        Config {
            expected: Some(Product::Zuma),
            ..Config::FULL
        },
    )
    .unwrap();
    assert_eq!(
        other.identify(),
        Err(Error::Unsupported(Unsupported::Product(
            Product::ZumaPro as u32
        )))
    );
}
#[test]
fn send() {
    let regs = PresetMmio(&[(0, Product::Zuma as u32)]);
    let mut c = Controller::new(regs, Config::FULL).unwrap();
    let mut dst = [0; 1];
    let h = NopHal::new();
    let mut bus = ();
    let f = c.read_at(&mut bus, &h, 0x900c, &mut dst);
    assert_send(&f);
    println!("read {}", size_of_val(&f));
}
proptest! {
    #[test]
    fn lot(id in any::<u64>()){
        let mut reversed=0;
        for i in 0..21{reversed=(reversed<<1)|((id>>i)as u32&1);}
        let code=wire::lot_code(id);
        let fab=(id>>42) as usize&3;
        prop_assert_eq!(code.is_none(),fab==3);
        if let Some(c)=code{
            prop_assert_eq!(c[0],b"NSA"[fab]);
            let value=u32::from_str_radix(core::str::from_utf8(&c[1..]).unwrap(),36).unwrap();
            prop_assert_eq!(value,reversed%36u32.pow(4));
        }
        prop_assert_eq!(u64::from(wire::lot_id(id)),id%0x20_0000);
    }
    #[test]
    fn cell_ranges(off in 0_u32..0xd000,len in 1_usize..70,span in 0_u32..0xd000){
        let expected=(off..off+len as u32).all(|i|i<span&&matches!(i,0..=11|16..=19|0x9000..=0x903f|0xa000..=0xa03f|0xc300..=0xc31f));
        prop_assert_eq!(wire::readable(span,off,len),expected);
    }
}
