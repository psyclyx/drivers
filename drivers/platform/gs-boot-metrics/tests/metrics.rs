//! Firmware reports, mapping limits and partial publications.
use gs_boot_metrics::{
    Config, Controller, Error, Fault, Interval, Invalid, Mark, Record, Resume, Route, Suspend,
    Unsupported,
};
use gs_boot_metrics_model::{BYTES, Fault as Update, Model, ModelConfig};
use probe::query;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

fn world(entries: &[u32]) -> Sim<Model> {
    let mut m = Model::default();
    assert!(m.publish(entries));
    Sim::new(m, DMA_BASE)
}
const CFG: Config = Config {
    offset: 0,
    bytes: BYTES,
};

#[test]
fn stages() {
    let s = world(&[
        0x8a7f_ffff,
        0x8c00_0000,
        0x8e00_0009,
        0x3400_000a,
        0x5400_000c,
        0x9400_000f,
        0x7c00_0013,
        0x9600_0018,
        0x9800_0020,
    ]);
    let c = Controller::new(s.mmio(), CFG).unwrap();
    assert_eq!(s.trace().len(), 0);
    let snap = c.snapshot().unwrap();
    assert_eq!(snap.maximum(), 30);
    assert_eq!(snap.index(), 9);
    assert_eq!(snap.records().len(), 9);
    assert_eq!(
        snap.suspend(Interval::Linux),
        Suspend {
            psci: Some(1),
            sleep: Some(72),
            total: Some(73)
        }
    );
    assert_eq!(
        snap.suspend(Interval::Counter),
        Suspend {
            psci: Some(8),
            sleep: Some(72),
            total: Some(80)
        }
    );
    let direct = Resume {
        bl1: Some(16),
        pbl: Some(96),
        el3: None,
        bl2: None,
        warmboot: Some(64),
        total: Some(176),
    };
    assert_eq!(snap.resume(Route::Direct, Interval::Linux), direct);
    assert_eq!(
        snap.resume(Route::ViaBl2, Interval::Linux),
        Resume {
            pbl: Some(24),
            el3: Some(32),
            bl2: Some(40),
            ..direct
        }
    );
    assert!(query::only_reads(&s.trace()));
}

#[test]
fn missing_stage_and_real_zero() {
    let s = world(&[0x8a00_0000, 0x8b00_0004, 0x8e00_0005, 0, 0x8c00_0001]);
    let snap = Controller::new(s.mmio(), CFG).unwrap().snapshot().unwrap();
    assert_eq!(snap.records().len(), 3);
    assert_eq!(snap.index(), 5);
    assert_eq!(snap.find(Mark::PSCI_SUSPEND).unwrap().ticks(), 0);
    assert!(snap.find(Mark::SLEEP_START).is_none());
    assert_eq!(
        snap.suspend(Interval::Linux),
        Suspend {
            psci: None,
            sleep: None,
            total: Some(40)
        }
    );
    assert_eq!(query::count_reads(&s.trace(), 8 + 4 * 4), 0);
}

#[test]
fn publication_and_removal() {
    for change in [
        Update::Maximum,
        Update::Index,
        Update::Entry(0),
        Update::Entry(1),
    ] {
        let s = world(&[u32::MAX]);
        let c = Controller::new(s.mmio(), CFG).unwrap();
        s.with_device(|m, _| m.inject(change));
        assert_eq!(c.snapshot(), Err(Error::Device(Fault::Changed)));
    }
    let s = world(&[u32::MAX]);
    let c = Controller::new(s.mmio(), CFG).unwrap();
    let snap = c.snapshot().unwrap();
    assert_eq!(snap.records(), [Record(u32::MAX)]);
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.snapshot(), Err(Error::Gone));
    assert_eq!(snap.records(), [Record(u32::MAX)]);
}

#[test]
fn invalid_mappings() {
    let s = world(&[]);
    for cfg in [
        Config { offset: 1, ..CFG },
        Config {
            offset: usize::MAX - 3,
            bytes: usize::MAX,
        },
        Config { bytes: 7, ..CFG },
    ] {
        assert!(matches!(
            Controller::new(s.mmio(), cfg),
            Err(Error::Invalid(Invalid::Mapping))
        ));
    }
    assert_eq!(s.trace().len(), 0);
    let short = Config {
        bytes: BYTES - 1,
        ..CFG
    };
    assert_eq!(
        Controller::new(s.mmio(), short).unwrap().snapshot(),
        Err(Error::Invalid(Invalid::Mapping))
    );
    assert_eq!(s.trace().len(), 1);
    let model = Model::new(ModelConfig {
        maximum: 31,
        ..ModelConfig::default()
    });
    let s = Sim::new(model, DMA_BASE);
    assert_eq!(
        Controller::new(s.mmio(), CFG).unwrap().snapshot(),
        Err(Error::Unsupported(Unsupported::Maximum(31)))
    );
    assert_eq!(s.trace().len(), 1);
}

#[test]
fn short_record() {
    for n in 0..=30 {
        let mut model = Model::new(ModelConfig {
            offset: 16,
            index: 0,
            maximum: n,
        });
        assert!(model.publish(&[0x2200_0099; 30]));
        let s = Sim::new(model, DMA_BASE);
        let c = Controller::new(
            s.mmio(),
            Config {
                offset: 16,
                bytes: 24 + n as usize * 4,
            },
        )
        .unwrap();
        let frame = c.snapshot().unwrap();
        assert_eq!(frame.records().len(), n as usize);
        assert_eq!(frame.index(), 30);
        assert_eq!(s.trace().len(), 4 + 2 * n as usize);
        assert_eq!(query::count_reads(&s.trace(), 0), 0);
    }
}

proptest! {
    #[test]
    fn word(v:u32,p:u8,k:u8){
        let r=Record(v);
        prop_assert_eq!(r.mark().phase(),(v/0x2000_0000)as u8);
        prop_assert_eq!(r.mark().kind(),(v/0x0200_0000%16)as u8);
        prop_assert_eq!(r.data()as u32,v/0x0080_0000%4);
        prop_assert_eq!(r.timestamp().ticks(),(v%0x0080_0000)*8);
        prop_assert_eq!(Mark::new(p,k).is_some(),p<8&&k<16);
        prop_assert_eq!(Mark::new(r.mark().phase(),r.mark().kind()),Some(r.mark()));
    }
    #[test]
    fn wrap(a:u32,b:u32){
        let (x,y)=(Record(a).timestamp(),Record(b).timestamp());
        let (x0,y0)=(x.ticks(),y.ticks());
        for (method,m) in [(Interval::Linux,0x03ff_fff9),(Interval::Counter,0x0400_0000)]{
            prop_assert_eq!(method.between(x,y),(m+y0-x0)%m);
        }
    }
    #[test]
    fn placement(offset:usize,bytes:usize){
        let wide=bytes as i128-offset as i128-8;
        let slots=if offset%4==0&&wide>=0{Some(usize::try_from(wide/4).unwrap())}else{None};
        prop_assert_eq!(Config{offset,bytes}.slots(),slots);
    }
    #[test]
    fn firmware_prefix(entries in prop::collection::vec(any::<u32>(),0..=30),p in 0u8..=7,k in 0u8..=15){
        let s=world(&entries);
        let c=Controller::new(s.mmio(),CFG).unwrap();
        let frame=c.snapshot().unwrap();
        let count=entries.iter().take_while(|w|**w!=0).count();
        let found=entries[..count].iter().find(|w|**w>>25==u32::from(p)*16+u32::from(k));
        let mark=Mark::new(p,k).unwrap();
        prop_assert_eq!(frame.records().len(),count);
        prop_assert_eq!(frame.find(mark).map(gs_boot_metrics::Timestamp::ticks),found.map(|v|v%0x0080_0000*8));
    }
}
