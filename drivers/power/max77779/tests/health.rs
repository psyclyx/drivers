//! Gauge state, runtime configuration and qualification.
use i2c::Addr;
use i2c_model::SimI2c;
use max77779::{
    Error, Fault, Gauge, Invalid, Scratch, Sense, Timeouts,
    health::{Accumulators, Full, Qualification, Update, cutoff},
    record::{self, Pack, Slot},
    relax::{Action, Config, Worker},
};
use max77779_model::{FG, Fault as Inject, ModelConfig, NV, SP, WordBank, Words, pack};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use thermal::Zones;
fn words(bus: &mut SimI2c, addr: Addr) -> &mut Words {
    &mut bus.bus.target_mut::<WordBank>(addr).unwrap().device
}
fn setup() -> (Sim<FlatRegs>, SimI2c, Gauge) {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut bus = SimI2c::new(ModelConfig::default().bus());
    let r = &mut words(&mut bus, FG).reg;
    r[0x39] = 70 * 256;
    r[0x46] = 3200;
    r[0x45] = 65;
    r[0x37] = 44_800;
    r[0x1b] = 20 * 256;
    r[0x2f] = 0x60;
    let gauge = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
    (s, bus, gauge)
}
const CFG: Config = Config {
    allow: 0x2147,
    inhibit: 0x1ff,
    delta: 5 * 256,
    stage: 4,
    temperature: Some((100, 300)),
    exclude: Some((3_700_000, 3_900_000)),
};
const FULL: Full = Full {
    percent: 91,
    fus: 2,
    termination: 160,
};
const PACK: Pack = Pack {
    version: 4,
    design: 2000,
};
#[test]
fn valid_version_and_crc() {
    let learned = pack().learned;
    let record = record::encode(learned, 2000).unwrap();
    assert_eq!(
        record,
        [
            1, 0, 2, 0, 3, 0, 4, 0, 195, 7, 158, 7, 89, 0, 105, 36, 125, 0, 0, 0, 0, 0, 36
        ]
    );
    assert_eq!(record::decode(&record, 2000), Ok(learned));
    for i in 0..record.len() * 8 {
        let mut damaged = record;
        damaged[i / 8] ^= 1 << (i % 8);
        assert_eq!(
            record::decode(&damaged, 2000),
            Err(Error::Invalid(Invalid::Record))
        );
    }
    assert!(record::decode(&record[..22], 2000).is_err());
    assert!(record::decode(&record, 8000).is_err());
    assert!(!record::valid(
        max77779::gauge::Learned {
            cycles: u16::MAX,
            ..learned
        },
        2000
    ));
    assert!(!record::valid(
        max77779::gauge::Learned {
            rcomp0: 0,
            ..learned
        },
        2000
    ));
}
#[test]
fn store_across_pages_and_pack_mismatch() {
    let (s, mut bus, _) = setup();
    let slot = Slot::new(0, 3).unwrap();
    assert_eq!(Slot::new(3, 3), None);
    assert_eq!(Slot::new(25, 3), None);
    assert_eq!(Slot::new(0, u32::MAX - 21), None);
    let mut n = Scratch::new(SP, 249, 26).unwrap();
    assert_eq!(s.run(slot.restore(&mut n, &mut bus, &s, PACK)), Ok(None));
    let learned = pack().learned;
    s.run(slot.save(&mut n, &mut bus, &s, PACK, learned))
        .unwrap();
    assert_eq!(
        s.run(slot.restore(&mut n, &mut bus, &s, PACK)),
        Ok(Some(learned))
    );
    let other = Pack { version: 5, ..PACK };
    assert_eq!(s.run(slot.restore(&mut n, &mut bus, &s, other)), Ok(None));
    s.run(n.write(&mut bus, &s, 18, &[0x84])).unwrap();
    assert!(s.run(slot.restore(&mut n, &mut bus, &s, PACK)).is_err());
    bus.vanish();
    assert_eq!(
        s.run(slot.save(&mut n, &mut bus, &s, PACK, learned)),
        Err(Error::Gone)
    );
}

#[test]
fn history_snapshot_and_extrema() {
    let (s, mut bus, mut gauge) = setup();
    let r = &mut words(&mut bus, FG).reg;
    r[0x0d] = 48 * 256;
    r[0xbe] = 150;
    r[0x14] = 1024;
    r[9..12].copy_from_slice(&[0x2801, 0x0afa, 0xd980]);
    let n = &mut words(&mut bus, NV).reg;
    n[0xa6] = 0x59;
    n[0xa7] = 0x2469;
    let hist = s.run(gauge.history(&mut bus, &s, NV)).unwrap();
    assert_eq!(hist.hours(), 480);
    assert_eq!(hist.current, [-6, 10]);
    assert_eq!(
        hist.record().unwrap(),
        [105, 36, 89, 0, 4, 26, 131, 140, 141, 0x67, 0x75, 0x24]
    );
    let mut sample = s.run(gauge.sample(&mut bus, &s)).unwrap();
    assert_eq!(sample.cached_temperature(()), Some(20_000));
    let p = sample.pack().unwrap();
    assert_eq!((p.current_ua, p.soc(), p.percent()), (-100_000, 6250, 62));
    let limits = Qualification {
        soc: (5600, 6600),
        temperature_mc: (19_000, 24_000),
        min_timer: 100,
        min_quarter_cycles: 16,
    };
    assert_eq!(hist.impedance(sample, limits), Some(50_000));
    sample.cycles += 1;
    assert_eq!(hist.impedance(sample, limits), None);
    sample.soc = 100 * 256 + 1;
    assert_eq!(sample.pack(), None);
    assert_eq!(
        s.run(gauge.tune(&mut bus, &s, Update::ClearHistory)),
        Ok(())
    );
    assert_eq!(words(&mut bus, FG).reg[9..12], [0x807f, 0x807f, 0x00ff]);
    assert_eq!(words(&mut bus, FG).reg[0xff], 0x10e);
}

#[test]
fn aging_and_recovery() {
    let (s, mut bus, mut gauge) = setup();
    let profile = [
        (0, FULL),
        (
            20_000,
            Full {
                percent: 90,
                fus: 3,
                ..FULL
            },
        ),
    ];
    assert_eq!(Full::select(&profile, 19_999), Ok(FULL));
    assert_eq!(Full::select(&profile, 20_000).unwrap().percent, 90);
    assert!(Full::select(&[profile[1], profile[0]], 0).is_err());
    let mut model = pack();
    FULL.seed(&mut model).unwrap();
    assert_eq!(model.full_soc, 91 * 256);
    assert_eq!(model.termination, 160);
    words(&mut bus, FG).reg[15] = 0xabcd;
    words(&mut bus, FG).inject(Some(Inject::Reject(15)));
    let request = Update::Full(FULL);
    assert!(s.run(gauge.tune(&mut bus, &s, request)).is_err());
    assert_eq!(gauge.unfinished(), Some(request));
    assert_eq!(words(&mut bus, FG).reg[0xff], 0x10e);
    assert_eq!(
        s.run(gauge.sample(&mut bus, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    assert!(s.run(gauge.tune(&mut bus, &s, Update::Slope(3))).is_err());
    s.run(gauge.tune(&mut bus, &s, request)).unwrap();
    assert_eq!(gauge.unfinished(), None);
    assert_eq!(words(&mut bus, FG).reg[15], 0x2bcd);
    assert_eq!(words(&mut bus, FG).reg[0x29], 160);
    s.run(gauge.tune(&mut bus, &s, Update::Slope(3))).unwrap();
    assert_eq!(words(&mut bus, FG).reg[15], 0x3bcd);
    s.run(gauge.tune(&mut bus, &s, Update::Convergence(NV, 0x4123)))
        .unwrap();
    assert_eq!(words(&mut bus, NV).reg[0xb7], 0x4123);
    assert_eq!(
        s.run(gauge.tune(&mut bus, &s, Update::Relax(FG, 3))),
        Err(Error::Invalid(Invalid::Model))
    );
    words(&mut bus, FG).reg[0x3a] = 6 << 5;
    let base = (310 << 7) | 0x50;
    s.run(gauge.tune(&mut bus, &s, Update::Empty(base, 40)))
        .unwrap();
    assert_eq!(words(&mut bus, FG).reg[0x1f], (314 << 7) | 0x51);
    assert_eq!(cutoff(base, 2000, 0), None);
}
#[test]
fn dynamic_relaxation() {
    let (s, mut bus, mut gauge) = setup();
    let mut w = Worker::new(CFG, NV).unwrap();
    assert_eq!(
        s.run(w.service(&mut gauge, &mut bus, &s)),
        Ok(Action::Allow)
    );
    assert_eq!(words(&mut bus, NV).reg[0xb6], CFG.allow);
    words(&mut bus, FG).reg[0x3d] = 0x200;
    let Action::Detected(accepted) = s.run(w.service(&mut gauge, &mut bus, &s)).unwrap() else {
        panic!()
    };
    assert_eq!(accepted.accumulators, Accumulators { dp: 3200, dq: 65 });
    assert_eq!(w.last(), Some(accepted));
    assert_eq!(words(&mut bus, NV).reg[0xb6], CFG.inhibit);
    assert_eq!(
        s.run(w.service(&mut gauge, &mut bus, &s)),
        Ok(Action::Inhibit)
    );
    let r = &mut words(&mut bus, FG).reg;
    r[0x3d] = 0;
    r[0x39] = 66 * 256;
    assert_eq!(
        s.run(w.service(&mut gauge, &mut bus, &s)),
        Ok(Action::Unchanged)
    );
    let r = &mut words(&mut bus, FG).reg;
    r[0x39] = 65 * 256;
    r[0x37] = 48_000;
    assert_eq!(
        s.run(w.service(&mut gauge, &mut bus, &s)),
        Ok(Action::Unchanged)
    );
    let r = &mut words(&mut bus, FG).reg;
    r[0x37] = 44_800;
    r[0x1b] = 31 * 256;
    assert_eq!(
        s.run(w.service(&mut gauge, &mut bus, &s)),
        Ok(Action::Unchanged)
    );
    words(&mut bus, FG).reg[0x1b] = 30 * 256;
    words(&mut bus, NV).inject(Some(Inject::Reject(0xb6)));
    assert!(s.run(w.service(&mut gauge, &mut bus, &s)).is_err());
    assert!(w.pending());
    assert_eq!(w.allowed(), None);
    assert_eq!(words(&mut bus, FG).reg[0xff] & 0x0e, 0x0e);
    assert_eq!(
        s.run(w.service(&mut gauge, &mut bus, &s)),
        Ok(Action::Allow)
    );
    assert_eq!(w.allowed(), Some(true));
}
#[test]
fn accumulator_override() {
    let (s, mut bus, mut gauge) = setup();
    let mut w = Worker::new(
        Config {
            inhibit: CFG.allow,
            ..CFG
        },
        NV,
    )
    .unwrap();
    s.run(w.service(&mut gauge, &mut bus, &s)).unwrap();
    words(&mut bus, FG).reg[0x3d] = 0x200;
    s.run(w.service(&mut gauge, &mut bus, &s)).unwrap();
    let r = &mut words(&mut bus, FG).reg;
    r[0x46] = 3300;
    r[0x45] = 128;
    assert_eq!(
        s.run(w.service(&mut gauge, &mut bus, &s)),
        Ok(Action::Restored)
    );
    assert_eq!(words(&mut bus, FG).reg[0x45..=0x46], [65, 3200]);
    words(&mut bus, FG).reg[0] |= 2;
    assert_eq!(
        s.run(w.service(&mut gauge, &mut bus, &s)),
        Err(Error::Device(Fault::Reset))
    );
}

proptest! {
    #[test]
    fn state_bytes(v in any::<[u16;4]>(),cycles in 0..u16::MAX,full in 1_000u16..=2_200) {
        let learned=max77779::gauge::Learned{residual:v,cycles,full_nom:full,..pack().learned};
        let bytes=record::encode(learned,2000).unwrap();
        prop_assert_eq!(record::decode(&bytes,2000),Ok(learned));
    }
    #[test]
    fn cutoff_has_hysteresis(base in any::<u16>(),delta in any::<i16>(),hold in any::<u16>()){
        if let Some(word)=cutoff(base,delta,hold){
            let recovery=u32::from(word&127)*40;
            let threshold=u32::from(word>>7)*10;
            prop_assert!(recovery>threshold+u32::from((hold>>5)&127)*10);
        }
    }
}
